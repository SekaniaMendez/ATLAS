#!/usr/bin/env python3
"""Portable ASCII R12 CAD: measured surfaces and full-height plan projections."""
import argparse
from collections import Counter
from dataclasses import asdict
from pathlib import Path
import hashlib
import math
import sys
import time

import ezdxf
from ezdxf.addons import r12writer
import numpy as np
import shapely
from shapely.geometry import Polygon

if __package__:
    from .cloud_io import load_cloud, load_session_metadata
    from .plane_geometry import extract
    from .structure_config import StructureConfig
    from .residual_geometry import reconstruct_residual
    from .mesh_quality import measure_quality
    from .semantic_groups import _patches, _structural_suggestions, SemanticGroupConfig
    from .scene_report import write_json
    from .export_cad import patch_polygon, simplify_contour, world_vertices, section_segments
    from .export_geometry import export_glb
else:
    from cloud_io import load_cloud, load_session_metadata
    from plane_geometry import extract
    from structure_config import StructureConfig
    from residual_geometry import reconstruct_residual
    from mesh_quality import measure_quality
    from semantic_groups import _patches, _structural_suggestions, SemanticGroupConfig
    from scene_report import write_json
    from export_cad import patch_polygon, simplify_contour, world_vertices, section_segments
    from export_geometry import export_glb


def measured_mesh(patch):
    local = np.asarray(patch["vertices"], dtype=float)
    faces = np.asarray(patch["triangles"], dtype=np.int64)
    if (local.ndim != 2 or local.shape[1] != 3 or not np.isfinite(local).all()
            or faces.ndim != 2 or faces.shape[1] != 3 or not len(faces)
            or faces.min() < 0 or faces.max() >= len(local)):
        raise ValueError("Invalid measured surface")
    axes, origin = np.asarray(patch["axes"], dtype=float), np.asarray(patch["origin"], dtype=float)
    if (axes.shape != (3, 3) or origin.shape != (3,) or not np.isfinite(axes).all()
            or not np.isfinite(origin).all() or not np.allclose(axes.T @ axes, np.eye(3), atol=1e-6)
            or np.linalg.det(axes) < 0):
        raise ValueError("Measured surface frame must be finite, orthonormal and right handed")
    # Explicit small-axis contraction also avoids spurious Accelerate BLAS
    # floating-point status warnings on large residual vertex arrays on macOS.
    world = np.einsum("nj,ij->ni", local, axes) + origin
    if not np.isfinite(world).all():
        raise ValueError("Invalid transformed surface")
    return world, faces


def projection_curves(patch, polygon, *, tolerance=.03):
    """Project the ENTIRE observed patch to XY, not only one elevation cut.

    For an exactly vertical plane the connected patch projects to a segment;
    its extrema are real projected vertices. No unobserved 3D wall is created.
    Door/window semantics cannot be inferred from full-height projection.
    """
    outer = world_vertices(patch, np.asarray(polygon.exterior.coords))[:, :2]
    holes = [world_vertices(patch, np.asarray(ring.coords))[:, :2] for ring in polygon.interiors]
    projected = Polygon(outer, holes)
    if projected.area < 1e-7:
        # Numerically rank-one planar projection: use its actual principal-axis
        # extremal samples, not a rectangular envelope or an inflated footprint.
        center = outer.mean(axis=0)
        _, _, axes = np.linalg.svd(outer - center, full_matrices=False)
        along = (outer - center) @ axes[0]
        ends = outer[[int(np.argmin(along)), int(np.argmax(along))]]
        return [ends] if np.linalg.norm(ends[1] - ends[0]) > .02 else []
    if not projected.is_valid:
        # Reconstruct the projection from actual triangles. This resolves
        # touching boundaries without buffering, closing or inventing support.
        world, faces = measured_mesh(patch)
        projected = shapely.union_all(shapely.polygons(world[faces, :2]))
    parts = [projected] if projected.geom_type == "Polygon" else getattr(projected, "geoms", [])
    result = []
    for part in parts:
        if part.geom_type != "Polygon" or not part.is_valid:
            continue
        reduced, _ = simplify_contour(part, tolerance)
        result.append(np.asarray(reduced.exterior.coords))
        for ring in reduced.interiors:
            if Polygon(ring).area >= .01:
                result.append(np.asarray(ring.coords))
    return result


def _layer(patch, label=None):
    if patch["kind"] == "freeform":
        return "DETALLE_MEDIDO", 8
    return {"wall": ("MUROS_CANDIDATOS", 3), "floor": ("SUELO_CANDIDATO", 4),
            "ceiling": ("TECHO_CANDIDATO", 5)}.get(label, {
                "vertical": ("VERTICAL_REVISAR", 7), "horizontal": ("HORIZONTAL_REVISAR", 8),
                "inclined": ("INCLINADO_REVISAR", 30)}[patch["kind"]])


def _line(writer, a, b, layer, color):
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    if not np.isfinite(a).all() or not np.isfinite(b).all():
        raise ValueError("Invalid CAD line")
    if np.linalg.norm(a - b) <= 1e-6:
        return 0
    writer.add_line(tuple(np.round(a, 6)), tuple(np.round(b, 6)), layer=layer, color=color)
    return 1


def export_r12_surfaces(patches, destination, *, labels=None, section_z=None):
    """Basic R12 entity stream only: no POLYLINE/XDATA/OBJECTS/proxy/style data."""
    destination = Path(destination)
    labels = labels or {}
    ranges, curves3, curves2 = [], [], []
    counts = Counter()
    with (r12writer(destination / "modelo_3d_superficies_R12.dxf", fixed_tables=False) as model,
          r12writer(destination / "contornos_3d_R12.dxf", fixed_tables=False) as outlines,
          r12writer(destination / "planta_proyeccion_R12.dxf", fixed_tables=False) as plan,
          r12writer(destination / "proyeccion_otras_superficies_R12.dxf", fixed_tables=False) as other_plan,
          r12writer(destination / "planta_corte_R12.dxf", fixed_tables=False) as section):
        for patch in patches:
            world, faces = measured_mesh(patch)
            layer, color = _layer(patch, labels.get(patch["id"]))
            begin = counts["faces"]
            for face in faces:
                vertices = np.round(world[face], 6)
                if np.linalg.norm(np.cross(vertices[1] - vertices[0], vertices[2] - vertices[0])) <= 1e-10:
                    continue
                model.add_3dface([tuple(point) for point in vertices], layer=layer, color=color)
                counts["faces"] += 1
            record = {"id": patch["id"], "kind": patch["kind"], "layer": layer,
                      "model_entity_range_zero_based": [begin, counts["faces"]],
                      "support_points": len(patch.get("support_indices", []))}
            if patch["kind"] != "freeform":
                try:
                    original = patch_polygon(patch)
                    reduced, displacement = simplify_contour(original, .03)
                    record["contour_displacement_m"] = displacement
                    for index, ring in enumerate([reduced.exterior, *reduced.interiors]):
                        if index and Polygon(ring).area < .01:
                            continue
                        xyz = world_vertices(patch, np.asarray(ring.coords))
                        curve_layer = "VACIOS_SIN_CLASIFICAR" if index else layer
                        curve_color = 6 if index else color
                        for a, b in zip(xyz[:-1], xyz[1:]):
                            counts["contour_lines"] += _line(outlines, a, b, curve_layer, curve_color)
                        curves3.append({"xyz": xyz, "layer": curve_layer, "color": curve_color})
                    # The primary plan contains vertical structure only. Floor,
                    # roof and other contours remain in a complementary file so
                    # sampled floor holes cannot obscure the useful wall plan.
                    plan_layer = "PROY_" + layer
                    for xy in projection_curves(patch, original):
                        xyz = np.column_stack([xy, np.zeros(len(xy))])
                        writer = plan if patch["kind"] == "vertical" else other_plan
                        counter = "projection_lines" if patch["kind"] == "vertical" else "other_projection_lines"
                        for a, b in zip(xyz[:-1], xyz[1:]):
                            counts[counter] += _line(writer, a, b, plan_layer, color)
                        if patch["kind"] == "vertical":
                            curves2.append({"xyz": xyz, "layer": plan_layer, "color": color})
                    if section_z is not None and patch["kind"] == "vertical":
                        for xyz in section_segments(patch, original, section_z, minimum_length=.05):
                            for a, b in zip(xyz[:-1], xyz[1:]):
                                counts["section_lines"] += _line(section, (a[0], a[1], 0), (b[0], b[1], 0),
                                                                 "CORTE_" + layer, color)
                except ValueError as error:
                    # Preserve its valid measured 3D faces even if no simple
                    # contour can represent this patch's boundary topology.
                    record["contour_issue"] = str(error)
            ranges.append(record)
    return {"counts": dict(counts), "surface_entity_ranges": ranges}, curves3, curves2


def validate_r12(path):
    doc = ezdxf.readfile(path)
    if doc.dxfversion != "AC1009":
        raise ValueError("Expected R12 exchange file")
    audit = doc.audit()
    if audit.errors or audit.fixes:
        raise ValueError("CAD re-read requires repairs")
    counts, lower, upper = Counter(), np.full(3, np.inf), np.full(3, -np.inf)
    for entity in doc.modelspace():
        kind = entity.dxftype()
        counts[kind] += 1
        if kind == "LINE":
            xyz = np.asarray([tuple(entity.dxf.start), tuple(entity.dxf.end)])
        elif kind == "3DFACE":
            xyz = np.asarray([tuple(entity.dxf.get("vtx" + str(i))) for i in range(4)])
        else:
            raise ValueError("Unexpected entity in portable CAD: " + kind)
        if not np.isfinite(xyz).all() or entity.has_xdata("ATLAS_GEOMETRIA"):
            raise ValueError("Invalid geometry or unexpected embedded application metadata")
        lower, upper = np.minimum(lower, xyz.min(axis=0)), np.maximum(upper, xyz.max(axis=0))
    raw = Path(path).read_text(encoding="ascii")
    if any("\n" + tag + "\n" in raw for tag in ("OBJECTS", "XRECORD", "ACAD_PROXY_ENTITY", "STYLE")):
        raise ValueError("Unexpected extended DXF structure")
    return {"file": Path(path).name, "bytes": Path(path).stat().st_size,
            "dxf_version": "R12_AC1009_ASCII", "drawing_scale": "one_coordinate_unit_equals_one_metre",
            "entity_count": sum(counts.values()), "entities": dict(counts), "point_entities": counts["POINT"],
            "audit_errors": 0, "audit_fixes": 0,
            "bounds_m": [lower.tolist(), upper.tolist()] if counts else None,
            "native_CAD_open_verified": False}


def preview_surfaces(destination, patches, curves2, points, ceiling_z=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    colors = {3: "#178059", 4: "#007caa", 5: "#8e86b8", 7: "#667787", 8: "#a9afb4", 30: "#ad702c"}
    fig = plt.figure(figsize=(18, 7), layout="constrained")
    left, middle, right = (fig.add_subplot(131), fig.add_subplot(132, projection="3d"),
                           fig.add_subplot(133, projection="3d"))
    for curve in curves2:
        xy = curve["xyz"]
        left.plot(xy[:, 0], xy[:, 1], color=colors.get(curve["color"], "#697580"), linewidth=.65)
    bounds_patches = [patch for patch in patches if patch["kind"] != "freeform"] or patches
    if not bounds_patches:
        raise ValueError("No measured surfaces are available for the CAD preview")
    structural = np.concatenate([measured_mesh(patch)[0] for patch in bounds_patches])
    minimum, maximum = structural.min(axis=0), structural.max(axis=0)
    if ceiling_z is not None and math.isfinite(ceiling_z) and ceiling_z - .15 > minimum[2] + .05:
        maximum[2] = min(maximum[2], ceiling_z - .15)
    # Flat measured patches still need nonzero plotting limits.
    maximum = np.maximum(maximum, minimum + .01)
    visible = np.all((points >= minimum) & (points <= maximum), axis=1)
    observed = points[visible]
    stride = max(1, int(np.ceil(len(observed) / 50000)))
    observed = observed[::stride]
    middle.scatter(observed[:, 0], observed[:, 1], observed[:, 2], s=.35, c=observed[:, 2],
                   cmap="viridis", alpha=.7, linewidths=0)
    for patch in patches:
        world, faces = measured_mesh(patch)
        triangles = world[faces]
        centers = triangles.mean(axis=1)
        keep = np.all((centers >= minimum) & (centers <= maximum), axis=1)
        tris = triangles[keep]
        step = max(1, int(np.ceil(len(tris) / 250000)))
        tris = tris[::step]
        color = "#aeb9c3" if patch["kind"] == "freeform" else "#8bada0"
        right.add_collection3d(Poly3DCollection(tris, facecolors=color, edgecolors="none", alpha=.9))
    left.set_aspect("equal", adjustable="datalim")
    left.grid(alpha=.2)
    left.set(xlabel="X local (m)", ylabel="Y local (m)", title="Planta estructural · todas las alturas")
    for axis in (middle, right):
        axis.set_xlim(minimum[0], maximum[0]); axis.set_ylim(minimum[1], maximum[1]); axis.set_zlim(minimum[2], maximum[2])
        axis.set_box_aspect(np.maximum(maximum - minimum, .1))
        axis.set(xlabel="X local (m)", ylabel="Y local (m)", zlabel="Z local (m)")
        axis.view_init(elev=40, azim=-65)
    middle.set_title("Mediciones originales · encuadre principal")
    right.set_title("Superficies CAD · mismo encuadre")
    overview = middle.inset_axes([.71, .73, .25, .24])
    sample = points[::max(1, int(np.ceil(len(points)/12000))) ]
    overview.scatter(sample[:, 0], sample[:, 1], s=.2, color="#8a969f", linewidths=0)
    overview.add_patch(Rectangle(minimum[:2], *(maximum[:2]-minimum[:2]), fill=False, edgecolor="#178059", linewidth=.8))
    overview.set_aspect("equal"); overview.set_xticks([]); overview.set_yticks([])
    overview.set_title("Extensión total", fontsize=7)
    fig.suptitle("ATLAS · comparación de mediciones y geometría observada", fontsize=16)
    fig.text(.5, -.015, "Techo oculto sólo en esta comparación; todos los detalles y alturas permanecen en los archivos 3D.",
             ha="center", fontsize=10)
    fig.savefig(destination / "vista_cad_R12.png", dpi=160, bbox_inches="tight")
    plt.close(fig)


def create_compatible_cad(source, destination, *, session_path=None, section_z=None, prepared=None, config=None):
    started = time.monotonic()
    source, destination = Path(source).resolve(), Path(destination).resolve()
    # Offline CAD can spend longer searching for secondary wall directions;
    # keep live/global settings unchanged and retain the same fit tolerances.
    config = (config or StructureConfig(max_plane_hypotheses=128, max_patches=320)).validate()
    if destination.exists():
        raise ValueError("El destino ya existe; selecciona un directorio nuevo.")
    if prepared is None:
        points, metadata = load_cloud(source)
        print(f"ATLAS CAD: reconstruyendo soporte de {len(points):,} mediciones…", flush=True)
        patches = extract(points, config)
        print(f"ATLAS CAD: {len(patches)} planos; incorporando detalle medido no plano…", flush=True)
        patches.extend(reconstruct_residual(points, patches, tolerance_m=.04))
    else:
        points, metadata, patches = prepared
    quality = measure_quality(points, patches, tolerance_m=.04)
    if session_path is None:
        session_path = next((p for p in (source.parent / "slam_session.txt", source.parent / "mapa" / "slam_session.txt") if p.is_file()), None)
    session, gravity = load_session_metadata(session_path)
    suggestions, diagnostics = _structural_suggestions(points, _patches(points, patches), gravity, SemanticGroupConfig())
    labels = {patch["id"]: label for patch, label, _, _ in suggestions}
    if section_z is None and diagnostics["floor_level_m"] is not None:
        section_z = diagnostics["floor_level_m"] + 1.2
    if section_z is not None and not math.isfinite(section_z):
        raise ValueError("Altura de corte inválida")
    destination.mkdir(parents=True, exist_ok=False)
    exported, curves3, curves2 = export_r12_surfaces(patches, destination, labels=labels, section_z=section_z)
    names = ("modelo_3d_superficies_R12.dxf", "contornos_3d_R12.dxf", "planta_proyeccion_R12.dxf",
             "proyeccion_otras_superficies_R12.dxf", "planta_corte_R12.dxf")
    validation = [validate_r12(destination / name) for name in names]
    ceilings = diagnostics.get("ceiling_levels_m", [])
    preview_surfaces(destination, patches, curves2, points, min(ceilings) if ceilings else None)
    glb = export_glb(destination / "modelo_superficies.glb", patches,
                     {**metadata, "units": "metres", "coverage_at_4cm": quality["point_coverage"]})
    current_hash = hashlib.sha256(source.read_bytes()).hexdigest()
    if current_hash != metadata["source_sha256"]:
        raise ValueError("La medición fuente cambió durante la conversión")
    report = {"schema": "atlas_cad_r12_surfaces_v2", "source": str(source), **metadata,
              "source_unchanged": True, "georeferenced": False, "neural_network_used": False,
              "extraction_config": asdict(config),
              "coordinate_frame": "unchanged_SLAM_local_metres_Z_up", "model_complete": False,
              "source_tracking_state": session.get("tracking_state"), "source_tracking_gaps": session.get("tracking_gap_count"),
              "quality": quality, "section_z_m": section_z, "semantic_diagnostics": diagnostics,
              "semantic_labels_require_review": True, "files": validation, **exported,
              "compact_model": {"file": "modelo_superficies.glb", **glb},
              "preview_view": "structural bounds; ceiling hidden in preview only; full extents inset; all geometry retained in files",
              "elapsed_seconds": time.monotonic() - started,
              "limitations": ["Coverage is against the recorded cloud, not the complete building or external survey truth.",
                  "Unobserved and isolated measurements without surface support remain absent; no hulls or room closure.",
                  "Full-height XY projection is NOT a floor cut and can include material above doors/windows.",
                  "The separate section drawing samples only its declared height and is intentionally less complete.",
                  "LINE contour drawings omit holes smaller than 0.01 square metres; 3D faces retain the measured holes.",
                  "ASCII R12 avoids application dictionaries/XDATA/proxies/fonts; coordinate scale is metres, set import units to metres.",
                  "3D detail faces are measured interpolation, not recognized walls, furniture or a trained neural model."]}
    write_json(destination / "cad_report_R12.json", report)
    text = ("ATLAS · CAD R12 ASCII DE SUPERFICIES OBSERVADAS\n\n"
        "Abrir primero planta_proyeccion_R12.dxf (sólo estructura vertical) o contornos_3d_R12.dxf.\n"
        "proyeccion_otras_superficies_R12.dxf conserva por separado contornos de suelo, techo y otras superficies.\n"
        "modelo_3d_superficies_R12.dxf contiene el modelo de caras 3D completo observado, con mucho más detalle; es más grande.\n"
        "Usar Zoom Extensión. Para ver las caras en CAD, elegir vista isométrica y estilo sombreado.\n"
        "modelo_superficies.glb conserva la misma geometría en formato binario compacto para visores 3D/Blender.\n"
        "El archivo planta_corte_R12.dxf es sólo un corte a altura fija, NO toda la planta.\n\n"
        "ESCALA: 1 UNIDAD = 1 METRO; al importar seleccione METROS. Coordenadas locales originales SLAM, Z arriba.\n"
        "No RTK, no orientación geográfica certificada y no red neuronal.\n"
        f"Cobertura del modelo sobre la nube: {quality['point_coverage']:.2%} a 4 cm; "
        f"{quality['unmodeled_points']:,} mediciones sin superficie suficiente. Esto no certifica precisión topográfica.\n"
        f"Caras medidas: {exported['counts'].get('faces',0):,}. Sin entidades POINT ni nube de puntos incrustada.\n"
        "Los archivos básicos usan sólo LINE y/o 3DFACE, sin objetos extendidos, XDATA, proxies ni fuentes.\n\n"
        "La proyección 2D incorpora todas las alturas observadas por capas. Puede incluir dinteles o partes sobre puertas;\n"
        "no debe interpretarse como perímetro cerrado ni como confirmación de huecos. Los vacíos siguen siendo desconocidos.\n"
        "Los contornos LINE omiten huecos menores de 0,01 m²; las caras 3D conservan esos huecos medidos.\n"
        "La nube original y los datos crudos se conservan; zonas no escaneadas no se inventan.\n")
    (destination / "LEEME_R12.txt").write_text(text, encoding="utf-8")
    print(f"ATLAS CAD: cobertura {quality['point_coverage']:.2%}, {exported['counts']}; DXF auditados.", flush=True)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--session-metadata", type=Path)
    parser.add_argument("--section-z", type=float)
    args = parser.parse_args()
    try:
        create_compatible_cad(args.input, args.output, session_path=args.session_metadata, section_z=args.section_z)
    except (ValueError, OSError, RuntimeError) as error:
        print("ATLAS CAD: " + str(error), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
