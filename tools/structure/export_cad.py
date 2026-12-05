#!/usr/bin/env python3
"""Measured structural CAD linework in the unchanged metric SLAM frame."""
import argparse
from collections import Counter
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import sys
import time

import ezdxf
import numpy as np
import shapely
from shapely.geometry import LineString, Polygon

if __package__:
    from .cloud_io import load_cloud, load_session_metadata
    from .plane_geometry import extract
    from .structure_config import StructureConfig
    from .semantic_groups import _patches, _structural_suggestions, SemanticGroupConfig
    from .scene_report import write_json
else:
    from cloud_io import load_cloud, load_session_metadata
    from plane_geometry import extract
    from structure_config import StructureConfig
    from semantic_groups import _patches, _structural_suggestions, SemanticGroupConfig
    from scene_report import write_json


LAYER_COLORS = {"MUROS_CANDIDATOS": 3, "SUELO_CANDIDATO": 4,
                "TECHO_CANDIDATO": 5, "VERTICAL_REVISAR": 8,
                "HORIZONTAL_REVISAR": 8, "INCLINADO_REVISAR": 30,
                "VACIOS_NO_OBSERVADOS": 6, "AJUSTE_REVISAR": 1,
                "ETIQUETAS": 7}
APPID = "ATLAS_GEOMETRIA"


def patch_polygon(patch):
    """Reconstruct all measured boundary loops, never a bounding box/hull."""
    vertices = np.asarray(patch["vertices"], dtype=float)
    faces = np.asarray(patch["triangles"], dtype=np.int64)
    if (vertices.ndim != 2 or vertices.shape[1] != 3 or not np.isfinite(vertices).all()
            or faces.ndim != 2 or faces.shape[1] != 3 or not len(faces)
            or faces.min() < 0 or faces.max() >= len(vertices)):
        raise ValueError("Invalid measured plane mesh")
    edges = np.sort(np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]]), axis=1)
    unique, count = np.unique(edges, axis=0, return_counts=True)
    if (count > 2).any():
        raise ValueError("Non-manifold measured support")
    boundary = unique[count == 1]
    neighbors = {}
    for a, b in boundary:
        neighbors.setdefault(int(a), []).append(int(b))
        neighbors.setdefault(int(b), []).append(int(a))
    if not neighbors or any(len(items) != 2 for items in neighbors.values()):
        # GEOS may produce a valid polygon whose hole touches its exterior at
        # a single vertex. Degree-two loop walking cannot represent that case.
        # Recover the union of the measured triangles themselves, never a hull
        # or repaired/filled outline. Disconnected results remain rejected.
        measured = shapely.union_all(shapely.polygons(vertices[faces, :2]))
        if isinstance(measured, Polygon) and measured.is_valid:
            return measured
        raise ValueError("Measured support has disconnected or invalid boundaries")
    remaining = set(neighbors)
    loops = []
    while remaining:
        first = min(remaining)
        order, previous, current = [first], None, first
        while True:
            remaining.discard(current)
            adjacent = sorted(neighbors[current])
            following = adjacent[0] if adjacent[0] != previous else adjacent[1]
            if following == first:
                break
            if following not in remaining:
                raise ValueError("Intersecting measured boundary loops")
            order.append(following)
            previous, current = current, following
        if len(order) < 3:
            raise ValueError("Degenerate boundary")
        ring = Polygon(vertices[order, :2])
        if not ring.is_valid or ring.area <= 1e-9:
            raise ValueError("Invalid measured contour")
        loops.append(ring)
    loops.sort(key=lambda ring: -ring.area)
    outer, holes = loops[0], loops[1:]
    if any(not outer.covers(hole) for hole in holes):
        raise ValueError("Disconnected contours must be separate measured patches")
    polygon = Polygon(outer.exterior.coords, [hole.exterior.coords for hole in holes])
    if not polygon.is_valid:
        raise ValueError("Invalid contour topology")
    return polygon


def simplify_contour(polygon, tolerance):
    reduced = polygon.simplify(tolerance, preserve_topology=True)
    if (not isinstance(reduced, Polygon) or not reduced.is_valid
            or len(reduced.interiors) != len(polygon.interiors)):
        return polygon, 0.0
    # Validate the boundary itself, not just the fitted plane. A straight edge
    # cannot bridge a doorway/gap wider than the declared contour tolerance.
    distance = float(shapely.hausdorff_distance(polygon.boundary, reduced.boundary, densify=.1))
    if not math.isfinite(distance) or distance > tolerance + 1e-9:
        return polygon, 0.0
    return reduced, distance


def world_vertices(patch, uv):
    uv = np.asarray(uv, dtype=float)
    axes, origin = np.asarray(patch["axes"], float), np.asarray(patch["origin"], float)
    if (axes.shape != (3, 3) or origin.shape != (3,) or not np.isfinite(axes).all()
            or not np.isfinite(origin).all()
            or not np.allclose(axes.T @ axes, np.eye(3), atol=1e-6)):
        raise ValueError("Plane frame must be finite and orthonormal")
    return uv @ axes[:, :2].T + origin


def section_segments(patch, polygon, height, minimum_length=.15):
    """Intersect a bounded observed patch with Z=height, preserving all holes."""
    axes, origin = np.asarray(patch["axes"], float), np.asarray(patch["origin"], float)
    gradient = axes[2, :2]
    norm2 = float(gradient @ gradient)
    if norm2 < 1e-10:
        return []
    center = gradient * (height - origin[2]) / norm2
    direction = np.array([-gradient[1], gradient[0]]) / np.sqrt(norm2)
    extent = max(np.linalg.norm(np.asarray(polygon.exterior.coords) - center, axis=1)) + 1
    crossing = polygon.intersection(LineString([center - direction * extent, center + direction * extent]))
    pieces = [crossing] if crossing.geom_type == "LineString" else getattr(crossing, "geoms", [])
    result = []
    for piece in pieces:
        if piece.geom_type != "LineString" or piece.length < minimum_length:
            continue
        xyz = world_vertices(patch, np.asarray(piece.coords))
        if not np.allclose(xyz[:, 2], height, atol=1e-7):
            raise ValueError("Section does not preserve its measured world elevation")
        result.append(xyz)
    return result


def _document():
    doc = ezdxf.new("R2010")
    doc.units = ezdxf.units.M
    doc.header["$MEASUREMENT"] = 1
    doc.header["$LUNITS"] = 2
    doc.header["$LUPREC"] = 3
    doc.appids.add(APPID)
    for name, color in LAYER_COLORS.items():
        doc.layers.add(name, color=color)
    doc.layers.get("ETIQUETAS").off()
    doc.layers.get("TECHO_CANDIDATO").off()
    return doc


def _tag(entity, patch, role, section_z=None):
    values = [(1000, str(patch["id"])), (1000, role),
              (1040, float(patch["rmse_m"])), (1071, len(patch["support_indices"]))]
    if section_z is not None:
        values.append((1040, float(section_z)))
    entity.set_xdata(APPID, values)


def export_drawings(patches, destination, *, labels=None, section_z=None,
                    contour_tolerance=.03, minimum_area=.5, minimum_support=300,
                    minimum_hole_area=.04):
    if not .001 <= contour_tolerance <= .10:
        raise ValueError("CAD contour tolerance must be 0.001..0.10 m")
    if (not math.isfinite(minimum_area) or minimum_area <= 0
            or minimum_support < 3 or not math.isfinite(minimum_hole_area) or minimum_hole_area < 0
            or section_z is not None and not math.isfinite(section_z)):
        raise ValueError("Invalid CAD extraction limits")
    destination = Path(destination)
    doc3, doc2 = _document(), _document()
    space3, space2 = doc3.modelspace(), doc2.modelspace()
    labels = labels or {}
    surfaces, skipped, curves3, curves2 = [], [], [], []
    for patch in patches:
        if patch.get("kind") == "freeform":
            skipped.append({"id": patch["id"], "reason": "non_planar"})
            continue
        if patch["area_m2"] < minimum_area or len(patch["support_indices"]) < minimum_support:
            skipped.append({"id": patch["id"], "reason": "insufficient_extent_or_support"})
            continue
        try:
            original = patch_polygon(patch)
            polygon, displacement = simplify_contour(original, contour_tolerance)
        except ValueError as error:
            skipped.append({"id": patch["id"], "reason": str(error)})
            continue
        label = labels.get(patch["id"])
        layer = {"floor": "SUELO_CANDIDATO", "ceiling": "TECHO_CANDIDATO",
                 "wall": "MUROS_CANDIDATOS"}.get(label, {
                     "horizontal": "HORIZONTAL_REVISAR", "vertical": "VERTICAL_REVISAR",
                     "inclined": "INCLINADO_REVISAR"}.get(patch["kind"], "AJUSTE_REVISAR"))
        if patch["rmse_m"] > .02:
            layer = "AJUSTE_REVISAR"
        rings = [(polygon.exterior, "observed_outer_boundary", layer)]
        holes_omitted = 0
        for hole in polygon.interiors:
            if Polygon(hole).area >= minimum_hole_area:
                rings.append((hole, "unobserved_hole_not_confirmed_opening", "VACIOS_NO_OBSERVADOS"))
            else:
                holes_omitted += 1
        for ring, role, ring_layer in rings:
            xyz = world_vertices(patch, np.asarray(ring.coords)[:-1])
            entity = space3.add_polyline3d(xyz, close=True, dxfattribs={"layer": ring_layer})
            _tag(entity, patch, role)
            curves3.append({"xyz": xyz, "layer": ring_layer, "closed": True})
        sections = []
        if section_z is not None and patch["kind"] == "vertical":
            # Sections use the ORIGINAL bounded support, not a simplified
            # contour that might nudge the measured border across the cut.
            for xyz in section_segments(patch, original, section_z):
                entity = space2.add_lwpolyline(xyz[:, :2], dxfattribs={"layer": layer})
                _tag(entity, patch, "observed_wall_section_projected_to_XY", section_z)
                curves2.append({"xyz": xyz, "layer": layer, "closed": False})
                sections.append(xyz.tolist())
        surfaces.append({"id": patch["id"], "layer": layer, "semantic_suggestion": label,
            "semantic_confirmed": False, "fit_rmse_m": patch["rmse_m"],
            "support_points": len(patch["support_indices"]), "area_m2": patch["area_m2"],
            "plane_normal": patch["normal"], "plane_offset_m": patch["offset"],
            "frame_origin_m": patch["origin"], "frame_axes_columns": patch["axes"],
            "contour_displacement_m": displacement, "boundary_curves": len(rings),
            "boundary_vertices": sum(len(ring.coords) - 1 for ring, _, _ in rings),
            "small_hole_contours_omitted": holes_omitted,
            "holes_are_unknown_not_confirmed_doors": True, "section_segments_m": sections})
    if not surfaces:
        raise ValueError("No sufficiently supported structural contours to export")
    doc3.set_modelspace_vport(height=15)
    doc2.set_modelspace_vport(height=15)
    doc3.saveas(destination / "estructuras_3d.dxf")
    doc2.saveas(destination / "planta_seccion_2d.dxf")
    return {"surfaces": surfaces, "skipped_surfaces": skipped,
            "section_z_m": section_z, "contour_tolerance_m": contour_tolerance,
            "minimum_area_m2": minimum_area, "minimum_support_points": minimum_support,
            "minimum_hole_contour_area_m2": minimum_hole_area}, curves3, curves2


def validate_dxf(path):
    """Read the saved exchange file back and validate entity types and units."""
    doc = ezdxf.readfile(path)
    audit = doc.audit()
    counts, coordinates, vertices = Counter(), [], 0
    for entity in doc.modelspace():
        kind = entity.dxftype()
        counts[kind] += 1
        if kind == "POLYLINE":
            if not entity.is_3d_polyline:
                raise ValueError("Expected a 3D structural polyline")
            xyz = np.asarray([tuple(vertex.dxf.location) for vertex in entity.vertices])
        elif kind == "LWPOLYLINE":
            xy = np.asarray(list(entity.get_points("xy")))
            xyz = np.column_stack([xy, np.zeros(len(xy))])
        else:
            raise ValueError("Unexpected CAD entity: " + kind)
        if not np.isfinite(xyz).all():
            raise ValueError("Non-finite CAD coordinate")
        coordinates.extend(xyz)
        vertices += len(xyz)
        if not entity.has_xdata(APPID):
            raise ValueError("Missing source plane attribution")
    if audit.errors or audit.fixes or doc.units != ezdxf.units.M:
        raise ValueError("DXF audit failed or drawing units are not metres")
    xyz = np.asarray(coordinates)
    return {"file": Path(path).name, "bytes": Path(path).stat().st_size,
            "dxf_version": doc.dxfversion, "units": "metres", "entities": dict(counts),
            "entity_count": sum(counts.values()), "vertex_count": vertices,
            "point_entities": counts["POINT"], "audit_errors": len(audit.errors),
            "audit_fixes": len(audit.fixes),
            "bounds_m": [xyz.min(axis=0).tolist(), xyz.max(axis=0).tolist()] if len(xyz) else None,
            "dimensions_m": np.ptp(xyz, axis=0).tolist() if len(xyz) else None}


def preview(destination, curves3, curves2, section_z):
    # This preview contains only exported CAD curves; no raw cloud overlay can
    # conceal missing contours or make the CAD look more complete than it is.
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    colors = {"MUROS_CANDIDATOS": "#178059", "SUELO_CANDIDATO": "#007caa",
              "TECHO_CANDIDATO": "#9984c7", "VERTICAL_REVISAR": "#73828c",
              "HORIZONTAL_REVISAR": "#9fa6ac", "INCLINADO_REVISAR": "#b5731d",
              "VACIOS_NO_OBSERVADOS": "#ad5198", "AJUSTE_REVISAR": "#bf413a"}
    fig = plt.figure(figsize=(14, 7), layout="constrained")
    left = fig.add_subplot(121)
    right = fig.add_subplot(122, projection="3d")
    for item in curves2:
        xyz = item["xyz"]
        left.plot(xyz[:, 0], xyz[:, 1], color=colors[item["layer"]], linewidth=1.8)
    for item in curves3:
        xyz = item["xyz"]
        if item["closed"]:
            xyz = np.vstack([xyz, xyz[0]])
        right.plot(xyz[:, 0], xyz[:, 1], xyz[:, 2], color=colors[item["layer"]], linewidth=.7,
                   alpha=.4 if item["layer"] == "TECHO_CANDIDATO" else .85)
    left.set_aspect("equal", adjustable="datalim")
    left.grid(alpha=.2)
    left.set(xlabel="X local (m)", ylabel="Y local (m)",
             title=f"Planta: sección observada Z={section_z:.2f} m" if section_z is not None else "Sin altura de sección respaldada")
    right.set(xlabel="X local (m)", ylabel="Y local (m)", zlabel="Z local (m)", title="Contornos medidos en 3D")
    if curves3:
        all_xyz = np.concatenate([item["xyz"] for item in curves3])
        right.set_box_aspect(np.maximum(np.ptp(all_xyz, axis=0), .1))
    right.view_init(elev=35, azim=-65)
    fig.suptitle("ATLAS · CAD geométrico parcial · metros locales", fontsize=16)
    legend = [Line2D([0], [0], color=colors[key], label=label) for key, label in (
        ("MUROS_CANDIDATOS", "Muros candidatos"), ("SUELO_CANDIDATO", "Suelo candidato"),
        ("VERTICAL_REVISAR", "Otros planos / revisar"), ("VACIOS_NO_OBSERVADOS", "Vacíos sin confirmar"))]
    fig.legend(handles=legend, loc="lower center", bbox_to_anchor=(.5, -.06), ncols=4, frameon=False)
    fig.savefig(destination / "vista_cad.png", dpi=160, bbox_inches="tight")
    fig.savefig(destination / "vista_cad.svg", bbox_inches="tight")
    plt.close(fig)


def create_cad(input_path, output_path, session_path=None, section_z=None, **options):
    started = time.monotonic()
    source, destination = Path(input_path).resolve(), Path(output_path).resolve()
    if destination.exists():
        raise ValueError("El destino existe; usa un directorio nuevo para preservar el resultado anterior.")
    points, metadata = load_cloud(source)
    if session_path is None:
        session_path = next((path for path in (
            source.parent / "slam_session.txt", source.parent / "mapa" / "slam_session.txt",
            source.parent / "map" / "slam_session.txt") if path.is_file()), None)
    session, gravity = load_session_metadata(session_path)
    config = StructureConfig()
    print(f"ATLAS CAD: extrayendo planos de {len(points):,} mediciones…", flush=True)
    patches = extract(points, config)
    suggestions, semantics = _structural_suggestions(points, _patches(points, patches), gravity, SemanticGroupConfig())
    labels = {patch["id"]: label for patch, label, _, _ in suggestions}
    cut_method = "explicit_map_Z" if section_z is not None else "unavailable"
    if section_z is None and semantics["floor_level_m"] is not None:
        section_z = semantics["floor_level_m"] + 1.2
        cut_method = "1.20m_above_geometric_floor_hypothesis"
    destination.mkdir(parents=True, exist_ok=False)
    drawing, curves3, curves2 = export_drawings(patches, destination, labels=labels, section_z=section_z, **options)
    validation = [validate_dxf(destination / name) for name in ("estructuras_3d.dxf", "planta_seccion_2d.dxf")]
    preview(destination, curves3, curves2, section_z)
    source_hash_after = hashlib.sha256(source.read_bytes()).hexdigest()
    if source_hash_after != metadata["source_sha256"]:
        raise RuntimeError("La fuente cambió durante la conversión; el resultado requiere repetir la extracción.")
    report = {"schema": "atlas_structural_cad_v1", "source": str(source), **metadata,
        "source_unchanged": True, "raw_source_preserved": True, "georeferenced": False,
        "coordinate_frame": "unchanged_SLAM_map_Z_up", "units": "metres",
        "neural_network_used": False, "gravity_documented": gravity,
        "source_tracking_state": session.get("tracking_state"),
        "source_final_tracking_valid": session.get("tracking_state") == "2" and session.get("fatal_error") == "0",
        "source_tracking_gap_count": session.get("tracking_gap_count"),
        "model_complete": False, "semantic_labels_require_review": True,
        "section_height_method": cut_method, "structure_config": asdict(config),
        "semantic_diagnostics": semantics, **drawing, "files": validation,
        "cad_bytes": sum(item["bytes"] for item in validation), "elapsed_seconds": time.monotonic() - started,
        "limitations": [
            "Geometric approximation of the SLAM measurements, not surveyed accuracy or RTK coordinates.",
            "No unseen wall, doorway, corner, thickness, closed room or dimension is inferred.",
            "Holes represent unobserved support; they are not confirmed doors/windows.",
            "The 2D drawing is a bounded wall cross-section projected to XY; actual section Z is recorded in XDATA.",
            "No POINT entities, raw point cloud or triangle mesh is embedded.",
            "Small hole contours may be omitted for readability; no face/solid is filled across them.",
            "The original scan is preserved and is needed to review omitted or unsupported geometry."]}
    report["input_to_cad_size_ratio"] = metadata["input_bytes"] / report["cad_bytes"]
    write_json(destination / "cad_report.json", report)
    text = ("ATLAS · CAD derivado de mediciones\n\n"
            "estructuras_3d.dxf: polilíneas 3D de bordes de planos observados.\n"
            "planta_seccion_2d.dxf: corte de planos verticales; cada tramo conserva su plano fuente.\n"
            "Unidades: METROS. Marco: coordenadas locales originales del SLAM, Z arriba. NO RTK.\n"
            "Capas: muros/suelo/techo son sugerencias geométricas para revisión, no etiquetas entrenadas.\n"
            "El techo y etiquetas están apagados por defecto. VACIOS_NO_OBSERVADOS no confirma puertas.\n"
            f"Altura de corte Z local: {section_z if section_z is not None else 'sin soporte suficiente'} m.\n"
            f"Contornos simplificados con tolerancia máxima declarada {drawing['contour_tolerance_m']:.3f} m.\n"
            f"Superficies exportadas: {len(drawing['surfaces'])}. Consulte cad_report.json para ajustes y soporte.\n"
            "MODELO PARCIAL: no representa necesariamente todo el recorrido ni habitaciones cerradas.\n"
            f"Estado final del SLAM de origen: {session.get('tracking_state', 'desconocido')} (2=seguimiento; 3=perdido).\n"
            "No se infieren precisión topográfica, cotas certificadas, espesores ni geometría detrás de obstáculos.\n"
            "La nube y los datos crudos originales se conservan.\n")
    (destination / "LEEME.txt").write_text(text, encoding="utf-8")
    print(f"ATLAS CAD: {len(drawing['surfaces'])} planos, {validation[0]['entity_count']} contornos 3D, "
          f"{validation[1]['entity_count']} tramos de planta; {report['cad_bytes']/1024:.1f} KiB, "
          f"{report['input_to_cad_size_ratio']:.1f}× menos que el PLY.", flush=True)
    print(destination / "estructuras_3d.dxf", flush=True)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--session-metadata", type=Path)
    parser.add_argument("--section-z", type=float, help="Altura absoluta Z en el marco local SLAM (metros).")
    parser.add_argument("--contour-tolerance", type=float, default=.03)
    parser.add_argument("--minimum-area", type=float, default=.5)
    parser.add_argument("--minimum-support", type=int, default=300)
    args = parser.parse_args()
    try:
        create_cad(args.input, args.output, args.session_metadata, args.section_z,
                   contour_tolerance=args.contour_tolerance, minimum_area=args.minimum_area,
                   minimum_support=args.minimum_support)
    except (ValueError, OSError, RuntimeError) as error:
        print("ATLAS CAD: " + str(error), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
