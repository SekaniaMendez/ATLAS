#!/usr/bin/env python3
"""Independent measured floor plans, clipped to explicit local elevation bands."""
import argparse
from collections import Counter
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import re
import sys

from ezdxf.addons import r12writer
import numpy as np
import shapely
from shapely.geometry import Polygon

if __package__:
    from .cloud_io import load_cloud
    from .plane_geometry import extract
    from .structure_config import StructureConfig
    from .export_cad import section_segments, world_vertices, simplify_contour
    from .export_cad_compatible import measured_mesh, validate_r12
    from .scene_report import write_json
else:
    from cloud_io import load_cloud
    from plane_geometry import extract
    from structure_config import StructureConfig
    from export_cad import section_segments, world_vertices, simplify_contour
    from export_cad_compatible import measured_mesh, validate_r12
    from scene_report import write_json


def validate_levels(config):
    """Bands may share an edge, but their interiors must not overlap."""
    if isinstance(config, (str, Path)):
        config = json.loads(Path(config).read_text(encoding="utf-8"))
    values = config.get("levels") if isinstance(config, dict) else config
    if not isinstance(values, list) or not values:
        raise ValueError("levels must be a nonempty list")
    result, used = [], set()
    for value in values:
        if not isinstance(value, dict):
            raise ValueError("Each level must be an object")
        level = dict(value)
        identifier = level.get("id")
        if (not isinstance(identifier, str) or not re.fullmatch(r"[a-z][a-z0-9_-]{0,63}", identifier)
                or identifier in used):
            raise ValueError("Level IDs must be unique safe lowercase filenames")
        used.add(identifier)
        for key in ("z_min_m", "z_max_m", "section_z_m"):
            if isinstance(level.get(key), bool) or not isinstance(level.get(key), (int, float)) or not math.isfinite(level[key]):
                raise ValueError("Missing or nonfinite level elevation: " + key)
        if not level["z_min_m"] < level["z_max_m"]:
            raise ValueError("Level band must have positive height")
        if not level["z_min_m"] <= level["section_z_m"] <= level["z_max_m"]:
            raise ValueError("Section elevation must lie inside its level band")
        if "floor_z_m" in level and (isinstance(level["floor_z_m"], bool)
                or not isinstance(level["floor_z_m"], (int, float)) or not math.isfinite(level["floor_z_m"])):
            raise ValueError("Invalid floor elevation")
        level.setdefault("name", identifier.replace("_", " "))
        if not isinstance(level["name"], str):
            raise ValueError("Level name must be text")
        result.append(level)
    ordered = sorted(result, key=lambda level: level["z_min_m"])
    if any(a["z_max_m"] > b["z_min_m"] for a, b in zip(ordered[:-1], ordered[1:])):
        raise ValueError("Level bands overlap")
    return result


def _clip_halfspace(vertices, heights, boundary, keep_above):
    """Sutherland–Hodgman clipping with actual edge intersections, no hull."""
    if not len(vertices):
        return np.empty((0, 3)), np.empty(0)
    out, out_z = [], []
    for i in range(len(vertices)):
        a, b = vertices[i - 1], vertices[i]
        za, zb = heights[i - 1], heights[i]
        inside_a = za >= boundary if keep_above else za <= boundary
        inside_b = zb >= boundary if keep_above else zb <= boundary
        if inside_a != inside_b:
            t = (boundary - za) / (zb - za)
            out.append(a + t * (b - a)); out_z.append(boundary)
        if inside_b:
            out.append(b); out_z.append(zb)
    return np.asarray(out).reshape(-1, 3), np.asarray(out_z)


def clipped_components(patch, z_min, z_max):
    """Clip the exact measured triangle union once, before any XY projection.

    Union original shared vertices first: independently clipping adjacent
    triangles can round the same edge intersection differently and cause GEOS
    to lose narrow regions when merging the resulting almost-shared edges.
    A single UV height strip avoids that topology loss without snapping.
    """
    _, faces = measured_mesh(patch)
    local = np.asarray(patch["vertices"], dtype=float)
    if np.max(np.abs(local[:, 2])) > 1e-6:
        raise ValueError("Floor-plan support must be planar in its local UV frame")
    measured = shapely.union_all(shapely.polygons(local[faces, :2]))
    if not measured.is_valid:
        raise ValueError("Measured triangle union is invalid")
    low, high = local[:, :2].min(axis=0) - 1., local[:, :2].max(axis=0) + 1.
    rectangle = np.array([[low[0], low[1], 0.], [high[0], low[1], 0.],
                          [high[0], high[1], 0.], [low[0], high[1], 0.]])
    heights = world_vertices(patch, rectangle[:, :2])[:, 2]
    strip, heights = _clip_halfspace(rectangle, heights, z_min, True)
    strip, _ = _clip_halfspace(strip, heights, z_max, False)
    if len(strip) < 3:
        return []
    combined = measured.intersection(Polygon(strip[:, :2]))
    if not combined.is_valid:
        raise ValueError("Clipped support union is invalid")
    pieces = [combined] if combined.geom_type == "Polygon" else getattr(combined, "geoms", [])
    return [p for p in pieces if p.geom_type == "Polygon" and p.is_valid and p.area > 1e-10]


def context_curves(patch, polygon):
    """Projected boundaries with their true XYZ source endpoints inside the band.

    Rank-one projection gives a segment for each clipped connected component.
    Its XY interior may represent material at different heights, so context is
    not an exact wall cut or a claim that a doorway is closed.
    """
    reduced, displacement = simplify_contour(polygon, .03)
    outer = world_vertices(patch, np.asarray(reduced.exterior.coords))
    _, singular, _ = np.linalg.svd(np.asarray(patch["axes"])[0:2, 0:2])
    if singular[-1] < 1e-9:
        xy = outer[:, :2]
        _, _, directions = np.linalg.svd(xy - xy.mean(axis=0), full_matrices=False)
        along = (xy - xy.mean(axis=0)) @ directions[0]
        ends = outer[[int(np.argmin(along)), int(np.argmax(along))]]
        return [ends] if np.linalg.norm(ends[1, :2] - ends[0, :2]) > .02 else [], displacement
    return [world_vertices(patch, np.asarray(ring.coords))
            for ring in [reduced.exterior, *reduced.interiors]], displacement


def export_level(patches, level, path):
    records, components, skipped = [], [], []
    counts = Counter()
    with r12writer(path, fixed_tables=False) as drawing:
        for patch in patches:
            if patch["kind"] != "vertical":
                counts["nonvertical_patches_skipped"] += 1
                continue
            try:
                pieces = clipped_components(patch, level["z_min_m"], level["z_max_m"])
            except ValueError as error:
                skipped.append({"patch_id": patch["id"], "reason": str(error)})
                continue
            if not pieces:
                counts["vertical_patches_outside_band"] += 1
                continue
            counts["vertical_patches_in_band"] += 1
            for index, polygon in enumerate(pieces):
                component_id = f"{patch['id']}:{index}"
                context, displacement = context_curves(patch, polygon)
                components.append({"id": component_id, "patch_id": patch["id"],
                    "frame_origin_xyz_m": np.asarray(patch["origin"]).tolist(),
                    "frame_axes_columns": np.asarray(patch["axes"]).tolist(),
                    "clip_z_bounds_m": [level["z_min_m"], level["z_max_m"]],
                    "clipped_outer_uv_m": list(polygon.exterior.coords),
                    "clipped_holes_uv_m": [list(r.coords) for r in polygon.interiors],
                    "context_simplification_displacement_m": displacement})
                exact = section_segments(patch, polygon, level["section_z_m"], minimum_length=.02)
                for role, layer, color, curves in (("clipped_vertical_context", "CONTEXTO_ALTURA", 8, context),
                                                    ("exact_wall_section", "CORTE_MUROS", 3, exact)):
                    for curve in curves:
                        for a, b in zip(curve[:-1], curve[1:]):
                            if np.linalg.norm(a[:2] - b[:2]) <= 1e-6:
                                continue
                            xyz = np.asarray([a, b])
                            if (xyz[:, 2].min() < level["z_min_m"] - 1e-7
                                    or xyz[:, 2].max() > level["z_max_m"] + 1e-7):
                                raise ValueError("Clipped source segment escapes its floor band")
                            xy0 = np.column_stack([xyz[:, :2], np.zeros(2)])
                            rounded = np.round(xy0, 6)
                            drawing.add_line(tuple(rounded[0]), tuple(rounded[1]), layer=layer, color=color)
                            records.append({"entity_index_zero_based": len(records), "patch_id": patch["id"],
                                "component_id": component_id, "role": role, "layer": layer,
                                "source_endpoints_xyz_m": xyz.tolist(), "cad_endpoints_xyz_m": rounded.tolist(),
                                "clip_z_bounds_m": [level["z_min_m"], level["z_max_m"]],
                                "section_z_m": level["section_z_m"] if role == "exact_wall_section" else None})
                            counts[role + "_lines"] += 1
    return {"level": level, "file": Path(path).name, "counts": dict(counts),
            "entities": records, "clipped_components": components, "skipped": skipped,
            "validation": validate_r12(path)}


def preview_plans(destination, reports):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    fig, axes = plt.subplots(1, len(reports), figsize=(7 * len(reports), 7), squeeze=False,
                             sharex=True, sharey=True, layout="constrained")
    coordinates = [np.asarray(record["cad_endpoints_xyz_m"])[:, :2]
                   for report in reports for record in report["entities"]]
    if coordinates:
        all_xy = np.concatenate(coordinates)
        low, high = all_xy.min(axis=0), all_xy.max(axis=0)
        padding = np.maximum((high - low) * .05, .3)
    else:
        low, high, padding = np.zeros(2), np.ones(2), np.full(2, .3)
    for axis, report in zip(axes[0], reports):
        for role, color, width in (("clipped_vertical_context", "#bbc3c9", .8),
                                    ("exact_wall_section", "#137450", 1.8),
                                    ("measured_stair_footprint", "#008bab", 1.0)):
            for record in report["entities"]:
                if record["role"] == role:
                    xy = np.asarray(record["cad_endpoints_xyz_m"])
                    axis.plot(xy[:, 0], xy[:, 1], color=color, linewidth=width)
        level = report["level"]
        axis.set_title(f"{level['name']}\nContexto Z {level['z_min_m']:.2f} a {level['z_max_m']:.2f} m · corte Z {level['section_z_m']:.2f} m")
        axis.set(xlim=(low[0]-padding[0], high[0]+padding[0]), ylim=(low[1]-padding[1], high[1]+padding[1]),
                 xlabel="X local (m)", ylabel="Y local (m)")
        axis.set_aspect("equal", adjustable="box"); axis.grid(alpha=.18)
        if not report["entities"]:
            axis.text(.5, .5, "Sin soporte vertical medido en esta banda", transform=axis.transAxes, ha="center")
    legend = [Line2D([0], [0], color="#137450", lw=1.8, label="Corte exacto de muro"),
              Line2D([0], [0], color="#bbc3c9", lw=1, label="Contexto dentro de esta altura")]
    if any(record["role"] == "measured_stair_footprint" for report in reports for record in report["entities"]):
        legend.append(Line2D([0], [0], color="#008bab", lw=1, label="Escalera: soporte medido entre plantas"))
    fig.legend(handles=legend,
               loc="upper center", bbox_to_anchor=(.5, -.01), ncol=len(legend), frameon=False)
    fig.suptitle("ATLAS · plantas separadas por altura · misma escala y coordenadas", fontsize=15)
    fig.savefig(Path(destination) / "vista_plantas.png", dpi=160, bbox_inches="tight")
    plt.close(fig)


def create_floor_plans(source, levels_config, destination, *, prepared=None):
    levels = validate_levels(levels_config)
    source, destination = Path(source).resolve(), Path(destination).resolve()
    if destination.exists():
        raise ValueError("El destino ya existe; elige un directorio nuevo")
    config = StructureConfig(max_plane_hypotheses=128, max_patches=320)
    if prepared is None:
        points, metadata = load_cloud(source)
        patches = extract(points, config)
    else:
        points, metadata, patches = prepared  # Trusted in-process cache, never a CLI pickle.
    if hashlib.sha256(source.read_bytes()).hexdigest() != metadata["source_sha256"]:
        raise ValueError("Source does not match the supplied measured support")
    destination.mkdir(parents=True, exist_ok=False)
    reports = [export_level(patches, level, destination / (level["id"] + ".dxf")) for level in levels]
    preview_plans(destination, reports)
    if hashlib.sha256(source.read_bytes()).hexdigest() != metadata["source_sha256"]:
        raise ValueError("Source changed during export")
    report = {"schema": "atlas_height_separated_floor_plans_v1", "source": str(source), **metadata,
        "source_unchanged": True, "extraction_config": asdict(config), "input_points": len(points),
        "units": "metres", "drawing_scale": "one_coordinate_unit_equals_one_metre",
        "coordinate_frame": "unchanged_SLAM_XY_with_CAD_Z_zero", "levels": reports,
        "georeferenced": False, "neural_network_used": False, "native_CAD_open_verified": False,
        "limitations": ["Explicit wall-context bands are an interpretation to review, not precise storey/slab boundaries or automatic floor recognition.",
            "Context projects only measured vertical support inside its band, across multiple heights; it can include lintels.",
            "Exact sections preserve observed gaps at the specified height; no missing wall is completed.",
            "Context source endpoints belong to the clipped component; the joining 3D chord need not itself be an observed edge.",
            "All LINE coordinates are local metres with Z=0; original heights and per-entity source support are external in this report.",
            "Coverage is partial measured structure, not a complete surveyed or georeferenced building.",
            "DXF re-read/audit does not verify native CAD application stability."]}
    write_json(destination / "floor_plans_report.json", report)
    write_json(destination / "levels.json", {"levels": levels})
    (destination / "LEEME.txt").write_text("ATLAS · PLANTAS INDEPENDIENTES POR ALTURA\n\n"
        "1 unidad = 1 metro. Seleccionar METROS al importar. XY original del SLAM; Z=0 en los DXF.\n"
        "CORTE_MUROS (verde): intersección exacta a la altura indicada en levels.json.\n"
        "CONTEXTO_ALTURA (gris): soporte vertical recortado al intervalo de esta planta, proyectado a XY.\n"
        "El contexto puede incluir dinteles; no confirma que una puerta esté cerrada. No une huecos ni completa paredes no medidas.\n"
        "Los intervalos/plantas son hipótesis revisables. Los puntos fuente y sus coordenadas no cambian.\n"
        "Los intervalos Z son bandas de contexto de paredes; no son límites exactos del entrepiso.\n"
        "floor_plans_report.json conserva la procedencia XYZ y recorte por cada entidad.\n"
        "La auditoría DXF no garantiza que AutoCAD funcione en esta Mac; no se reclama precisión RTK ni topográfica.\n",
        encoding="utf-8")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--levels", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    try:
        report = create_floor_plans(args.input, args.levels, args.output)
        print(json.dumps({level["file"]: level["counts"] for level in report["levels"]}, indent=2))
    except (ValueError, OSError, RuntimeError) as error:
        print("ATLAS plantas: " + str(error), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
