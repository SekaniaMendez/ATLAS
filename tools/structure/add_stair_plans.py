#!/usr/bin/env python3
"""Add reviewed measured stair footprints to existing height-separated plans."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import shutil

import ezdxf
from ezdxf.addons import r12writer
import numpy as np
from shapely.geometry import Polygon

if __package__:
    from .export_cad_compatible import validate_r12
    from .export_floor_plans import preview_plans
else:
    from export_cad_compatible import validate_r12
    from export_floor_plans import preview_plans


def measured_stair_records(evidence):
    """Keep disconnected components and holes, without filling missing treads."""
    records, seen = [], set()
    for feature in evidence["features"]:
        identifier = feature["id"]
        if not isinstance(identifier, str) or identifier in seen:
            raise ValueError("Stair feature IDs must be unique strings")
        seen.add(identifier)
        kind = feature["kind"]
        if kind not in ("tread", "landing"):
            raise ValueError("Unknown measured stair feature kind")
        rings = [np.asarray(ring, dtype=float) for ring in
                 [feature["outline_xyz_m"], *feature.get("holes_xyz_m", [])]]
        for ring in rings:
            if (ring.ndim != 2 or ring.shape[1] != 3 or len(ring) < 4
                    or not np.isfinite(ring).all()
                    or not np.allclose(ring[0], ring[-1], rtol=0., atol=1e-8)):
                raise ValueError("Measured stair contours must be finite closed XYZ rings")
        polygon = Polygon(rings[0][:, :2], [ring[:, :2] for ring in rings[1:]])
        if not polygon.is_valid or polygon.area <= 1e-8:
            raise ValueError("Invalid measured stair XY support")
        for ring_index, ring in enumerate(rings):
            for a, b in zip(ring[:-1], ring[1:]):
                if np.linalg.norm(a[:2] - b[:2]) < 1e-6:
                    continue
                xyz = np.array([a, b])
                cad = np.column_stack([xyz[:, :2], np.zeros(2)])
                records.append({"feature_id": identifier, "kind": kind,
                    "ring_index": ring_index, "is_hole": ring_index > 0,
                    "role": "measured_stair_footprint",
                    "layer": "ESCALERA_MEDIDA" if kind == "tread" else "DESCANSO_MEDIDO",
                    "source_endpoints_xyz_m": xyz.tolist(),
                    "cad_endpoints_xyz_m": np.round(cad, 6).tolist(),
                    "projection_scope": "reviewed_interstorey_connection_shown_on_both_floors",
                    "is_wall_section": False})
    if not records:
        raise ValueError("No measured stair outlines to export")
    return records


def create_stair_plans(base_directory, evidence_path, destination):
    base, evidence_path, out = map(Path, (base_directory, evidence_path, destination))
    if out.exists():
        raise ValueError("Destination already exists; use a new directory")
    original = json.loads((base / "floor_plans_report.json").read_text())
    evidence = json.loads(evidence_path.read_text())
    source = Path(original["source"])
    digest = hashlib.sha256(source.read_bytes()).hexdigest()
    if digest != original["source_sha256"] or digest != evidence["source_sha256"]:
        raise ValueError("Stair evidence and plans must use the same unchanged source")
    additions = measured_stair_records(evidence)
    # Verify every base LINE against its provenance before reproducing it.
    for level in original["levels"]:
        filename = level["file"]
        if Path(filename).name != filename:
            raise ValueError("Invalid base DXF filename")
        entities = list(ezdxf.readfile(base / filename).modelspace())
        if len(entities) != len(level["entities"]):
            raise ValueError("Base DXF and report differ")
        for entity, record in zip(entities, level["entities"]):
            if (entity.dxftype() != "LINE" or entity.dxf.layer != record["layer"]
                    or not np.allclose([entity.dxf.start, entity.dxf.end],
                        record["cad_endpoints_xyz_m"], rtol=0., atol=1e-9)):
                raise ValueError("Base LINE differs from reported coordinates")
    out.mkdir(parents=True)
    report = copy.deepcopy(original)
    # Retain auxiliary evidence, but keep the old audit scoped to base walls.
    for key in ("level_evidence_file", "native_CAD_diagnostic_file", "independent_audit_file"):
        filename = report.pop(key, None)
        if filename is not None and Path(filename).name == filename and (base / filename).is_file():
            target = "auditoria_planos_base.json" if key == "independent_audit_file" else filename
            shutil.copy2(base / filename, out / target)
            report["base_independent_audit_file" if key == "independent_audit_file" else key] = target
    for level in report["levels"]:
        level["base_entity_count"] = len(level["entities"])
        level["entities"].extend(copy.deepcopy(additions))
        with r12writer(out / level["file"], fixed_tables=False) as drawing:
            for index, record in enumerate(level["entities"]):
                record["entity_index_zero_based"] = index
                a, b = record["cad_endpoints_xyz_m"]
                color = {"CORTE_MUROS": 3, "CONTEXTO_ALTURA": 8,
                         "ESCALERA_MEDIDA": 4, "DESCANSO_MEDIDO": 5}[record["layer"]]
                drawing.add_line(tuple(a), tuple(b), layer=record["layer"], color=color)
        level["counts"]["measured_stair_footprint_lines"] = len(additions)
        level["validation"] = validate_r12(out / level["file"])
    report["stair_evidence_file"] = "escalera_medida.json"
    report["base_plans_directory"] = str(base.resolve())
    report["stair_projection_on_both_floors"] = True
    report["limitations"].extend([
        "Stair footprints are an explicit interstorey projection on both drawings, not wall sections clipped to each floor band.",
        "Only observed tread/landing support is outlined; tread count, full width and concealed portions are not completed.",
        "Stair interpretation is geometric and reviewed for this capture; it is not a trained semantic model."])
    (out / "floor_plans_report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
    shutil.copy2(evidence_path, out / "escalera_medida.json")
    shutil.copy2(base / "levels.json", out / "levels.json")
    (out / "LEEME.txt").write_text("DESCRIPCIÓN DE LOS PLANOS BASE (MUROS)\n" + (base / "LEEME.txt").read_text() +
        "\nESCALERA ENTRE PLANTAS\n"
        "ESCALERA_MEDIDA (cian): contornos de huellas observadas, proyectadas en ambos planos.\n"
        "DESCANSO_MEDIDO (azul): soporte observado de descansos, si está disponible.\n"
        "Esta conexión entre niveles conserva todas las alturas medidas en su propia capa; no es otro corte de muros.\n"
        "No se completan peldaños, anchos ni contornos ocultos. El detalle es parcial y requiere revisión para acotar obra.\n"
        "escalera_medida.json conserva cotas, soporte y límites de interpretación.\n", encoding="utf-8")
    preview_plans(out, report["levels"])
    if hashlib.sha256(source.read_bytes()).hexdigest() != digest:
        raise ValueError("Source changed during export")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", type=Path, required=True)
    parser.add_argument("--stairs", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = create_stair_plans(args.base, args.stairs, args.output)
    print(json.dumps({level["file"]: level["counts"] for level in result["levels"]}, indent=2))


if __name__ == "__main__":
    main()
