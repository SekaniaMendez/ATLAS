#!/usr/bin/env python3
"""Train a small local proposal model from captured geometry, without touching labels."""
from __future__ import annotations

import argparse
from dataclasses import asdict, replace
import hashlib
import json
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "structure"))
from cloud_io import load_cloud, load_session_metadata
from structure_config import StructureConfig
from structural_model import CLASSES, FEATURE_NAMES, make_features, patch_inputs, pseudo_label, train, metrics, export_header


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def save_json(path, value):
    Path(path).write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")


def capture_id(path):
    path = Path(path)
    return path.parent.parent.name if path.parent.name in ("lidar", "map", "mapa") else path.parent.name


def annotation_audit(path, source_hash):
    """Read only. No AnnotationStore initialization, lock file, or revision changes."""
    directory = Path(path).parent / "anotaciones"
    manifest_path, annotations_path = directory / "manifest.json", directory / "annotations.json"
    if not manifest_path.is_file() or not annotations_path.is_file():
        return None, {"available": False, "reviewed_groups": 0}
    manifest, annotations = json.loads(manifest_path.read_text()), json.loads(annotations_path.read_text())
    if manifest["source"]["source_sha256"] != source_hash or annotations["source_sha256"] != source_hash:
        raise ValueError("Annotations belong to another source capture")
    if annotations.get("manifest_sha256") != sha256(manifest_path) or annotations.get("points_sha256") != sha256(directory / "points.npz"):
        raise ValueError("Annotations or point-order binding changed")
    entries = annotations["groups"]
    audit = {"available": True, "revision": annotations["revision"], "annotations_sha256": sha256(annotations_path),
             "manifest_sha256": sha256(manifest_path), "points_sha256": sha256(directory / "points.npz"),
             "reviewed_groups": sum(e["status"] == "reviewed" for e in entries.values()),
             "ignored_groups": sum(e["status"] == "ignored" for e in entries.values())}
    if not audit["reviewed_groups"] and not audit["ignored_groups"]:
        return (manifest, None), audit
    with np.load(directory / "points.npz", allow_pickle=False) as data:
        points, memberships = data["points"], data["point_group_ids"].copy()
    ids = [group["id"] for group in manifest["groups"]]
    for group in annotations.get("manual_groups", []):
        memberships[group["point_indices"]] = len(ids)
        ids.append(group["id"])
    labels, ignored = np.full(len(points), -1, dtype=int), np.zeros(len(points), dtype=bool)
    for index, identifier in enumerate(ids):
        entry = entries[identifier]
        if entry["status"] == "ignored":
            ignored[memberships == index] = True
        elif entry["status"] == "reviewed" and entry.get("provenance") == "human":
            labels[memberships == index] = {"wall": 1, "floor": 2}.get(entry["label"], 0)
    from scipy.spatial import cKDTree
    return (manifest, (cKDTree(points), labels, ignored)), audit


def extract_capture(path, cache_dir, *, allow_pseudo_labels):
    path = Path(path).resolve()
    source_hash = sha256(path)
    annotations, audit = annotation_audit(path, source_hash)
    annotation_hash = audit.get("annotations_sha256", "none")
    cache_key = hashlib.sha256((source_hash + annotation_hash + "structural-learning-v2").encode()).hexdigest()
    cache = Path(cache_dir) / (cache_key + ".json")
    if cache.exists():
        record = json.loads(cache.read_text())
        if not allow_pseudo_labels:
            record["samples"] = [s for s in record["samples"] if s["provenance"] == "human"]
        return record
    points, source = load_cloud(path)
    session = path.parent / "slam_session.txt"
    _, gravity = load_session_metadata(session if session.is_file() else None)
    if annotations is not None:
        gravity = gravity or bool(annotations[0].get("gravity_aligned", False))
    if not gravity:
        raise ValueError(f"No documented gravity alignment for {path}")
    # Deterministic real-point thinning bounds extraction cost. It is never
    # split between train/holdout, and does not create new coordinates.
    cell = np.floor(points / .06).astype(np.int64)
    _, first = np.unique(cell, axis=0, return_index=True)
    measured = points[np.sort(first)]
    if len(measured) > 140_000:
        measured = measured[np.linspace(0, len(measured) - 1, 140_000, dtype=int)]
    config = replace(StructureConfig(), distance_threshold_m=.035, normal_radius_m=.25,
                     ransac_iterations=700, max_plane_hypotheses=48, min_support_points=60,
                     min_area_m2=.08, max_patches=120)
    from plane_geometry import extract
    print(f"Extracting {capture_id(path)}: {len(measured)} measured points…", flush=True)
    started = time.monotonic()
    raw_patches = extract(measured, config)
    patches = [{"id": patch["id"], "normal": patch["normal"], "origin": patch["origin"],
                "vertices_map": patch["vertices"] @ patch["axes"].T + patch["origin"],
                "area_m2": patch["area_m2"], "support_count": len(patch["support_indices"]),
                "rmse_m": patch["rmse_m"], "support_indices": patch["support_indices"]}
               for patch in raw_patches]
    z05, z95 = np.quantile(points[:, 2], [.05, .95])
    samples = []
    ignored_patches, mixed_review_patches = 0, 0
    for patch in patches:
        inputs = patch_inputs(patch, patches, z05, z95, gravity_aligned=gravity)
        label, provenance, human_coverage = None, None, 0.
        if annotations is not None and annotations[1] is not None:
            tree, human_labels, ignored = annotations[1]
            distance, index = tree.query(measured[patch["support_indices"]])
            matched = distance <= 1e-4
            if np.any(ignored[index[matched]]):
                ignored_patches += 1
                continue
            values = human_labels[index[matched]]
            human_coverage = float(np.sum(values >= 0) / len(index))
            if human_coverage >= .8:
                counts = np.bincount(values[values >= 0], minlength=3)
                if counts.max() / counts.sum() >= .9:
                    label, provenance = int(counts.argmax()), "human"
            if label is None and np.any(values >= 0):
                # A rule must not silently replace partial/contradictory human
                # evidence. Ask for a consistent review of the patch instead.
                mixed_review_patches += 1
                continue
        if label is None:
            label, provenance = pseudo_label(inputs), "geometric_pseudo_label"
        if label is None:
            continue
        samples.append({"capture_id": capture_id(path), "source_sha256": source_hash, "patch_id": patch["id"],
                        "features": make_features(inputs).tolist(), "inputs": asdict(inputs), "label": label,
                        "label_name": CLASSES[label], "provenance": provenance, "human_coverage": human_coverage})
    record = {"capture_id": capture_id(path), "source_path": str(path.relative_to(ROOT)) if path.is_relative_to(ROOT) else str(path),
              "source_sha256": source_hash,
              "canonical_xyz_sha256": hashlib.sha256(np.asarray(points, dtype="<f8").tobytes()).hexdigest(),
              "source_point_count": len(points), "extraction_point_count": len(measured),
              "session_sha256": sha256(session) if session.is_file() else None,
              "gravity_aligned": gravity, "annotations": audit, "extraction_config": asdict(config),
              "ignored_patches_excluded": ignored_patches, "partially_reviewed_patches_excluded": mixed_review_patches,
              "elapsed_s": time.monotonic() - started,
              "samples": samples}
    save_json(cache, record)
    print(f"  {len(samples)} patches, labels={dict(zip(CLASSES,np.bincount([s['label'] for s in samples],minlength=3).tolist()))}", flush=True)
    if not allow_pseudo_labels:
        record["samples"] = [s for s in samples if s["provenance"] == "human"]
    return record


def split_records(records, heldout_capture):
    ids = [record["capture_id"] for record in records]
    hashes = [record["source_sha256"] for record in records]
    canonical = [record.get("canonical_xyz_sha256", record["source_sha256"]) for record in records]
    if len(ids) != len(set(ids)) or len(hashes) != len(set(hashes)) or len(canonical) != len(set(canonical)):
        raise ValueError("Duplicate capture identity/source hash would contaminate the split")
    if ids.count(heldout_capture) != 1:
        raise ValueError("Choose exactly one existing capture for holdout")
    train_rows = [row for record in records if record["capture_id"] != heldout_capture for row in record["samples"]]
    holdout_rows = [row for record in records if record["capture_id"] == heldout_capture for row in record["samples"]]
    if not train_rows or not holdout_rows:
        raise ValueError("Both complete-capture splits need samples")
    return train_rows, holdout_rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, action="append", required=True)
    parser.add_argument("--holdout-capture", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--cache", type=Path, default=ROOT / "build" / "structural-learning-cache")
    parser.add_argument("--allow-pseudo-labels", action="store_true")
    parser.add_argument("--leave-one-capture-out", action="store_true", help="Report fixed-hyperparameter whole-capture folds; never changes the final model.")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if any((args.output / name).exists() for name in ("structural_patch_mlp.json", "training_report.json")):
        raise ValueError("Choose an empty model directory; existing trained assets are never silently replaced")
    args.cache.mkdir(parents=True, exist_ok=True)
    records = [extract_capture(path, args.cache, allow_pseudo_labels=args.allow_pseudo_labels) for path in args.input]
    training, heldout = split_records(records, args.holdout_capture)
    x, y = np.asarray([row["features"] for row in training]), np.array([row["label"] for row in training])
    hx, hy = np.asarray([row["features"] for row in heldout]), np.array([row["label"] for row in heldout])
    model = train(x, y, weights=[3 if row["provenance"] == "human" else 1 for row in training])
    model["status"] = "provisional_geometric_bootstrap"
    model["anchor_authority"] = False
    model["holdout_capture"] = args.holdout_capture
    model["training_source_sha256"] = sorted({row["source_sha256"] for row in training})
    human_count = sum(row["provenance"] == "human" for row in training + heldout)
    report = {"schema_version": 1, "classes": CLASSES, "feature_names": FEATURE_NAMES,
              "status": "provisional_geometric_bootstrap", "human_labeled_patches": human_count,
              "trained_on_holdout": False, "normalization_fit_on_holdout": False,
              "independent_semantic_validation": False, "unseen_location_validation": False,
              "metrics_meaning": "Agreement with declared reference labels; pseudo-label agreement is NOT object-recognition accuracy.",
              "same_location_risk": "Capture identities differ, but physical location identity is unverified; same room may appear in both splits.",
              "training": metrics(model, x, y), "heldout": metrics(model, hx, hy),
              "train_capture_ids": sorted({row["capture_id"] for row in training}),
              "holdout_capture_ids": [args.holdout_capture],
              "train_source_sha256": model["training_source_sha256"],
              "holdout_source_sha256": sorted({row["source_sha256"] for row in heldout}),
              "captures": [{key: value for key, value in record.items() if key != "samples"} for record in records]}
    report["implementation_sha256"] = {str(path.relative_to(ROOT)): sha256(path) for path in
        (Path(__file__), Path(__file__).with_name("structural_model.py"), ROOT / "tools/structure/plane_geometry.py")}
    if args.leave_one_capture_out:
        folds = []
        for capture in records:
            fold_train, fold_test = split_records(records, capture["capture_id"])
            fold_model = train([row["features"] for row in fold_train], [row["label"] for row in fold_train],
                               weights=[3 if row["provenance"] == "human" else 1 for row in fold_train])
            folds.append({"holdout_capture": capture["capture_id"], "metrics": metrics(fold_model,
                [row["features"] for row in fold_test], [row["label"] for row in fold_test])})
        report["leave_one_capture_out"] = {"hyperparameters_fixed": True, "used_for_model_selection": False, "folds": folds}
    samples = {"schema_version": 1, "feature_names": FEATURE_NAMES,
               "samples": [{**row, "split": "holdout" if row["capture_id"] == args.holdout_capture else "train"}
                           for record in records for row in record["samples"]]}
    save_json(args.output / "training_samples.json", samples)
    save_json(args.output / "structural_patch_mlp.json", model)
    export_header(model, args.output / "structural_patch_mlp.hpp")
    report["model_sha256"] = sha256(args.output / "structural_patch_mlp.json")
    report["header_sha256"] = sha256(args.output / "structural_patch_mlp.hpp")
    report["samples_sha256"] = sha256(args.output / "training_samples.json")
    save_json(args.output / "training_report.json", report)
    print(json.dumps({"train": report["training"], "holdout": report["heldout"], "human_labeled_patches": human_count}, indent=2), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
