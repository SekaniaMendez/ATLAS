"""Local inference, complete-capture splits, and generated C++ parity."""
from dataclasses import replace
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "learning"))
from structural_model import FEATURE_MIN, FEATURE_MAX, PatchInputs, make_features, patch_inputs, pseudo_label, train, infer, export_header
from train_structural import split_records, annotation_audit, sha256


def plane(origin, normal, vertices, area=4, support=500):
    return {"origin": np.asarray(origin, float), "normal": np.asarray(normal, float),
            "vertices_map": np.asarray(vertices, float), "area_m2": area,
            "support_count": support, "rmse_m": .01}


def training_fixture():
    rows, labels = [], []
    rng = np.random.default_rng(3)
    for label in range(3):
        for index in range(14):
            raw = PatchInputs(1 if label != 1 else .02, 3 + index / 5, 300 + index * 10, .01,
                              3, 2, .02 if label != 1 else 2.8,
                              0 if label == 2 else 1 if label == 0 else .5,
                              2.8, 2.8 if label == 2 else 0, 2.8 if label == 0 else 0, 1)
            features = make_features(raw)
            features[:11] += rng.normal(0, .002, 11)
            rows.append(features); labels.append(label)
    return np.asarray(rows), np.asarray(labels)


class StructuralLearningTest(unittest.TestCase):
    def test_features_are_yaw_and_translation_invariant(self):
        floor = plane([1, 1, 0], [0, 0, 1], [[0, 0, 0], [2, 0, 0], [2, 2, 0], [0, 2, 0]])
        wall = plane([0, 1, 1.4], [1, 0, 0], [[0, 0, 0], [0, 2, 0], [0, 2, 2.8], [0, 0, 2.8]])
        patches = [floor, wall]
        original = make_features(patch_inputs(floor, patches, 0, 2.8, gravity_aligned=True))
        angle = .73
        rotation = np.array([[np.cos(angle), -np.sin(angle), 0], [np.sin(angle), np.cos(angle), 0], [0, 0, 1]])
        offset = np.array([20, -13, 8])
        transformed = [{**item, "origin": rotation @ item["origin"] + offset,
                        "normal": rotation @ item["normal"],
                        "vertices_map": item["vertices_map"] @ rotation.T + offset} for item in patches]
        altered = make_features(patch_inputs(transformed[0], transformed, 8, 10.8, gravity_aligned=True))
        np.testing.assert_allclose(original, altered, rtol=1e-12, atol=1e-12)

    def test_floor_ceiling_and_gravity_require_context_not_normal_sign(self):
        floor = PatchInputs(1, 4, 400, .01, 3, 2, .02, 0, 2.8, 2.8, 0, 1)
        self.assertEqual(pseudo_label(floor), 2)
        self.assertEqual(pseudo_label(replace(floor, relative_height=1, wall_above_m=0, wall_below_m=2.8)), 0)
        self.assertEqual(pseudo_label(replace(floor, wall_above_m=0)), 0)
        self.assertIsNone(pseudo_label(replace(floor, gravity_aligned=0)))
        np.testing.assert_allclose(make_features(floor), make_features(replace(floor, abs_nz=-1)))

    def test_normalization_uses_training_rows_and_training_is_reproducible(self):
        x, y = training_fixture()
        model = train(x, y, epochs=500)
        np.testing.assert_allclose(model["mean"], np.clip(x, FEATURE_MIN, FEATURE_MAX).mean(axis=0), atol=1e-12)
        self.assertEqual(model, train(x, y, epochs=500))
        self.assertGreater((infer(model, x).argmax(axis=1) == y).mean(), .95)
        unknown_gravity = x.copy(); unknown_gravity[:, 11] = 0
        np.testing.assert_array_equal(infer(model, unknown_gravity), np.tile([1, 0, 0], (len(x), 1)))

    def test_split_rejects_same_source_or_capture_in_both_partitions(self):
        records = [{"capture_id": "a", "source_sha256": "hash-a", "samples": [{"feature": 1}]},
                   {"capture_id": "b", "source_sha256": "hash-b", "samples": [{"feature": 2}]}]
        self.assertEqual(split_records(records, "b"), ([{"feature": 1}], [{"feature": 2}]))
        with self.assertRaises(ValueError):
            split_records([records[0], {**records[1], "source_sha256": "hash-a"}], "b")
        with self.assertRaises(ValueError):
            split_records([records[0], {**records[1], "capture_id": "a"}], "a")

    def test_generated_cpp_matches_python_features_and_probabilities(self):
        compiler = shutil.which("c++") or shutil.which("clang++")
        if not compiler:
            self.skipTest("No C++ compiler available")
        model = json.loads((ROOT / "config/models/structural_patch_v1/structural_patch_mlp.json").read_text())
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            export_header(model, root / "model.hpp")
            source = '''#include "model.hpp"
#include <iostream>
#include <iomanip>
int main(){using namespace atlas::learning;StructuralPatchInputs input{};
while(std::cin>>input.abs_nz>>input.area_m2>>input.support_count>>input.rmse_m>>input.extent_major_m>>input.extent_minor_m>>input.vertical_extent_m>>input.relative_height>>input.scene_vertical_span_m>>input.wall_above_m>>input.wall_below_m>>input.gravity_aligned){
auto f=make_structural_features(input);auto p=predict_structural_patch(f);std::cout<<std::setprecision(17);
for(auto v:f)std::cout<<v<<" ";for(auto v:p.probabilities)std::cout<<v<<" ";std::cout<<p.valid<<"\\n";}}
'''
            (root / "main.cpp").write_text(source)
            subprocess.run([compiler, "-std=c++17", "-O2", str(root / "main.cpp"), "-o", str(root / "parity")], check=True, capture_output=True)
            rng = np.random.default_rng(42)
            raw = np.column_stack([rng.uniform(-1, 1, 30), rng.uniform(0, 300, 30), rng.uniform(0, 2e6, 30),
                                   rng.uniform(0, .5, 30), rng.uniform(0, 50, (30, 3)), rng.uniform(-2, 3, 30),
                                   rng.uniform(0, 40, (30, 3)), np.ones(30)])
            raw[-1, 11] = 0
            expected_features = np.array([make_features(PatchInputs(*row)) for row in raw])
            text = "\n".join(" ".join(map(str, row)) for row in raw) + "\n"
            output = subprocess.run([str(root / "parity")], input=text, text=True, capture_output=True, check=True)
            actual = np.loadtxt(output.stdout.splitlines())
            np.testing.assert_allclose(actual[:, :12], expected_features, atol=1e-12)
            np.testing.assert_allclose(actual[:, 12:15], infer(model, expected_features), atol=1e-12)
            self.assertEqual(actual[-1, -1], 0)

    def test_packaged_model_hashes_split_and_normalization_match_report(self):
        directory = ROOT / "config/models/structural_patch_v1"
        report = json.loads((directory / "training_report.json").read_text())
        model = json.loads((directory / "structural_patch_mlp.json").read_text())
        rows = json.loads((directory / "training_samples.json").read_text())["samples"]
        self.assertEqual(sha256(directory / "structural_patch_mlp.json"), report["model_sha256"])
        self.assertEqual(sha256(directory / "structural_patch_mlp.hpp"), report["header_sha256"])
        self.assertEqual(sha256(directory / "training_samples.json"), report["samples_sha256"])
        training = [row for row in rows if row["split"] == "train"]
        heldout = [row for row in rows if row["split"] == "holdout"]
        self.assertFalse({row["capture_id"] for row in training} & {row["capture_id"] for row in heldout})
        self.assertFalse({row["source_sha256"] for row in training} & {row["source_sha256"] for row in heldout})
        np.testing.assert_allclose(model["mean"], np.clip([row["features"] for row in training], FEATURE_MIN, FEATURE_MAX).mean(axis=0))
        self.assertFalse(report["independent_semantic_validation"])
        self.assertEqual(report["human_labeled_patches"], sum(row["provenance"] == "human" for row in rows))
        with tempfile.TemporaryDirectory() as temporary:
            generated = Path(temporary) / "model.hpp"; export_header(model, generated)
            self.assertEqual(generated.read_bytes(), (directory / "structural_patch_mlp.hpp").read_bytes())

    def test_annotation_audit_never_creates_missing_label_files(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "measurements.ply"
            source.write_text("unused")
            before = list(Path(directory).iterdir())
            result, audit = annotation_audit(source, "abc")
            self.assertIsNone(result)
            self.assertFalse(audit["available"])
            self.assertEqual(list(Path(directory).iterdir()), before)

    def test_annotation_audit_uses_manual_groups_and_excludes_ignored_points(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); folder = root / "anotaciones"; folder.mkdir()
            source = root / "measured.ply"; source.write_text("fixture")
            points = np.array([[0,0,0],[1,0,0],[0,1,0]], dtype=np.float32)
            np.savez_compressed(folder / "points.npz", points=points, point_group_ids=np.array([0,0,1]))
            manifest = {"source":{"source_sha256":sha256(source)}, "groups":[{"id":"base"},{"id":"noise"}], "gravity_aligned":True}
            (folder / "manifest.json").write_text(json.dumps(manifest))
            annotations = {"revision":2,"source_sha256":sha256(source),"manifest_sha256":sha256(folder / "manifest.json"),
                           "points_sha256":sha256(folder / "points.npz"),
                           "groups":{"base":{"status":"reviewed","label":"floor","provenance":"human"},
                                     "noise":{"status":"ignored"},
                                     "manual-000001":{"status":"reviewed","label":"wall","provenance":"human"}},
                           "manual_groups":[{"id":"manual-000001","point_indices":[1]}]}
            (folder / "annotations.json").write_text(json.dumps(annotations))
            before = {path.name:path.read_bytes() for path in folder.iterdir()}
            (_, (_, labels, ignored)), audit = annotation_audit(source, sha256(source))
            np.testing.assert_array_equal(labels,[2,1,-1]);np.testing.assert_array_equal(ignored,[False,False,True])
            self.assertEqual(audit["reviewed_groups"],2)
            self.assertEqual(before,{path.name:path.read_bytes() for path in folder.iterdir()})


if __name__ == "__main__":
    unittest.main()
