"""Small local patch MLP. Its output is a proposal, never a SLAM constraint."""
from dataclasses import asdict, dataclass
import json
from pathlib import Path

import numpy as np

CLASSES = ["other", "wall", "floor"]
FEATURE_NAMES = ["abs_nz", "log1p_area_m2", "log1p_support_count", "rmse_m",
                 "log1p_extent_major_m", "log1p_extent_minor_m", "vertical_extent_m",
                 "relative_height", "scene_vertical_span_m", "wall_above_m", "wall_below_m",
                 "gravity_aligned"]
FEATURE_MIN = np.array([0, 0, 0, 0, 0, 0, 0, -1, 0, 0, 0, 0], dtype=np.float64)
FEATURE_MAX = np.array([1, np.log1p(200), np.log1p(2_000_000), .30,
                        np.log1p(50), np.log1p(50), 15, 2, 30, 15, 15, 1], dtype=np.float64)


@dataclass(frozen=True)
class PatchInputs:
    abs_nz: float
    area_m2: float
    support_count: float
    rmse_m: float
    extent_major_m: float
    extent_minor_m: float
    vertical_extent_m: float
    relative_height: float
    scene_vertical_span_m: float
    wall_above_m: float
    wall_below_m: float
    gravity_aligned: float


def make_features(inputs):
    """Feature order and clipping are shared exactly with the generated C++ header."""
    values = np.array(list(asdict(inputs).values()), dtype=np.float64)
    if not np.isfinite(values).all():
        raise ValueError("Patch inputs must be finite")
    for index in (1, 2, 4, 5):
        values[index] = np.log1p(max(0, values[index]))
    values[0] = abs(values[0])
    return np.clip(values, FEATURE_MIN, FEATURE_MAX)


def patch_inputs(patch, patches, z05, z95, *, gravity_aligned):
    """Use measured patch vertices in the unchanged metric, gravity-aligned frame.

    Eigenvalue-derived extents and XY radii avoid a yaw-dependent bounding box.
    Relative vertical context prevents a normal's arbitrary sign deciding floor.
    """
    vertices = np.asarray(patch["vertices_map"], dtype=np.float64)
    origin = np.asarray(patch["origin"], dtype=np.float64)
    normal = np.asarray(patch["normal"], dtype=np.float64)
    if vertices.ndim != 2 or vertices.shape[1] != 3 or len(vertices) < 3:
        raise ValueError("A patch needs at least three vertices")
    centered = vertices - vertices.mean(axis=0)
    eigenvalues = np.linalg.eigvalsh(centered.T @ centered / len(vertices))
    extents = np.sqrt(12 * np.maximum(eigenvalues, 0))
    radius = float(np.linalg.norm(vertices[:, :2] - origin[:2], axis=1).max())
    above, below = 0., 0.
    for wall in patches:
        if abs(float(wall["normal"][2])) > .25 or wall["area_m2"] < .15 or wall["support_count"] < 80:
            continue
        wall_vertices, wall_origin = np.asarray(wall["vertices_map"]), np.asarray(wall["origin"])
        wall_radius = float(np.linalg.norm(wall_vertices[:, :2] - wall_origin[:2], axis=1).max())
        if np.linalg.norm(wall_origin[:2] - origin[:2]) > radius + wall_radius + .5:
            continue
        above = max(above, float(wall_vertices[:, 2].max() - origin[2]))
        below = max(below, float(origin[2] - wall_vertices[:, 2].min()))
    span = max(0., float(z95 - z05))
    return PatchInputs(abs(float(normal[2])), float(patch["area_m2"]), float(patch["support_count"]),
                       float(patch["rmse_m"]), float(extents[2]), float(extents[1]),
                       float(np.ptp(vertices[:, 2])), float((origin[2] - z05) / max(span, .5)),
                       span, above, below, float(gravity_aligned))


def pseudo_label(inputs):
    """Conservative weak supervision, explicitly not human truth or validation."""
    if not inputs.gravity_aligned:
        return None
    if (inputs.abs_nz <= .20 and inputs.area_m2 >= .60 and inputs.vertical_extent_m >= 1.40
            and inputs.extent_major_m >= 1.4 and inputs.extent_minor_m >= .5
            and inputs.support_count >= 80 and inputs.rmse_m <= .04):
        return 1
    if (inputs.abs_nz >= np.cos(np.deg2rad(12)) and inputs.area_m2 >= .8
            and inputs.wall_above_m >= 1.4 and inputs.wall_below_m <= .5
            and inputs.scene_vertical_span_m >= 1.8 and inputs.relative_height <= .35
            and inputs.support_count >= 80 and inputs.rmse_m <= .03):
        return 2
    return 0


def _softmax(logits):
    exponent = np.exp(logits - np.max(logits, axis=-1, keepdims=True))
    return exponent / np.sum(exponent, axis=-1, keepdims=True)


def _dot(left, right):
    # These matrices are tiny. Explicit reductions also avoid platform BLAS
    # floating-point status warnings without hiding actual nonfinite results.
    return np.einsum("...i,ij->...j", left, right, optimize=False)


def infer(model, features):
    features = np.asarray(features, dtype=np.float64)
    if features.shape[-1:] != (len(FEATURE_NAMES),) or not np.isfinite(features).all():
        raise ValueError("Expected finite 12-feature rows")
    raw = np.clip(features, FEATURE_MIN, FEATURE_MAX)
    normalized = np.clip((raw - model["mean"]) / np.asarray(model["scale"]), -6, 6)
    hidden = np.tanh(_dot(normalized, np.asarray(model["w1"])) + model["b1"])
    probabilities = _softmax(_dot(hidden, np.asarray(model["w2"])) + model["b2"])
    # Geometry without a gravity reference must never propose floor/wall anchors.
    return np.where(np.asarray(raw[..., 11] >= .5)[..., None], probabilities, [1., 0., 0.])


def train(features, labels, *, weights=None, seed=23, epochs=1800, hidden=16):
    features, labels = np.asarray(features, dtype=float), np.asarray(labels, dtype=int)
    if features.ndim != 2 or features.shape[1] != 12 or len(features) != len(labels) or not len(labels):
        raise ValueError("Training requires matching 12-feature samples and labels")
    if not np.isfinite(features).all() or set(labels) != {0, 1, 2}:
        raise ValueError("Training needs finite observations of all three classes")
    features = np.clip(features, FEATURE_MIN, FEATURE_MAX)
    mean, scale = features.mean(axis=0), features.std(axis=0)
    scale = np.maximum(scale, .05)
    x = np.clip((features - mean) / scale, -6, 6)
    rng = np.random.default_rng(seed)
    parameters = {"w1": rng.normal(0, .15, (12, hidden)), "b1": np.zeros(hidden),
                  "w2": rng.normal(0, .15, (hidden, 3)), "b2": np.zeros(3)}
    counts = np.bincount(labels, minlength=3)
    sample_weights = len(labels) / (3 * counts[labels])
    if weights is not None:
        sample_weights *= np.asarray(weights, dtype=float)
    if not np.isfinite(sample_weights).all() or (sample_weights <= 0).any():
        raise ValueError("Sample weights must be finite and positive")
    sample_weights /= sample_weights.sum()
    targets = np.eye(3)[labels]
    first = {key: np.zeros_like(value) for key, value in parameters.items()}
    second = {key: np.zeros_like(value) for key, value in parameters.items()}
    for step in range(1, epochs + 1):
        h = np.tanh(_dot(x, parameters["w1"]) + parameters["b1"])
        probability = _softmax(_dot(h, parameters["w2"]) + parameters["b2"])
        delta = (probability - targets) * sample_weights[:, None]
        hidden_delta = _dot(delta, parameters["w2"].T) * (1 - h * h)
        gradients = {"w2": _dot(h.T, delta) + .001 * parameters["w2"], "b2": delta.sum(axis=0),
                     "w1": _dot(x.T, hidden_delta) + .001 * parameters["w1"], "b1": hidden_delta.sum(axis=0)}
        for key in parameters:
            first[key] = .9 * first[key] + .1 * gradients[key]
            second[key] = .999 * second[key] + .001 * gradients[key] ** 2
            parameters[key] -= .01 * (first[key] / (1 - .9 ** step)) / (np.sqrt(second[key] / (1 - .999 ** step)) + 1e-8)
    return {"schema_version": 1, "model_type": "normalized_mlp_tanh_softmax", "classes": CLASSES,
            "feature_names": FEATURE_NAMES, "feature_min": FEATURE_MIN.tolist(), "feature_max": FEATURE_MAX.tolist(),
            "mean": mean.tolist(), "scale": scale.tolist(), **{key: value.tolist() for key, value in parameters.items()},
            "training": {"seed": seed, "epochs": epochs, "hidden_units": hidden, "l2": .001,
                         "normalization": "training_capture_samples_only", "threshold_tuned_on_holdout": False}}


def metrics(model, features, labels):
    labels = np.asarray(labels, dtype=int)
    probabilities = infer(model, features)
    predictions = probabilities.argmax(axis=1)
    confusion = np.zeros((3, 3), dtype=int)
    np.add.at(confusion, (labels, predictions), 1)
    recall = np.divide(confusion.diagonal(), confusion.sum(axis=1), out=np.zeros(3), where=confusion.sum(axis=1) > 0)
    return {"samples": len(labels), "agreement": float(np.mean(predictions == labels)),
            "confusion_rows_reference_columns_prediction": confusion.tolist(),
            "reference_class_counts": dict(zip(CLASSES, confusion.sum(axis=1).tolist())),
            "per_class_recall": dict(zip(CLASSES, recall.tolist())),
            "macro_recall_present_classes": float(recall[confusion.sum(axis=1) > 0].mean()),
            "mean_negative_log_likelihood": float(-np.log(np.maximum(probabilities[np.arange(len(labels)), labels], 1e-12)).mean())}


def export_header(model, path):
    """Generate dependency-free C++17 inference with row-major training weights."""
    def values(array):
        return ",".join(format(float(item), ".17g") for item in np.asarray(array).ravel())
    hidden = len(model["b1"])
    lines = ["// Generated local provisional model; proposals only, never automatic anchors.",
             "#pragma once", "#include <array>", "#include <algorithm>", "#include <cmath>",
             "#include <cstddef>", "#include <initializer_list>", "namespace atlas::learning {",
             "enum class StructuralClass : unsigned { Other=0, Wall=1, Floor=2 };",
             "using StructuralFeatures = std::array<double,12>;",
             "struct StructuralPatchInputs { double abs_nz, area_m2, support_count, rmse_m, extent_major_m, extent_minor_m, vertical_extent_m, relative_height, scene_vertical_span_m, wall_above_m, wall_below_m, gravity_aligned; };",
             "struct StructuralPrediction { std::array<double,3> probabilities{1,0,0}; StructuralClass label=StructuralClass::Other; bool valid=false; };",
             f"inline constexpr std::size_t kStructuralHidden={hidden};"]
    for key, array in (("feature_min", FEATURE_MIN), ("feature_max", FEATURE_MAX),
                       *((key, model[key]) for key in ("mean", "scale", "w1", "b1", "w2", "b2"))):
        lines.append(f"inline constexpr std::array<double,{np.asarray(array).size}> structural_{key} = {{{values(array)}}};")
    lines.extend([
        "inline StructuralFeatures make_structural_features(const StructuralPatchInputs& p) noexcept {",
        " StructuralFeatures x{std::abs(p.abs_nz),p.area_m2,p.support_count,p.rmse_m,p.extent_major_m,p.extent_minor_m,p.vertical_extent_m,p.relative_height,p.scene_vertical_span_m,p.wall_above_m,p.wall_below_m,p.gravity_aligned};",
        " for(std::size_t i: {1u,2u,4u,5u}) { if(std::isfinite(x[i])) x[i]=std::log1p(std::max(0.0,x[i])); }",
        " for(std::size_t i=0;i<12;++i) if(std::isfinite(x[i])) x[i]=std::clamp(x[i],structural_feature_min[i],structural_feature_max[i]); return x; }",
        "inline StructuralPrediction predict_structural_patch(const StructuralFeatures& raw) noexcept {",
        " StructuralPrediction result; for(double v:raw) if(!std::isfinite(v)) return result; if(raw[11]<0.5) return result;",
        " StructuralFeatures x{}; for(std::size_t i=0;i<12;++i) x[i]=std::clamp((std::clamp(raw[i],structural_feature_min[i],structural_feature_max[i])-structural_mean[i])/structural_scale[i],-6.0,6.0);",
        " std::array<double,kStructuralHidden> h{}; for(std::size_t j=0;j<kStructuralHidden;++j) { double v=structural_b1[j];for(std::size_t i=0;i<12;++i)v+=x[i]*structural_w1[i*kStructuralHidden+j];h[j]=std::tanh(v); }",
        " std::array<double,3> logits{}; for(std::size_t c=0;c<3;++c){logits[c]=structural_b2[c];for(std::size_t j=0;j<kStructuralHidden;++j)logits[c]+=h[j]*structural_w2[j*3+c];}",
        " double peak=*std::max_element(logits.begin(),logits.end()),sum=0; for(std::size_t c=0;c<3;++c){result.probabilities[c]=std::exp(logits[c]-peak);sum+=result.probabilities[c];}for(double& p:result.probabilities)p/=sum;",
        " result.label=static_cast<StructuralClass>(std::max_element(result.probabilities.begin(),result.probabilities.end())-result.probabilities.begin());result.valid=true;return result; }",
        "} // namespace atlas::learning", ""])
    Path(path).write_text("\n".join(lines), encoding="utf-8")
