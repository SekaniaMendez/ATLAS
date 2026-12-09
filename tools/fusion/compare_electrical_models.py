"""Compare masks for outlets and electrical panels on reserved native ATLAS photographs."""
import argparse
import hashlib
import json
import os
from collections import defaultdict
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment

from tools.fusion import detect_survey_objects as survey

CLASSES = ("electrical outlet", "electrical panel")
MIN_IOU = .5
BOUNDARY_PX = 3
SIGN_OVERLAP = .5
LABELS = {"electrical outlet": "Toma", "electrical panel": "Tablero",
          "subaru-facade": "Rótulo de fachada", "subaru-white-display": "Expositor blanco"}
SETTINGS = {"confidence": .20, "size": 960, "device": "cpu"}


def read(path):
    return json.loads(path.read_text())


def save(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + "\n")


def annotations(local_path, signs_path, session):
    frames = {}
    classes = read(local_path)
    if tuple(classes["classes"]) != CLASSES:
        raise ValueError(f"Orden de clases inesperado en {local_path}.")
    local = classes["frames"]
    fit = {f["seq"] for f in local if f["split"] in {"train", "val"} and f["session"] == session}
    test = [f for f in local if f["split"] == "test"] + read(signs_path)["frames"]
    for f in test:
        seq = f["seq"]
        if seq in frames or seq in fit or f["session"] != session or f["split"] != "test":
            raise ValueError(f"Vistas repetidas, fuga o sesión incompatible en {seq}.")
        if f.get("scope", "full_frame") not in {"sign_rois", "full_frame"}:
            raise ValueError(f"Alcance de anotación no admitido en {seq}.")
        if f.get("scope") == "sign_rois" and not f.get("rois"):
            raise ValueError(f"Faltan las regiones del rótulo en {seq}.")
        frames[seq] = {**f, "objects": [{**o, "class_name": CLASSES[o["class_id"]]} for o in f["objects"]]}
    return dict(sorted(frames.items()))


def candidate_predictions(session, seqs, weights):
    os.environ.setdefault("YOLO_CONFIG_DIR", str(survey.ROOT / "build/yolo-config"))
    os.environ.setdefault("MPLCONFIGDIR", str(survey.ROOT / "build/yolo-config"))
    import torch
    from ultralytics import YOLO, __version__

    model = YOLO(weights)
    if set(model.names.values()) != set(CLASSES):
        raise ValueError(f"Clases del candidato incompatibles: {model.names}")
    frames = []
    for seq in seqs:
        path = session / "camera" / f"{seq:08d}.jpg"
        bgr = cv2.imread(str(path), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
        meta = read(path.with_suffix(".json"))
        if bgr is None or (meta["height"], meta["width"]) != bgr.shape[:2]:
            raise ValueError(f"Foto e intrínsecos incompatibles en {seq}")
        height, width = bgr.shape[:2]
        upright = cv2.rotate(bgr, cv2.ROTATE_90_CLOCKWISE)
        result = model.predict(upright, imgsz=SETTINGS["size"], conf=SETTINGS["confidence"],
                               device=SETTINGS["device"], agnostic_nms=True, retina_masks=True,
                               verbose=False)[0]
        detections = survey.segments(result, height, dict(zip(CLASSES, CLASSES)))
        frames.append({"seq": seq, "width": width, "height": height, "detections": detections})
    return {"session": session.name, "model": weights.name, "classes": model.names,
            "checkpoint_sha256": hashlib.sha256(weights.read_bytes()).hexdigest(),
            "threshold": SETTINGS["confidence"], "input_size": SETTINGS["size"],
            "device": SETTINGS["device"], "ultralytics_version": __version__,
            "torch_version": str(torch.__version__), "frames": frames}


def mask(poly, shape):
    points = np.asarray(poly, dtype=np.float32)
    if points.ndim != 2 or points.shape[1] != 2 or len(points) < 3 or not np.isfinite(points).all():
        raise ValueError("Polígono degenerado.")
    plane = np.zeros(shape, np.uint8)
    cv2.fillPoly(plane, [np.rint(points).astype(np.int32)], 1)
    if not plane.any():
        raise ValueError("Polígono completamente fuera del fotograma.")
    return plane


def iou(a, b):
    inter = cv2.countNonZero(cv2.bitwise_and(a, b))
    return inter / (cv2.countNonZero(a) + cv2.countNonZero(b) - inter)


def boundary_f1(a, b):
    x, y, w, h = cv2.boundingRect(cv2.bitwise_or(a, b))
    a, b = (v[y:y+h, x:x+w] for v in (a, b))
    def inner(v):
        return v - cv2.erode(v, np.ones((3, 3), np.uint8), borderType=cv2.BORDER_CONSTANT, borderValue=0)
    def within(first, other):
        dist = cv2.distanceTransform(1 - other, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
        return float(np.mean(dist[first != 0] <= BOUNDARY_PX))
    a, b = inner(a), inner(b)
    p, r = within(b, a), within(a, b)
    return 2 * p * r / (p + r) if p + r else 0.


def score_frame(f, detections):
    shape = (f["height"], f["width"])
    rows, signs = [], []
    for cls in CLASSES:
        preds = [(idx, mask(p["polygon"], shape)) for idx, p in enumerate(detections) if p["class_name"] == cls]
        if f.get("scope") == "sign_rois":
            for r in f["rois"]:
                roi = mask(r["polygon"], shape)
                area = cv2.countNonZero(roi)
                hits = []
                for idx, p in preds:
                    overlap = cv2.countNonZero(cv2.bitwise_and(p, roi))
                    if overlap / min(area, cv2.countNonZero(p)) >= SIGN_OVERLAP:
                        hits.append(idx)
                signs.append({"seq": f["seq"], "object_id": r["object_id"], "class_name": cls,
                              "false_predictions": hits})
            continue
        objects = [o for o in f["objects"] if o["class_name"] == cls]
        refs = [mask(o["polygon"], shape) for o in objects]
        scores = np.array([[iou(g, p) for _, p in preds] for g in refs]).reshape(len(refs), len(preds))
        matches = {}
        if refs and preds:
            # Prioritize the number of valid TPs, then maximize their total IoU.
            reward = np.where(scores >= MIN_IOU, min(scores.shape) + 1 + scores, 0)
            rr, cc = linear_sum_assignment(-reward)
            matches = {r: c for r, c in zip(rr, cc) if scores[r, c] >= MIN_IOU}
        for r, o in enumerate(objects):
            c = matches.get(r)
            rows.append({"seq": f["seq"], "group": f["group"], "class_name": cls, "object_id": o["object_id"],
                         "prediction": preds[c][0] if c is not None else None,
                         "state": "TP" if c is not None else "FN",
                         "iou": float(scores[r, c]) if c is not None else 0.,
                         "boundary_f1": boundary_f1(refs[r], preds[c][1]) if c is not None else 0.})
        for c, (idx, _) in enumerate(preds):
            if c not in matches.values():
                rows.append({"seq": f["seq"], "group": f["group"], "class_name": cls,
                             "prediction": idx, "state": "FP"})
    return rows, signs


def avg(items, field):
    return round(sum(row[field] for row in items) / len(items), 5) if items else None


def summarize(rows, signs):
    metrics = {}
    for cls in CLASSES:
        evaluated = [r for r in rows if r["class_name"] == cls]
        tp, fp, fn = (sum(r["state"] == state for r in evaluated) for state in ("TP", "FP", "FN"))
        gt = [r for r in evaluated if r["state"] != "FP"]
        groups = defaultdict(list)
        by_pass = defaultdict(list)
        for r in gt:
            groups[r["object_id"]].append(r)
            by_pass[r["group"]].append(r)
        def views(rr):
            return {"views": len(rr), "tp": sum(r["state"] == "TP" for r in rr),
                    "mean_iou": avg(rr, "iou"), "mean_boundary_f1": avg(rr, "boundary_f1")}
        metrics[cls] = {"instances": len(gt), "physical_objects": len(groups), "tp": tp, "fp": fp, "fn": fn,
                        "precision": tp / (tp + fp) if tp + fp else None,
                        "recall": tp / len(gt) if gt else None, "mean_iou": avg(gt, "iou"),
                        "mean_boundary_f1": avg(gt, "boundary_f1"),
                        "by_object": {key: views(rr) for key, rr in sorted(groups.items())},
                        "by_group": {key: views(rr) for key, rr in sorted(by_pass.items())}}
    counts = {}
    for group in sorted({r["object_id"] for r in signs}):
        counts[group] = {}
        for cls in CLASSES:
            subset = [r for r in signs if r["object_id"] == group and r["class_name"] == cls]
            counts[group][cls] = {"views": len(subset), "views_with_fp": sum(bool(r["false_predictions"]) for r in subset),
                                  "fp_masks": sum(len(r["false_predictions"]) for r in subset)}
    return {"full_frame": metrics, "signs": counts}


def negative_frames(frames, rows):
    """Both classes on fully inspected pictures without visible target instances."""
    counts = {}
    groups = defaultdict(set)
    for f in frames.values():
        if f.get("scope", "full_frame") == "full_frame" and not f["objects"]:
            groups[f["group"]].add(f["seq"])
    for group, seqs in groups.items():
        counts[group] = {}
        for cls in CLASSES:
            fp = [r["seq"] for r in rows
                  if r["seq"] in seqs and r["state"] == "FP" and r["class_name"] == cls]
            counts[group][cls] = {"views": len(seqs), "views_with_fp": len(set(fp)),
                                  "fp_masks": len(fp)}
    return counts


def paired(first, second):
    def index(items, cls):
        return {(r["seq"], r["object_id"]): r for r in items if r["class_name"] == cls and r["state"] == "TP"}
    result = {}
    for cls in CLASSES:
        left, right = index(first, cls), index(second, cls)
        same = sorted(left.keys() & right.keys())
        result[cls] = {"matched_by_both": len(same)}
        for key, table in (("actual", left), ("candidato", right)):
            rr = [table[k] for k in same]
            result[cls][key] = {"mean_iou": avg(rr, "iou"), "mean_boundary_f1": avg(rr, "boundary_f1")}
    return result


def indexed(report, frames):
    pred = {f["seq"]: f for f in report["frames"]}
    if len(report["frames"]) != len(pred) or set(frames) != set(pred):
        raise ValueError("Anotaciones y predicciones no contienen las mismas vistas.")
    for seq, f in frames.items():
        if any(f[key] != pred[seq][key] for key in ("width", "height")):
            raise ValueError(f"Dimensiones incompatibles en {seq}")
    return pred


def draw_comparison(frames, predictions, session, path, candidate_label="Candidato ajustado", residual_signs=()):
    from PIL import Image, ImageDraw, ImageFont
    def typeface(size):
        for font_name in ("Arial.ttf", "DejaVuSans.ttf", "/System/Library/Fonts/Supplemental/Arial.ttf"):
            try:
                return ImageFont.truetype(font_name, size)
            except OSError:
                continue
        return ImageFont.load_default(size=size)
    font, title = typeface(16), typeface(19)
    groups = defaultdict(list)
    for f in frames.values():
        for o in f["objects"] + f.get("rois", []):
            groups[o["object_id"]].append((f, o))
    def example(members):
        for f, o in members:
            if o.get("illustrate"):
                return f, o
        full = []
        for f, o in members:
            x, y = np.array(o["polygon"]).T
            if x.min() > 2 and y.min() > 2 and x.max() < f["width"]-3 and y.max() < f["height"]-3:
                full.append((f, o))
        views = full or members
        return views[len(views)//2]
    examples = []
    for object_id, members in groups.items():
        f, obj = example(members)
        examples.append((f, obj, ""))
        residual = next((r for r in residual_signs if r["object_id"] == object_id
                         and r["class_name"] == "electrical panel" and r["false_predictions"]), None)
        if residual and f["seq"] != residual["seq"]:
            rf = frames[residual["seq"]]
            roi = next(r for r in rf["rois"] if r["object_id"] == object_id)
            examples.append((rf, roi, "  ·  Falso tablero del candidato"))
    width, height = 360, 240
    paper = Image.new("RGB", (width*3, 64 + len(examples)*(height+32)), "white")
    ink = ImageDraw.Draw(paper)
    ink.text((8,2), "Mismas fotos y recortes  |  Cian = referencia   Violeta = máscara del modelo", fill="#242730", font=title)
    for column, heading in enumerate(["Fotografía original", "YOLOE actual", candidate_label]):
        ink.text((column*width+8,37), heading, fill="#242730", font=font)
    for rank, (f, obj, note) in enumerate(examples):
        seq = f["seq"]
        upright = lambda poly: [(f["height"]-1-y, x) for x, y in poly]
        im = Image.open(session / "camera" / f"{seq:08d}.jpg").transpose(Image.Transpose.ROTATE_270).convert("RGB")
        poly = upright(obj["polygon"])
        px, py = np.array(poly).T
        zoom = min(width/max(85, 1.6*np.ptp(px)), height/max(70, 1.6*np.ptp(py)))
        w, h = min(im.width, width/zoom), min(im.height, height/zoom)
        x = min(max(0, (px.max()+px.min()-w)/2), max(0, im.width-w))
        y = min(max(0, (py.max()+py.min()-h)/2), max(0, im.height-h))
        box = (int(x), int(y), int(x+w), int(y+h))
        zoom = min(width/(box[2]-box[0]), height/(box[3]-box[1]))
        inner_w, inner_h = round((box[2]-box[0])*zoom), round((box[3]-box[1])*zoom)
        left, top = (width-inner_w)//2, (height-inner_h)//2
        crop = Image.new("RGB", (width, height), "#e7e9ea")
        crop.paste(im.crop(box).resize((inner_w, inner_h), Image.Resampling.LANCZOS), (left, top))
        def xy(points):
            return [(left+(u-box[0])*zoom, top+(v-box[1])*zoom) for u,v in points]
        row_y = 64+rank*(height+32)
        label = LABELS.get(obj.get("class_name", obj["object_id"]), obj["object_id"])
        caption = f"{label}  ·  Foto {seq}{note}"
        if "class_name" in obj:
            caption += f"  ·  {obj['object_id']}"
        ink.text((8,row_y), caption, fill="#242730", font=font)
        paper.paste(crop, (0,row_y+26))
        for i, pred in enumerate(predictions):
            tile = crop.convert("RGBA")
            overlay = Image.new("RGBA", tile.size)
            mask_draw = ImageDraw.Draw(overlay)
            for m in pred[seq]["detections"]:
                if m["class_name"] == obj.get("class_name", "electrical panel"):
                    coords = xy(upright(m["polygon"]))
                    mask_draw.polygon(coords, fill=(248,63,219,38))
                    mask_draw.line(coords+[coords[0]], fill=(248,63,219,255), width=3)
            tile = Image.alpha_composite(tile, overlay).convert("RGB")
            dst = ImageDraw.Draw(tile)
            coords = xy(poly)
            dst.line(coords+[coords[0]], fill="#00d7e2", width=1)
            if overlay.getbbox() is None:
                dst.rectangle((4, 4, 97, 23), fill="#242730")
                dst.text((8, 4), "Sin máscara", fill="white", font=font)
            paper.paste(tile, ((i+1)*width,row_y+26))
    paper.save(path, quality=92)


def run(args):
    frames = annotations(args.local, args.signs, args.session.name)
    args.output.mkdir(exist_ok=True, parents=True)
    if args.mode == "run":
        baseline = args.output / "actual.json"
        if baseline.exists():
            raise FileExistsError(f"Use una carpeta de salida nueva para inferencia: {baseline}")
        survey.detect(SimpleNamespace(session=args.session, output=baseline, weights=args.baseline_weights,
                                      frames=list(frames), stride=1, cable_tiles=False, **SETTINGS))
        candidate = args.output / "candidato.json"
        save(candidate, candidate_predictions(args.session, frames, args.weights))
    else:
        baseline, candidate = args.baseline, args.candidate
    models = [read(p) for p in (baseline, candidate)]
    predictions = [indexed(model, frames) for model in models]
    result = {"session": args.session.name, "full_frames": sum(f.get("scope") != "sign_rois" for f in frames.values()),
              "sign_only_frames": sum(f.get("scope") == "sign_rois" for f in frames.values()),
              "candidate_label": args.candidate_label,
              "policy": {"iou_required": MIN_IOU, "boundary_tolerance_native_px": BOUNDARY_PX,
                         "sign_overlap_min_smaller_area": SIGN_OVERLAP,
                         "quality_denominator": "All GT instance views on exhaustively labeled full frames, missed=0.",
                         "paired_denominator": "Only the same GT instances matched by both models at the IoU threshold.",
                         "sign_scope": "Only the traced ROIs are scored on sign frames; separate from full-frame FP."},
              "inputs_sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in (args.local,args.signs)},
              "models": {}}
    for key, source, model in zip(("actual", "candidato"), models, predictions):
        for field, expected in {"input_size": SETTINGS["size"], "threshold": SETTINGS["confidence"], "session": args.session.name}.items():
            if source[field] != expected:
                raise ValueError(f"{key}: {field} incompatible.")
        rows, signs = [], []
        for seq, f in frames.items():
            metric, signal = score_frame(f, model[seq]["detections"])
            rows.extend(metric)
            signs.extend(signal)
        result["models"][key] = {"checkpoint_sha256": source["checkpoint_sha256"], **summarize(rows, signs),
                                 "negative_full_frames": negative_frames(frames, rows),
                                 "instances": rows, "sign_instances": signs}
    results = result["models"]
    result["same_instances"] = paired(results["actual"]["instances"], results["candidato"]["instances"])
    save(args.output / "comparacion.json", result)
    draw_comparison(frames, predictions, args.session, args.output / "comparacion.jpg", args.candidate_label,
                    results["candidato"]["sign_instances"])
    for key, model in results.items():
        print(key, json.dumps({cls: {k:v for k,v in d.items() if k!="by_object"} for cls,d in model["full_frame"].items()}))
        print(key, json.dumps(model["signs"]))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="mode", required=True)
    for name in ("run", "score"):
        cmd = sub.add_parser(name)
        cmd.add_argument("session", type=Path)
        cmd.add_argument("local", type=Path, help="Local training/validation/test annotation manifest.")
        cmd.add_argument("signs", type=Path, help="Reserved sign ROI and parking-control manifest.")
        if name == "run":
            cmd.add_argument("weights", type=Path, help="Fine-tuned, fixed-head two-class weights.")
            cmd.add_argument("--baseline-weights", type=Path, default=survey.ROOT/"build/yolo-assets/yoloe-11s-seg.pt")
        else:
            cmd.add_argument("baseline", type=Path, help="Raw detector report from the production vocabulary.")
            cmd.add_argument("candidate", type=Path, help="Raw two-class candidate report.")
        cmd.add_argument("output", type=Path)
        cmd.add_argument("--candidate-label", default="Candidato ajustado")
    run(p.parse_args())
