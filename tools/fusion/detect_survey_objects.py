"""Screen native ATLAS photographs with YOLOE and export unrotated pixel masks for 3D projection."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[2]
VOCABULARY = {
    "electrical outlet": ["electrical outlet", "wall socket"],
    "electrical cable": ["electrical cable", "wire"],
    "electrical conduit": ["electrical conduit", "metal electrical pipe"],
    "electrical panel": ["electrical panel", "electrical cabinet"],
    "electrical junction box": ["electrical junction box"],
    "survey tripod": ["survey tripod"],
    "total station": ["total station surveying instrument"],
    "survey prism": ["survey prism reflector"],
}
# Objects routinely adjacent to survey/electrical targets. They compete in the
# same head and NMS as positive classes, but do not request finer cells.
CONTEXT_PROMPTS = ("fire extinguisher", "traffic cone", "traffic delineator post", "warning sign",
                   "water pipe", "valve", "fire extinguisher hose", "vehicle", "steel column",
                   "utility pole", "streetlight pole", "ground access cover", "blue pole", "metal pole",
                   "metal post", "lamp post", "manhole cover", "painted metal pole", "bolted cover")
CABLE_VOCABULARY = {"electrical cable": ["electrical cable", "wire", "electric wire"],
                    "electrical wire bundle": ["bundle of wires"]}
CABLE_CONTEXT = ("electrical conduit", "metal pipe", "fire extinguisher hose", "floor", "metal rail",
                 "electrical outlet", "electrical cabinet")


def native_xy(upright_xy, height):
    x, y = np.asarray(upright_xy).T
    return np.column_stack((y, height - 1 - x))


def segments(result, height, aliases, origin=(0, 0)):
    if result.masks is None:
        return []
    detections = []
    for cls, score, contour in zip(result.boxes.cls.tolist(), result.boxes.conf.tolist(), result.masks.xy):
        if len(contour) < 3:
            continue
        prompt = result.names[int(cls)]
        if prompt not in aliases:
            continue
        contour = native_xy(contour + origin, height).astype(np.float32)
        poly = cv2.approxPolyDP(contour, .65, True).reshape(-1, 2)
        if len(poly) < 3 or cv2.contourArea(poly) <= 0:
            continue
        detections.append({"class_name": aliases[prompt], "prompt": prompt, "confidence": round(score, 5),
                           "xyxy": [*poly.min(axis=0).tolist(), *poly.max(axis=0).tolist()],
                           "polygon": poly.round(2).tolist()})
    return detections


def native_crops(upright, span):
    def starts(length):
        last = max(0, length - span)
        return np.linspace(0, last, math.ceil(last / (.75 * span)) + 1, dtype=int)

    height, width = upright.shape[:2]
    for y in starts(height):
        for x in starts(width):
            yield upright[y:y + span, x:x + span], (int(x), int(y))


def suppress_tile_duplicates(entries):
    if not entries:
        return []
    boxes = []
    classes = []
    for entry in entries:
        x0, y0, x1, y1 = entry["xyxy"]
        boxes.append([x0, y0, x1 - x0, y1 - y0])
        classes.append(list(CABLE_VOCABULARY).index(entry["class_name"]))
    keep = cv2.dnn.NMSBoxesBatched(boxes, [e["confidence"] for e in entries], classes, 0, .45)
    return [entries[int(i)] for i in np.asarray(keep).reshape(-1)]


def detect(args):
    os.environ.setdefault("YOLO_CONFIG_DIR", str(ROOT / "build/yolo-config"))
    os.environ.setdefault("MPLCONFIGDIR", str(ROOT / "build/yolo-config"))
    from ultralytics import YOLOE, __version__
    import torch

    weights = args.weights.resolve(strict=True)
    encoder = (weights.parent / "mobileclip_blt.ts").resolve(strict=True)
    vocabulary = CABLE_VOCABULARY if args.cable_tiles else VOCABULARY
    context = CABLE_CONTEXT if args.cable_tiles else CONTEXT_PROMPTS
    aliases = {word: name for name, words in vocabulary.items() for word in words}
    model = YOLOE(weights)
    # Ultralytics 8.3 looks up its text encoder in the working directory.
    cwd = Path.cwd()
    try:
        os.chdir(encoder.parent)
        classes = [*aliases, *context]
        model.set_classes(classes, model.get_text_pe(classes))
    finally:
        os.chdir(cwd)
    camera = args.session / "camera"
    seqs = (sorted(set(args.frames)) if args.frames else
            sorted(int(p.stem) for p in camera.glob("*.jpg") if p.stem.isdecimal())[::args.stride])
    if not seqs:
        raise ValueError("No hay fotografías para procesar.")
    frames = []
    for i, seq in enumerate(seqs):
        stem = f"{seq:08}"
        meta = json.loads((camera / f"{stem}.json").read_text())
        bgr = cv2.imread(str(camera / f"{stem}.jpg"), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
        if bgr is None or (meta["height"], meta["width"]) != bgr.shape[:2]:
            raise ValueError(f"Foto e intrínsecos incompatibles en {stem}")
        height, width = bgr.shape[:2]
        upright = cv2.rotate(bgr, cv2.ROTATE_90_CLOCKWISE)
        crops = native_crops(upright, args.size) if args.cable_tiles else [(upright, (0, 0))]
        entries = []
        for crop, origin in crops:
            result = model.predict(crop, imgsz=args.size, device=args.device, conf=args.confidence,
                                   agnostic_nms=True, retina_masks=True, verbose=False)[0]
            entries.extend(segments(result, height, aliases, origin))
        if args.cable_tiles:
            entries = suppress_tile_duplicates(entries)
        frames.append({"seq": seq, "width": width, "height": height, "detections": entries})
        if (i+1) % 10 == 0:
            print(f"{i+1}/{len(seqs)} fotos", flush=True)
    report = {"session": args.session.name, "frames": frames, "model": weights.name,
              "checkpoint_sha256": hashlib.sha256(weights.read_bytes()).hexdigest(),
              "ultralytics_version": __version__, "torch_version": str(torch.__version__),
              "vocabulary": vocabulary, "context_prompts": context,
              "cable_tiles": args.cable_tiles,
              "threshold": args.confidence, "input_size": args.size,
              "coordinates": "Native camera pixels, before EXIF rotation; xyxy encloses the polygon.",
              "detector_only": True}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile("w", dir=args.output.parent, delete=False) as out:
        try:
            json.dump(report, out, separators=(",", ":"), allow_nan=False)
            out.close()
            os.link(out.name, args.output)
        finally:
            Path(out.name).unlink(missing_ok=True)
    total = sum(len(f["detections"]) for f in frames)
    print(f"{len(frames)} fotos, {total} propuestas en {args.output}", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--weights", type=Path, default=ROOT / "build/yolo-assets/yoloe-11s-seg.pt")
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--confidence", type=float, default=.20)
    parser.add_argument("--size", type=int, help="Resolución del modelo (960 general, 768 por recorte de cable).")
    parser.add_argument("--cable-tiles", action="store_true",
                        help="Analiza recortes solapados a escala nativa buscando cable y mazos visibles.")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--frames", nargs="+", type=int)
    group.add_argument("--stride", type=int, default=25)
    args = parser.parse_args()
    if args.size is None:
        args.size = 768 if args.cable_tiles else 960
    if args.stride < 1 or args.size < 32 or not 0 < args.confidence < 1:
        parser.error("Stride, resolución o confianza fuera de rango.")
    if args.output.exists():
        parser.error("El archivo de salida ya existe.")
    detect(args)
