"""YOLO segmentation on time-matched, visible LiDAR samples from the capture probe."""
from collections import OrderedDict, deque
from pathlib import Path
import json
import os
import struct
import sys
import time

import cv2
import numpy as np

if __package__:
    from .semantic_capture import ASSETS, WEIGHTS, publish_status
else:
    from semantic_capture import ASSETS, WEIGHTS, publish_status

HEADER = struct.Struct("<4sQQQIII3d")
SAMPLE = np.dtype([("pixel", "<u4"), ("depth", "<f4"), ("xyz", "<f4", (3,))])
VOCABULARY = {"person": "persona", "chair": "silla", "table": "mesa", "cabinet": "armario",
              "door": "puerta", "window": "ventana", "electrical outlet": "toma eléctrica",
              "electrical panel": "tablero eléctrico", "sofa": "sofá", "shelf": "estante",
              "monitor": "monitor", "vehicle": "vehículo"}
DETAIL_LABELS = {"door", "window", "electrical outlet", "electrical panel"}
MAX_DETAIL_CELLS = 100_000


def load_guide_model(weights=WEIGHTS, vocabulary=None):
    from ultralytics import YOLOE

    model = YOLOE(str(Path(weights).resolve(strict=True)))
    vocabulary = list(VOCABULARY if vocabulary is None else vocabulary)
    # MobileCLIP is installed once even when evaluating a separate checkpoint.
    cwd = Path.cwd()
    try:
        os.chdir(ASSETS)
        model.set_classes(vocabulary, model.get_text_pe(vocabulary))
    finally:
        os.chdir(cwd)
    return model


def load_detector(weights=WEIGHTS, outlet_weights=None):
    import torch

    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    model = load_guide_model(weights)
    outlet_model = None
    if outlet_weights is not None:
        try:
            from ultralytics import YOLO
            candidate = YOLO(str(Path(outlet_weights).resolve(strict=True)), task="segment")
            if candidate.task != "segment" or "electrical outlet" not in candidate.names.values():
                raise ValueError("El modelo debe segmentar la clase electrical outlet.")
            outlet_model = candidate
        except Exception as error:
            print(f"[ATLAS YOLO] No se pudo cargar el modelo de tomas. Sigue la guía general. {error}", flush=True)

    def instances(network, upright, size):
        result = network.predict(upright, imgsz=size, conf=.4, retina_masks=True,
                                 device="cpu", max_det=30, verbose=False)[0]
        if result.masks is None:
            return []
        return [(result.names[int(cls)], float(score),
                 cv2.rotate(mask.astype(np.uint8), cv2.ROTATE_90_COUNTERCLOCKWISE))
                for cls, score, mask in zip(result.boxes.cls.tolist(), result.boxes.conf.tolist(),
                                             result.masks.data.cpu().numpy())]

    def detect(rgb):
        nonlocal outlet_model
        # The rigid rig streams native camera axes. Rotate upright for inference
        # and rotate the full-resolution instance mask back before indexing.
        upright = cv2.rotate(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), cv2.ROTATE_90_CLOCKWISE)
        detections = instances(model, upright, 640)
        if outlet_model is not None:
            # The electrical checkpoint has no person class and cannot replace the guide.
            try:
                outlets = [d for d in instances(outlet_model, upright, 960) if d[0] == "electrical outlet"]
                if outlets:
                    detections = [d for d in detections if d[0] != "electrical outlet"] + outlets
            except Exception as error:
                outlet_model = None
                print(f"[ATLAS YOLO] Falló el modelo de tomas. Sigue la guía general. {error}", flush=True)
        return detections
    return detect


def classify_points(mask, samples):
    """Erode mask boundaries and retain only supported foreground depths."""
    interior = cv2.erode(mask, np.ones((5, 5), np.uint8), borderType=cv2.BORDER_CONSTANT, borderValue=0)
    idx = np.flatnonzero(interior.ravel()[samples["pixel"]])
    depths = samples["depth"][idx]
    if len(idx) < 4:
        return idx[:0]
    # Require at least four nearby returns in the front depth layer. This avoids
    # suppressing isolated points and reduces background through gaps/occlusion.
    order = np.sort(depths)
    near = np.searchsorted(order, order + 0.25, side="right") - np.arange(len(order))
    groups = np.flatnonzero(near >= 4)
    if not len(groups):
        return idx[:0]
    start = order[groups[0]]
    return idx[(depths >= start) & (depths <= start + 0.35)]


def footprint(mask, pixels):
    """Fraction of occupied instance tiles with at least two measured returns."""
    ys, xs = np.nonzero(mask)
    if not len(xs):
        return 0.
    x, y, w, h = cv2.boundingRect(mask)
    def bins(u, v):
        return ((v-y)*5//h)*5 + (u-x)*5//w
    occupied = np.bincount(bins(xs, ys), minlength=25) >= 4
    measured = np.bincount(bins(pixels % mask.shape[1], pixels // mask.shape[1]), minlength=25) >= 2
    return float(np.count_nonzero(measured & occupied) / max(1, np.count_nonzero(occupied)))


class Coverage:
    """Track well-sampled views of a nearby instance within one SLAM segment."""
    def __init__(self):
        self.tracks = deque(maxlen=128)
        self.detail_cells = set()
        self.detail_limited = False

    def _detail(self, track, stamp, origin, confidence, points):
        """Small objects can justify finer sampling without meeting the coverage goal."""
        if (track["label"] not in DETAIL_LABELS or not .40 <= confidence <= 1
                or len(points) < 4 or self.detail_limited):
            return
        views = track.setdefault("detail_views", [])
        # Use a fixed target so jitter of the measured centroid cannot create parallax.
        delta = origin - track["center"]
        norm = np.linalg.norm(delta)
        if not np.isfinite(norm) or norm <= 0 or len(views) >= 12:
            return
        direction = delta / norm
        if any(stamp == prev or np.dot(direction, ray) >= np.cos(np.deg2rad(8))
               for prev, ray, _, _ in views):
            return
        mm = np.rint(points.astype(np.float64) * 1000)
        if not np.all(np.abs(mm) <= np.iinfo(np.int32).max):
            return
        cells = np.unique(mm.astype(np.int32) // 50, axis=0)
        # Bound memory even for large masks. The tracking deque also limits pending objects.
        if len(cells) > 1024:
            cells = cells[np.linspace(0, len(cells)-1, 1024, dtype=int)]
        views.append((stamp, direction, confidence, cells))
        if len(views) < 3 or max(v[2] for v in views) < .60:
            return
        rays = np.stack([v[1] for v in views])
        if np.min(rays @ rays.T) > np.cos(np.deg2rad(20)):
            return
        roots, votes = np.unique(np.vstack([v[3] for v in views]), axis=0, return_counts=True)
        for cell in roots[votes >= 2].tolist():
            if len(self.detail_cells) >= MAX_DETAIL_CELLS:
                self.detail_limited = True
                break
            self.detail_cells.add(tuple(cell))

    def save_detail(self, path, session_name):
        """Only sparse local cell IDs survive. Never save a mask or a camera image here."""
        data = dict(schema="atlas_yolo_detail_v1", session=session_name,
                    frame="slam_local_uncorrected", cells_50mm=sorted(self.detail_cells),
                    limited=self.detail_limited)
        tmp = path.with_suffix(".tmp")
        tmp.write_text(json.dumps(data, separators=(",", ":")) + "\n", encoding="utf-8")
        tmp.replace(path)

    def observe(self, label, segment, stamp, center, origin, fraction, count, assigned,
                *, confidence=0., detail_points=None):
        candidates = [(np.linalg.norm(tr["center"] - center), tr) for tr in self.tracks
                      if tr["label"] == label and tr["segment"] == segment and id(tr) not in assigned]
        distance, track = min(candidates, key=lambda item: item[0], default=(float("inf"), None))
        if distance > .30:
            track = dict(label=label, segment=segment, center=center, views=[], sufficient=False)
            self.tracks.append(track)
        assigned.add(id(track))
        if detail_points is not None:
            self._detail(track, stamp, origin, confidence, detail_points)
        delta = origin - center
        norm = np.linalg.norm(delta)
        if fraction >= .60 and count >= 30 and norm > 0:
            direction = delta / norm
            # Distinct angles and exposure timestamps prevent counting repeated
            # scans or consecutive frames from an immobile camera as new views.
            if (len(track["views"]) < 32 and
                    all(stamp != old and np.dot(direction, vector) < np.cos(np.deg2rad(8))
                        for old, vector in track["views"])):
                track["views"].append((stamp, direction))
        views = track["views"]
        if len(views) >= 3:
            span = min(np.dot(a, b) for _, a in views for _, b in views)
            track["sufficient"] |= span <= np.cos(np.deg2rad(20))
        return dict(object=VOCABULARY[label], visible_fraction=round(fraction, 2), views=len(views),
                    sufficient=bool(track["sufficient"]), support_points=count)


def assess(detections, image, samples, segment, stamp, origin, coverage):
    excluded = np.zeros(len(samples), np.uint8)
    reports = []
    assigned = set()
    objects = []
    for label, confidence, mask in detections:
        if mask.shape != image.shape[:2]:
            raise ValueError("La máscara no coincide con el encuadre nativo.")
        indices = classify_points(mask, samples)
        if label == "person":
            if confidence >= .60:
                excluded[indices] = 1
            continue
        if len(indices):
            objects.append((label, confidence, mask, indices))
    # Resolve all person votes first, regardless of the detector's instance order.
    for label, confidence, mask, indices in objects:
        xyz = samples["xyz"][indices]
        fraction = footprint(mask, samples["pixel"][indices].astype(int))
        detail = xyz[excluded[indices] == 0] if label in DETAIL_LABELS else None
        reports.append(coverage.observe(label, segment, stamp, np.median(xyz, axis=0), origin,
                                        fraction, len(indices), assigned, confidence=confidence,
                                        detail_points=detail))
    return excluded, reports


def unpack(data):
    magic, ticket, stamp, segment, width, height, count, *origin = HEADER.unpack_from(data)
    offset = HEADER.size + width * height * 3
    if (magic != b"ASG1" or not (0 < width <= 640 and 0 < height <= 480)
            or len(data) != offset + count * SAMPLE.itemsize):
        raise ValueError("Lote de observaciones incompatible.")
    image = np.frombuffer(data, np.uint8, count=width*height*3, offset=HEADER.size).reshape(height, width, 3)
    samples = np.frombuffer(data, SAMPLE, offset=offset)
    if np.any(samples["pixel"] >= width*height) or not np.all(np.isfinite(samples["depth"])):
        raise ValueError("Píxel o profundidad fuera del dominio.")
    return ticket, stamp, segment, np.array(origin), image, samples


def run(folder, detector=None):
    detector = detector or load_detector()
    coverage = Coverage()
    totals = dict(batches=0, votes_person=0, inspected_points=0)
    quality = "Sólo muestras visibles sincronizadas; identificación y calibración provisionales."
    waiting = "Esperando imagen y retornos sincronizados."
    print("[ATLAS YOLO] " + waiting, flush=True)
    publish_status(folder, "waiting_for_matches", waiting, **totals)
    masks = OrderedDict()
    last_message = None
    request = folder / "request.bin"
    while not (folder / "stop").exists():
        if not request.exists():
            time.sleep(.035)
            continue
        data = request.read_bytes()
        ticket, stamp, segment, origin, image, samples = unpack(data)
        key = (segment, stamp)
        if key not in masks:
            masks[key] = detector(image)
            if len(masks) > 4:
                masks.popitem(last=False)
        masks.move_to_end(key)
        excluded, reports = assess(masks[key], image, samples, segment, stamp, origin, coverage)
        totals["batches"] += 1
        totals["inspected_points"] += len(samples)
        totals["votes_person"] += int(excluded.sum())
        request.unlink()
        out = folder / "response.tmp"
        out.write_bytes(struct.pack("<Q", ticket) + excluded.tobytes())
        out.replace(folder / "response.bin")
        message = "Sin objeto con suficientes retornos en esta vista."
        if reports:
            current = max(reports, key=lambda report: (report["views"], report["support_points"]))
            state = ("cobertura visible suficiente" if current["sufficient"] else
                     f"{current['views']}/3 vistas con soporte; cambia de ángulo")
            message = f"{current['object']} · {state}."
        if message != last_message:
            print("[ATLAS YOLO] " + message, flush=True)
            last_message = message
        publish_status(folder, "active", message, **totals, last_exposure_ns=stamp, objects=reports,
                       scope=quality)
    message = quality if totals["batches"] else "Sin observaciones sincronizadas clasificadas."
    surveyed = [dict(object=VOCABULARY[t["label"]], segment=t["segment"], center_m=t["center"].tolist(),
                     views=len(t["views"]), sufficient=bool(t["sufficient"])) for t in coverage.tracks]
    coverage.save_detail(folder / "detail.json", folder.parent.name)
    publish_status(folder, "completed" if totals["batches"] else "no_matches", message, **totals,
                   observed_objects=surveyed, detail_cells=len(coverage.detail_cells),
                   detail_limited=coverage.detail_limited)
    print(f"[ATLAS YOLO] {totals['inspected_points']} muestras examinadas, "
          f"{totals['votes_person']} votos de persona. {message}", flush=True)


if __name__ == "__main__":
    directory = Path(sys.argv[1]).resolve()
    try:
        run(directory, load_detector(Path(sys.argv[2]) if len(sys.argv) > 2 else WEIGHTS,
                                     Path(sys.argv[3]) if len(sys.argv) > 3 else None))
    except Exception as error:
        (directory / "error.txt").write_text(str(error))
        print("[ATLAS YOLO] " + str(error), file=sys.stderr, flush=True)
        sys.exit(1)
