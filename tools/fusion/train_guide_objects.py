"""Fine-tune ATLAS's promptable segmentation head on verified LVIS masks."""
import argparse
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import random
import shutil
import time

import cv2
import numpy as np
import torch
from torch.nn import functional as F
from ultralytics import __version__ as ultralytics_version
from ultralytics.cfg import get_cfg
from ultralytics.utils.loss import v8SegmentationLoss

if __package__:
    from .semantic_worker import VOCABULARY, WEIGHTS, load_guide_model
else:
    from semantic_worker import VOCABULARY, WEIGHTS, load_guide_model

# LVIS annotates cars. A verified absence of cars says nothing about trucks.
PROMPTS = ["car" if name == "vehicle" else name for name in VOCABULARY]


def read_frames(manifest):
    splits = {name: [] for name in ("train", "val", "test")}
    seen = set()
    for line in manifest.read_text().splitlines():
        row = json.loads(line)
        if row["id"] in seen:
            raise ValueError(f"Repeated LVIS image {row['id']}")
        seen.add(row["id"])
        if not set(row["known"]) <= set(PROMPTS) or not row["known"]:
            raise ValueError(f"Invalid verified categories for {row['id']}")
        if any(obj["name"] not in row["known"] for obj in row["objects"]):
            raise ValueError(f"Unverified training target on {row['id']}")
        splits[row["split"]].append(row)
    if not all(splits.values()):
        raise ValueError("Need distinct train, validation and test images")
    return splits


def read_image(frame):
    image = cv2.imread(frame["path"], cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    if image is None or image.shape[:2] != (frame["height"], frame["width"]):
        raise ValueError(f"Image dimensions disagree with its annotation: {frame['path']}")
    return image


def polygon_mask(polygons, height, width):
    mask = np.zeros((height, width), dtype=np.uint8)
    for poly in polygons:
        cv2.fillPoly(mask, [np.rint(poly).astype(np.int32)], 1)
    return mask


def training_batch(frames, size, rng, device):
    images, classes, boxes, indices, masks, verified = [], [], [], [], [], []
    for index, frame in enumerate(frames):
        image = read_image(frame)
        h, w = image.shape[:2]
        scale = min(size / h, size / w)
        transform = np.float32([[scale, 0, (size - w * scale) / 2],
                                [0, scale, (size - h * scale) / 2]])
        if rng.random() < .5:
            transform[0] *= -1
            transform[0, 2] += size - 1
        view = cv2.warpAffine(image, transform, (size, size), borderValue=(114, 114, 114))
        view = cv2.convertScaleAbs(view, alpha=rng.uniform(.93, 1.07), beta=rng.uniform(-4, 4))
        images.append(np.ascontiguousarray(view[:, :, ::-1].transpose(2, 0, 1)))
        verified.append([name in frame["known"] for name in PROMPTS])
        for obj in frame["objects"]:
            parts = [np.asarray(p, dtype=np.float32) @ transform[:, :2].T + transform[:, 2]
                     for p in obj["polygons"]]
            points = np.clip(np.concatenate(parts), 0, size - 1)
            lo, hi = points.min(axis=0), points.max(axis=0)
            if min(hi - lo) < 1:
                continue
            boxes.append(np.concatenate(((hi + lo) / 2, hi - lo)) / size)
            classes.append(PROMPTS.index(obj["name"]))
            indices.append(index)
            masks.append(polygon_mask([p / 4 for p in parts], size // 4, size // 4))
    def tensor(values, shape, dtype):
        return torch.from_numpy(np.asarray(values, dtype=dtype).reshape(shape)).to(device)
    return {"img": torch.from_numpy(np.stack(images)).to(device).float() / 255,
            "cls": tensor(classes, (-1, 1), np.float32), "bboxes": tensor(boxes, (-1, 4), np.float32),
            "batch_idx": tensor(indices, (-1,), np.int64),
            "masks": tensor(masks, (-1, size // 4, size // 4), np.uint8),
            "verified": tensor(verified, (-1, 1, len(PROMPTS)), bool)}


def evaluate(weights, frames, device, prompts=PROMPTS):
    """One-to-one instance matching at native-pixel mask IoU >= .50."""
    model = load_guide_model(weights, prompts)
    counts = {name: dict(tp=0, fp=0, fn=0, verified_images=0) for name in prompts}
    eligible = 0
    for frame in frames:
        truth = {name: [] for name in frame["known"] if name in counts}
        if not truth:
            continue
        eligible += 1
        image = read_image(frame)
        for obj in frame["objects"]:
            if obj["name"] in truth:
                truth[obj["name"]].append(polygon_mask(obj["polygons"], *image.shape[:2]))
        result = model.predict(image, imgsz=640, conf=.4, max_det=30, retina_masks=True,
                               device=device, verbose=False)[0]
        for name in truth:
            counts[name]["verified_images"] += 1
        if result.masks is not None:
            classes = result.boxes.cls.int().cpu().tolist()
            scores = result.boxes.conf.cpu().tolist()
            masks = result.masks.data.byte().cpu().numpy()
            for i in sorted(range(len(scores)), key=scores.__getitem__, reverse=True):
                name = result.names[classes[i]]
                if name not in truth or (name == "person" and scores[i] < .60):
                    continue
                proposals = truth[name]
                pred = masks[i]
                area = cv2.countNonZero(pred)
                overlaps = []
                for gt in proposals:
                    intersect = cv2.countNonZero(cv2.bitwise_and(pred, gt))
                    overlaps.append(intersect / max(1, area + cv2.countNonZero(gt) - intersect))
                if overlaps and max(overlaps) >= .50:
                    proposals.pop(int(np.argmax(overlaps)))
                    counts[name]["tp"] += 1
                else:
                    counts[name]["fp"] += 1
        for name, remaining in truth.items():
            counts[name]["fn"] += len(remaining)
    covered = {k: v for k, v in counts.items() if v["verified_images"]}
    for count in covered.values():
        tp, fp, fn = (count[k] for k in ("tp", "fp", "fn"))
        count.update(precision=tp / max(1, tp + fp), recall=tp / max(1, tp + fn),
                     f1=2 * tp / max(1, 2 * tp + fp + fn))
    return {"images": eligible, "classes": covered,
            "macro_f1": float(np.mean([c["f1"] for c in covered.values() if c["tp"] + c["fn"]]))}


def save_weights(network, base_args, path, size):
    model = deepcopy(network).cpu().half().eval()
    model.pe = model.pe.cpu().half()
    model.args = dict(base_args, task="segment", imgsz=size)
    temp = path.with_suffix(".tmp")
    torch.save({"model": model, "version": ultralytics_version, "train_args": model.args}, temp)
    temp.replace(path)


def save_report(path, report):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n")
    temp.replace(path)


def train(args):
    frames = read_frames(args.manifest)
    args.out.mkdir(parents=True, exist_ok=False)
    rng = random.Random(args.seed)
    torch.manual_seed(args.seed)
    torch.set_num_threads(args.threads)
    cv2.setNumThreads(1)
    report = {"seed": args.seed, "device": args.device, "torch": str(torch.__version__),
              "ultralytics": ultralytics_version, "prompts": PROMPTS, "train_size": args.size,
              "batch": args.batch, "planned_epochs": args.epochs,
              "weights_sha256": hashlib.sha256(args.weights.read_bytes()).hexdigest(),
              "manifest_sha256": hashlib.sha256(args.manifest.read_bytes()).hexdigest(),
              "split_sizes": {k: len(v) for k, v in frames.items()}, "epochs": []}
    report_path = args.out / "metricas.json"
    print("Evaluating original weights on validation images", flush=True)
    report["baseline_val"] = evaluate(args.weights, frames["val"], args.device)
    save_report(report_path, report)
    network = load_guide_model(args.weights, PROMPTS).model.float().eval().requires_grad_(False)
    network.pe = network.pe.detach().clone().to(args.device)
    network.to(args.device)
    head = network.model[-1]
    head.no = head.nc + 4 * head.reg_max
    groups = []
    for branches, rate in ((head.cv3, .0001), (head.cv2, .00003), (head.cv5, .0001)):
        params = []
        for branch in branches:
            params.extend(branch[-1].requires_grad_(True).parameters())
        groups.append({"params": params, "lr": rate})
    optimizer = torch.optim.AdamW(groups, weight_decay=.001)
    base_args = dict(network.args)
    network.args = get_cfg(overrides={"task": "segment", "overlap_mask": False})
    criterion = v8SegmentationLoss(network)
    head.training = True  # Raw feature maps; keep pretrained batch-norm statistics frozen.
    best_score = -1
    best_path = args.out / "guia-objetos.pt"
    last_path = args.out / "ultima-epoca.pt"
    for epoch in range(1, args.epochs + 1):
        started = time.monotonic()
        rng.shuffle(frames["train"])
        losses = []
        for offset in range(0, len(frames["train"]), args.batch):
            rows = frames["train"][offset:offset + args.batch]
            batch = training_batch(rows, args.size, rng, args.device)
            # LVIS verifies a different subset in each image. Unreviewed classes
            # must have zero classification gradient, including on background anchors.
            def verified_bce(logits, targets):
                terms = F.binary_cross_entropy_with_logits(logits, targets, reduction="none")
                return terms * batch["verified"]
            criterion.bce = verified_bce
            loss, _ = criterion(network(batch["img"]), batch)
            objective = loss.sum() / len(rows)
            if not torch.isfinite(objective):
                raise FloatingPointError(f"Nonfinite loss at epoch {epoch}, offset {offset}")
            optimizer.zero_grad(set_to_none=True)
            objective.backward()
            torch.nn.utils.clip_grad_norm_(network.parameters(), 10)
            optimizer.step()
            losses.append(objective.item())
            if offset % (args.batch * 25) == 0:
                print(f"Epoch {epoch}, {offset + len(rows)}/{len(frames['train'])}, loss {losses[-1]:.3f}", flush=True)
        save_weights(network, base_args, last_path, args.size)
        val = evaluate(last_path, frames["val"], args.device)
        report["epochs"].append({"epoch": epoch, "loss": float(np.mean(losses)), "val": val,
                                 "seconds": round(time.monotonic() - started, 1)})
        if val["macro_f1"] > best_score:
            best_score = val["macro_f1"]
            report["best_epoch"] = epoch
            shutil.copy2(last_path, best_path)
        save_report(report_path, report)
        print(f"Epoch {epoch}: validation macro F1 {val['macro_f1']:.3f}", flush=True)
        if epoch - report["best_epoch"] >= 2:
            break
    # Test photographs are scored only after selecting the checkpoint on validation.
    report["baseline_test"] = evaluate(args.weights, frames["test"], args.device)
    report["candidate_test"] = evaluate(best_path, frames["test"], args.device)
    report["candidate_sha256"] = hashlib.sha256(best_path.read_bytes()).hexdigest()
    save_report(report_path, report)
    print(f"Finished: {best_path}", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--weights", type=Path, default=WEIGHTS)
    parser.add_argument("--device", choices=["cpu", "mps"], default="cpu")
    parser.add_argument("--epochs", type=int, default=4)
    parser.add_argument("--size", type=int, default=512)
    parser.add_argument("--batch", type=int, default=4)
    parser.add_argument("--threads", type=int, default=2)
    parser.add_argument("--seed", type=int, default=20261210)
    options = parser.parse_args()
    if min(options.epochs, options.batch, options.threads) < 1 or options.size < 32 or options.size % 32:
        parser.error("Require positive epochs, batch and threads, and a size divisible by 32.")
    train(options)
