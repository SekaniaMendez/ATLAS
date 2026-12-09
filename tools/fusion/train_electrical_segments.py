"""Fine-tune the survey YOLOE-S head from public boxes and genuine instance contours."""
import argparse
from copy import deepcopy
import hashlib
import json
import os
from pathlib import Path
import random

import cv2
import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[2]
NAMES = ["electrical outlet", "electrical panel"]
os.environ.setdefault("YOLO_CONFIG_DIR", str(ROOT / "build/yolo-config"))
os.environ.setdefault("MPLCONFIGDIR", str(ROOT / "build/yolo-config"))

from ultralytics import YOLO, YOLOE, __version__
from ultralytics.cfg import get_cfg
from ultralytics.utils.loss import v8DetectionLoss, v8SegmentationLoss


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read_training(local, public):
    frames = []
    for frame in json.loads(local.read_text())["frames"]:
        if frame["split"] == "train":
            objects = [{"cls": o["class_id"], "parts": [o["polygon"]]} for o in frame["objects"]]
            frames.append({"source": "survey", "path": str(ROOT / frame["image"]), "objects": objects, "known": (0, 1),
                           "key": str(frame["seq"]), "group": frame["group"]})
    for line in public.read_text().splitlines():
        f = json.loads(line)
        if f["split"] != "train":
            continue
        objects = []
        for raw in f["objects"]:
            name = raw["class_name"]
            if name not in NAMES:
                raise ValueError(f"Unknown target {name}")
            poly = raw.get("polygon")
            parts = raw.get("polygons") or ([poly] if poly else [])
            objects.append({"cls": NAMES.index(name), "parts": parts, "box": raw["bbox_xyxy"]})
        known = tuple(sorted(NAMES.index(name) for name in f["verified_classes"]))
        frames.append({"source": f["source"], "path": f["path"], "key": Path(f["path"]).name,
                       "objects": objects, "known": known})
    return frames


def load_sample(frame, size, rng):
    image = cv2.imread(frame["path"], cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    if image is None:
        raise ValueError(f"Missing image {frame['path']}")
    h, w = image.shape[:2]
    local = frame["source"] == "survey"
    # Crop only a single annotated target with some context, alternating with full photographs.
    x0 = y0 = 0
    crop_w, crop_h = w, h
    if local and len(frame["objects"]) == 1 and rng.random() < .6:
        pts = np.asarray(frame["objects"][0]["parts"][0])
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        span = min(min(w, h), max(384, int(max(hi-lo) * rng.uniform(4, 10))))
        center = (hi+lo)*.5 + np.array([rng.uniform(-.17,.17),rng.uniform(-.17,.17)])*span
        x0, y0 = np.clip((center-span/2).astype(int), [0,0], [w-span,h-span])
        crop_w = crop_h = span
    # Use one affine map for RGB, boxes, and polygons. The published public images stay upright.
    if local:
        matrix = np.float32([[0,-1,y0+crop_h-1],[1,0,-x0]])
        cw, ch = crop_h, crop_w
    else:
        matrix = np.float32([[1,0,-x0],[0,1,-y0]])
        cw, ch = crop_w, crop_h
    scale = min(size/cw, size/ch)
    matrix *= scale
    matrix[:,2] += [(size-cw*scale)/2, (size-ch*scale)/2]
    if rng.random() < .5:
        matrix[0] *= -1
        matrix[0,2] += size-1
    view = cv2.warpAffine(image, matrix, (size,size), flags=cv2.INTER_LINEAR, borderValue=(114,114,114))
    view = cv2.convertScaleAbs(view, alpha=rng.uniform(.91,1.09), beta=rng.uniform(-5,5))
    boxes, classes, masks = [], [], []
    for obj in frame["objects"]:
        parts = [np.asarray(part, dtype=np.float32).reshape(-1,2) for part in obj["parts"]]
        if parts:
            corners = np.concatenate(parts)
        else:
            l,t,r,b = obj["box"]
            corners = np.float32([[l,t],[l,b],[r,t],[r,b]])
        pts = np.clip(corners @ matrix[:,:2].T + matrix[:,2], 0, size-1)
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        if min(hi-lo) < 1:
            continue
        boxes.append(np.concatenate(((hi+lo)*.5,hi-lo))/size)
        classes.append(obj["cls"])
        if parts:
            mask = np.zeros((size//4, size//4), np.uint8)
            for part in parts:
                contour = (part @ matrix[:,:2].T + matrix[:,2]) / 4
                cv2.fillPoly(mask,[np.rint(contour).astype(np.int32)],1)
            masks.append(mask)
    rgb = torch.from_numpy(np.ascontiguousarray(view[:,:,::-1].transpose(2,0,1)))
    return rgb, boxes, classes, masks


def batch_inputs(samples, size, device):
    imgs, boxes, classes, ids, masks = [], [], [], [], []
    for idx,(image, bbox, cls, shape) in enumerate(samples):
        imgs.append(image)
        boxes.extend(bbox)
        classes.extend(cls)
        ids.extend([idx]*len(cls))
        masks.extend(shape)
    batch = {"img":torch.stack(imgs).to(device).float()/255,
             "bboxes":torch.as_tensor(np.asarray(boxes,np.float32).reshape(-1,4),device=device),
             "cls":torch.tensor(classes,device=device,dtype=torch.float32).reshape(-1,1),
             "batch_idx":torch.tensor(ids,device=device)}
    if masks and len(masks)==len(boxes):
        batch["masks"] = torch.from_numpy(np.stack(masks)).to(device)
    return batch


def initialize(weights, device="cpu"):
    net = YOLOE(weights).model.float().eval()
    head = net.model[-1]
    cwd = Path.cwd()
    try:
        os.chdir(weights.parent)
        net.set_classes(NAMES,net.get_text_pe(NAMES))
        head.fuse(net.pe)
    finally:
        os.chdir(cwd)
    del net.pe
    if hasattr(head,"savpe"):
        del head.savpe
    net.requires_grad_(False)
    net.to(device)
    groups = []
    # Keep the feature extractor and batch norm statistics from the pretrained model.
    for branches, rate in [(head.cv3, .0015), (head.cv2, .00012), (head.cv5, .0006)]:
        params = []
        for branch in branches:
            branch[-1] = deepcopy(branch[-1]).requires_grad_(True)
            params.extend(branch[-1].parameters())
        groups.append({"params":params, "lr":rate})
    net.args = get_cfg(overrides={"task":"segment","overlap_mask":False})
    head.no = head.nc + 4 * head.reg_max
    return net, groups


def train(args):
    torch.manual_seed(args.seed)
    torch.set_num_threads(args.threads)
    cv2.setNumThreads(1)
    rng = random.Random(args.seed)
    frames = read_training(args.local,args.public)
    pools = {}
    for f in frames:
        labels = tuple(sorted({o["cls"] for o in f["objects"]}))
        segmented = bool(labels) and all(o["parts"] for o in f["objects"])
        pools.setdefault((f["source"],labels,segmented,f["known"]),[]).append(f)
    public = [key for key in pools if key[0]!="survey" and key[1]]
    survey = [key for key in pools if key[0]=="survey" and key[1]]
    negatives = [key for key in pools if not key[1]]
    if not survey or not public:
        raise ValueError("Need genuine public and survey train positives")
    for pool in pools.values():
        rng.shuffle(pool)
    cursors = dict.fromkeys(pools,0)
    def draw(key):
        pool = pools[key]
        index = cursors[key]
        if index and index % len(pool)==0:
            rng.shuffle(pool)
        cursors[key] += 1
        return pool[index % len(pool)]
    net, groups = initialize(args.weights.resolve(),args.device)
    starting = [[p.detach().clone() for p in g["params"]] for g in groups]
    net.model[-1].training = True
    optimizer = torch.optim.AdamW(groups,weight_decay=.001)
    detection, segmentation = v8DetectionLoss(net), v8SegmentationLoss(net)
    args.out.mkdir(parents=True,exist_ok=True)
    trace, used = [], set()
    n_public = 0
    # Fixed schedule declared before evaluating either checkpoint on the holdout.
    # Each batch has the same annotation coverage, so boxes never become training masks.
    for step in range(args.steps):
        if negatives and step%12==11:
            key = negatives[(step//12)%len(negatives)]
        elif step%3==1:
            key = survey[(step//3)%len(survey)]
        else:
            key = public[n_public%len(public)]
            n_public += 1
        selected = [draw(key) for _ in range(args.batch)]
        used.update((f["source"], f["path"]) for f in selected)
        batch = batch_inputs([load_sample(f,args.size,rng) for f in selected],args.size,args.device)
        prediction = net(batch["img"])
        # Public single-class sources may leave objects of the other class unlabeled.
        # Block their classification gradient for that source.
        if len(key[3])==1:
            reg = net.model[-1].reg_max*4
            idx = 1-key[3][0]+reg
            for i,feat in enumerate(prediction[0]):
                prediction[0][i] = torch.cat([feat[:,:idx],feat[:,idx:idx+1].detach(),feat[:,idx+1:]],1)
        has_masks = "masks" in batch
        loss, _ = segmentation(prediction,batch) if has_masks else detection(prediction[0],batch)
        objective = loss.sum()/args.batch
        if not torch.isfinite(objective):
            raise FloatingPointError(f"Nonfinite loss at step {step}")
        optimizer.zero_grad(set_to_none=True)
        objective.backward()
        torch.nn.utils.clip_grad_norm_([p for group in groups for p in group["params"]],10)
        optimizer.step()
        bucket = "negative" if not key[1] else "survey" if key[0]=="survey" else "public"
        trace.append(dict(step=step+1,pool=bucket,source=key[0],classes=key[1],masks=has_masks,
                          loss=round(objective.item(),5),images=[f["key"] for f in selected]))
        if step%20==0 or step+1==args.steps:
            print(f"{step+1}/{args.steps} {key[0]} loss={objective.item():.3f}",flush=True)
    checkpoint = args.out/"tomas-tableros-s.pt"
    deltas = [sum((p.detach()-initial).square().sum().item() for p,initial in zip(g["params"],old))**.5
              for g,old in zip(groups,starting)]
    if any(not np.isfinite(v) or v <= 0 for v in deltas):
        raise RuntimeError(f"Head failed to update: {deltas}")
    net.cpu().eval()
    net.args = vars(net.args)
    torch.save({"model":net.half(),"version":__version__,"train_args":{"task":"segment","imgsz":args.size}},checkpoint)
    loaded = YOLO(checkpoint,task="segment")
    if list(loaded.names.values()) != NAMES:
        raise RuntimeError("Checkpoint label mismatch")
    loaded.predict(np.zeros((192,256,3),np.uint8),imgsz=256,verbose=False,device="cpu")
    log = {"seed":args.seed,"steps":args.steps,"batch":args.batch,"imgsz":args.size,"device":args.device,
           "ultralytics":__version__,"torch":str(torch.__version__),"base_sha256":digest(args.weights),
           "model_sha256":digest(checkpoint),"manifest_sha256":[digest(args.local),digest(args.public)],
           "weight_delta_l2":dict(zip(["classification","box","mask"],deltas)),
           "used_images":[list(item) for item in sorted(used)],"trace":trace}
    (args.out/"training.json").write_text(json.dumps(log,indent=2))
    print(f"Verified {checkpoint}",flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("local","public","out"):
        p.add_argument(name,type=Path)
    p.add_argument("--weights",type=Path,default=ROOT/"build/yolo-assets/yoloe-11s-seg.pt")
    p.add_argument("--device",default="cpu",choices=["cpu","mps"])
    p.add_argument("--seed",type=int,default=20261203)
    p.add_argument("--steps",type=int,default=240)
    p.add_argument("--size",type=int,default=640)
    p.add_argument("--batch",type=int,default=4)
    p.add_argument("--threads",type=int,default=4)
    train(p.parse_args())
