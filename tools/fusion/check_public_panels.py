"""Check transfer to held-out public panels in their published image orientation."""
import argparse
import json
import os
from pathlib import Path

import cv2
from . import compare_electrical_models as benchmark
from . import detect_survey_objects as survey


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("public", type=Path)
    p.add_argument("candidate", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--weights", type=Path, default=survey.ROOT/"build/yolo-assets/yoloe-11s-seg.pt")
    args = p.parse_args()
    os.environ.setdefault("YOLO_CONFIG_DIR", str(survey.ROOT/"build/yolo-config"))
    os.environ.setdefault("MPLCONFIGDIR", str(survey.ROOT/"build/yolo-config"))
    from ultralytics import YOLO, YOLOE

    panel = "electrical panel"
    holdout = [f for f in map(json.loads,args.public.read_text().splitlines())
               if f["split"]=="test" and panel in f["verified_classes"]
               and all(o.get("polygon") for o in f["objects"])]
    if not holdout:
        raise ValueError("No public panel contours in the test split")
    old = YOLOE(args.weights)
    aliases = {w:k for k,words in survey.VOCABULARY.items() for w in words}
    vocabulary = [*aliases,*survey.CONTEXT_PROMPTS]
    cwd = Path.cwd()
    try:
        os.chdir(args.weights.resolve().parent)
        old.set_classes(vocabulary,old.get_text_pe(vocabulary))
    finally:
        os.chdir(cwd)
    new = YOLO(args.candidate, task="segment")
    rows = {"actual":[], "ajustado":[]}
    images = []
    for i, f in enumerate(holdout):
        image = cv2.imread(f["path"],cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
        if image is None or list(image.shape[:2]) != [f["height"],f["width"]]:
            raise ValueError(f["path"])
        objects = [dict(o,object_id=f"{i}-{k}") for k,o in enumerate(f["objects"]) if o["class_name"]==panel]
        frame = dict(f,seq=i,group=f["source"],objects=objects)
        images.append(dict(index=i,path=f["path"],source=f["source_url"],ground_truth=len(objects)))
        for key,model in [("actual",old),("ajustado",new)]:
            r = model.predict(image, imgsz=benchmark.SETTINGS["size"],conf=benchmark.SETTINGS["confidence"],
                              agnostic_nms=True,retina_masks=True,device=benchmark.SETTINGS["device"],verbose=False)[0]
            preds = []
            if r.masks is not None:
                for cls, contour in zip(r.boxes.cls.tolist(),r.masks.xy):
                    name = r.names[int(cls)]
                    if aliases.get(name,name)==panel and len(contour)>=3 and cv2.contourArea(contour)>0:
                        preds.append({"class_name":panel,"polygon":contour.tolist()})
            scored,_ = benchmark.score_frame(frame,preds)
            rows[key].extend(row for row in scored if row["class_name"]==panel)
    result = {"images":images, "settings":benchmark.SETTINGS,
              "summary":{k:benchmark.summarize(v,[])["full_frame"][panel] for k,v in rows.items()}, "rows":rows}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    benchmark.save(args.output,result)
    for k,v in result["summary"].items():
        print(k, {n:v[n] for n in ("tp","fp","fn","mean_iou","mean_boundary_f1")})


if __name__ == "__main__":
    main()
