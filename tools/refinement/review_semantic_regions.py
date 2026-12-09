"""Inspect multiview candidates and optionally apply a session-specific review."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from tools.fusion.check_photo_patch_views import Cameras, project


def review_sheet(session, adaptive, candidate, out):
    camera = Cameras(session, adaptive)
    data = json.loads(candidate.read_text())
    if data["session"] != session.name:
        raise ValueError("La malla de regiones corresponde a otra sesión.")
    regions = data["regions"]
    cols = 3
    sheet = Image.new("RGB",(cols*320, max(1,len(regions))*220), "#faf9f5")
    draw = ImageDraw.Draw(sheet)
    if not regions:
        draw.text((12,12),"Sin regiones respaldadas por varias vistas.",fill="black")
    for i,row in enumerate(regions):
        keys = (np.asarray(row["cells_xyz"])+.5)*row["cells_m"]
        ids = row["observations"]
        examples = np.unique(np.rint(np.linspace(0,len(ids)-1,min(cols,len(ids)))).astype(int))
        for col, j in enumerate(examples):
            seq = ids[j]
            uv, _ = project(keys, camera.poses[seq], camera.calibration(seq)[0])
            center = np.mean(uv,axis=0)
            extent = max(80., np.ptp(uv,axis=0).max()*1.55)
            x0, y0 = np.floor(center-extent/2).astype(int)
            crop = Image.fromarray(camera.photo(seq)).crop((x0,y0,x0+int(extent),y0+int(extent)))
            overlay = ImageDraw.Draw(crop)
            for x,y in uv[::max(1,len(uv)//280)]:
                u,v=x-x0,y-y0
                overlay.point((u,v), fill="#00ffc6")
            crop = crop.transpose(Image.Transpose.ROTATE_270).resize((185,185),Image.Resampling.LANCZOS)
            origin = (col*320,i*220)
            sheet.paste(crop,(origin[0]+2,origin[1]+2))
            draw.text((origin[0]+2,origin[1]+189),f"{row['id']}   {row['class_name']}   foto {seq}",fill="#13291f")
    sheet.save(out,quality=90)


def apply_review(candidate, decisions, output):
    regions = json.loads(candidate.read_text())
    records = json.loads(decisions.read_text())
    if records["source_sha256"] != hashlib.sha256(candidate.read_bytes()).hexdigest():
        raise ValueError("Las decisiones se refieren a una extracción distinta.")
    by_id = {r["id"]:r for r in regions["regions"]}
    accepted, claimed, used = [], set(), set()
    for group in records["accepted"]:
        parts = [by_id[k] for k in group["components"]]
        ids = set(group["components"])
        if not ids or used & ids:
            raise ValueError("Identificador de región repetido o grupo vacío.")
        used.update(ids)
        # In shared cells between e.g. a wall box and its conduit, count each measurement once.
        keys = set().union(*({tuple(k) for k in p["cells_xyz"]} for p in parts)) - claimed
        if not keys:
            continue
        claimed |= keys
        coords = np.array(sorted(keys))
        cell_m = parts[0]["cells_m"]
        accepted.append(dict(id=group["id"], class_name=group["class_name"], cells_xyz=coords.tolist(),
                             cells_m=cell_m, min_m=(coords.min(0)*cell_m).tolist(),
                             max_m=((coords.max(0)+1)*cell_m).tolist(), components=group["components"],
                             observations=sorted(set().union(*(p["observations"] for p in parts)))))
    rejected = {r["id"] for r in records["rejected"]}
    if used & rejected or (used | rejected) != set(by_id):
        raise ValueError("La revisión debe explicar la decisión para cada candidato.")
    regions["regions"] = accepted
    regions["visual_review"] = dict(source_sha256=records["source_sha256"], decisions=decisions.name,
                                     automatic_candidates=len(by_id), accepted_groups=len(accepted))
    with output.open("x") as f:
        json.dump(regions, f, indent=2)
        f.write("\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    p = parser.add_subparsers(dest="action",required=True)
    sheet = p.add_parser("sheet")
    for arg in ("session","adaptive","candidates","output"):
        sheet.add_argument(arg,type=Path)
    apply = p.add_parser("apply")
    for arg in ("candidates","decisions","output"):
        apply.add_argument(arg,type=Path)
    args = parser.parse_args()
    if args.action == "sheet":
        review_sheet(args.session,args.adaptive,args.candidates,args.output)
    else:
        apply_review(args.candidates,args.decisions,args.output)
