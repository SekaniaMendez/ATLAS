"""Classify published ATLAS keyframes off the capture thread and retain the evidence."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import time

import cv2
import numpy as np
from PIL import Image

from tools.fusion import detect_survey_objects as survey
from tools.fusion.live_object_geometry import ObjectTracker, load_sector, measure_polygon
from tools.fusion.live_multiview_surface import LiveSurfaceAccumulator

ROOT = survey.ROOT
DEFAULT_OUTLET = ROOT / "output/malla-fotografica/ensayo-tomas-tableros/modelo/tomas-tableros-s.pt"
BASE = ROOT / "build/yolo-assets/yoloe-11s-seg.pt"
MATERIAL = re.compile(r"^usemtl foto([0-9]{1,20})$", re.MULTILINE)


def publish(path, document):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(document, ensure_ascii=False, separators=(",", ":"), allow_nan=False))
    temp.replace(path)


def combine_outlines(outlets, reference, shape):
    """Keep the candidate's outlet detections; reuse a matching reference contour once."""
    old_outlets = [r for r in reference if r["class_name"] == "electrical outlet"]
    def raster(poly):
        mask = np.zeros(shape, np.uint8)
        cv2.fillPoly(mask, [np.rint(poly).astype(np.int32)], 1)
        return mask
    old_masks = [raster(r["polygon"]) for r in old_outlets]
    available = set(range(len(old_outlets)))
    result = []
    for original in sorted(outlets, key=lambda o:-o["confidence"]):
        chosen = dict(original, outline_source="ajustado")
        new_mask = raster(original["polygon"])
        matches = []
        for i in available:
            intersection = cv2.countNonZero(cv2.bitwise_and(new_mask,old_masks[i]))
            union = cv2.countNonZero(new_mask) + cv2.countNonZero(old_masks[i]) - intersection
            if union and intersection/union >= .5:
                matches.append(i)
        if len(matches) == 1:
            i = matches[0]
            available.remove(i)
            chosen.update(polygon=old_outlets[i]["polygon"], xyxy=old_outlets[i]["xyxy"],
                          outline_source="actual", outline_confidence=old_outlets[i]["confidence"])
        result.append(chosen)
    return result + [dict(r,outline_source="actual") for r in reference if r["class_name"]=="electrical panel"]


def inference(outlet_weights):
    os.environ.setdefault("YOLO_CONFIG_DIR", str(ROOT / "build/yolo-config"))
    os.environ.setdefault("MPLCONFIGDIR", str(ROOT / "build/yolo-config"))
    import torch
    from ultralytics import YOLO, YOLOE

    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    outlet = YOLO(outlet_weights, task="segment")
    if "electrical outlet" not in outlet.names.values():
        raise ValueError("El modelo de tomas carece de la clase electrical outlet")
    panel = YOLOE(BASE)
    names = {word: cls for cls, words in survey.VOCABULARY.items() for word in words}
    vocabulary = [*names, *survey.CONTEXT_PROMPTS]
    cwd = Path.cwd()
    try:
        os.chdir(BASE.parent)
        panel.set_classes(vocabulary, panel.get_text_pe(vocabulary))
    finally:
        os.chdir(cwd)
    def detect(native):
        upright = cv2.rotate(native, cv2.ROTATE_90_CLOCKWISE)
        sources = []
        for model, aliases in [(outlet, {"electrical outlet":"electrical outlet"}),
                               (panel, {k:v for k,v in names.items() if v in ("electrical panel","electrical outlet")})]:
            result = model.predict(upright, imgsz=960, conf=.20, device="cpu",
                                   agnostic_nms=True, retina_masks=True, verbose=False)[0]
            sources.append(survey.segments(result, native.shape[0], aliases))
        return combine_outlines(*sources, native.shape[:2])
    return detect


class Worker:
    def __init__(self, sectors, output, session):
        self.sectors, self.out, self.session = sectors, output, session
        self.records = output / "observaciones"
        self.inbox = output / "solicitudes"
        for p in (self.records, self.inbox):
            p.mkdir(parents=True, exist_ok=True)
        self.tracker = ObjectTracker()
        self.accumulator = LiveSurfaceAccumulator()
        self.surfaces = {}
        self.surface_tracks = {}
        self.tracks = {}
        self.processed = set()
        self.skipped = 0
        self.skipped_sectors = 0
        self.last_sector = 0
        self.latest = None
        self.mesh_key = None
        self.last_publication = None
        self.mesh = None
        self.model_hash = None

    def restore(self):
        old = self.out / "objetos.json"
        if old.exists():
            last = json.loads(old.read_text())
            if last.get("session") != self.session:
                raise ValueError("El directorio de objetos pertenece a otra sesión")
            if last.get("model_sha256") not in (None,self.model_hash):
                raise ValueError("Los pesos cambiaron. Selecciona otro directorio para el ensayo.")
            self.skipped = last.get("skipped",0)
            self.skipped_sectors = last.get("skipped_sectors",0)
        paths = sorted(self.records.glob("*.json"), key=lambda p:(p.stat().st_mtime_ns,p.name))
        for path in paths:
            record = json.loads(path.read_text())
            legacy = "surface_inputs" not in record
            if legacy and record["key"] == "rgb" and isinstance(record["segment"],int) and any(
                    obj["class_name"] == "electrical outlet" for obj in record["observations"]):
                # Old recordings already contain exact masks. Use their original co-registered
                # samples when available, while preserving the archived RGB track identifiers.
                folder = self.sectors / f"sector-{record['sector']}"
                if (folder/(record["view"]+".pts")).is_file() and (folder/"sector.obj").is_file():
                    _, meta, points = self.view_support(record["sector"],record["view"])
                    camera = meta.get("camera_position_m")
                    if camera is not None and meta.get("segment_id") == record["segment"]:
                        record["camera_position_m"] = camera
                        record["surface_inputs"] = self.accumulator.prepare(record["observations"],points,camera)
            self.apply(record, preserve_track_ids=legacy)

    def status(self, state, message=None):
        inventory = [{"id":k,"class_name":t["class_name"]} for k,t in self.tracks.items()]
        publish(self.out/"inventario.json",dict(session=self.session,tracks=inventory))
        recent_surfaces = list(self.surfaces.values())[-100:]
        latest = self.latest or {}
        index_fields = ("id","status","sector","last_sector","view","segment","track_id","version","triangle_count")
        index = dict(session=self.session, sector=latest.get("sector"), view=latest.get("view"),
                     revision=self.last_publication, segment=latest.get("segment"),
                     surfaces=[{k:s[k] for k in index_fields} for s in recent_surfaces])
        publish(self.out/"superficies.json",index)
        publish(self.out / "objetos.json", dict(session=self.session, state=state, message=message,
                latest=self.latest, tracks=list(self.tracks.values())[-100:], total_tracks=len(self.tracks),
                processed=len(self.processed), skipped=self.skipped, skipped_sectors=self.skipped_sectors,
                surfaces=recent_surfaces, model_sha256=self.model_hash, updated_at=time.time()))

    def publish_surface(self, surface, track_id, record):
        sid = surface["id"]
        sector = surface.get("last_sector",record["sector"])
        view = surface.get("last_view",record["view"])
        comparison = surface.get("single_view_mesh",{})
        version = f"{sector}-{view}-{comparison.get('sector',sector)}-{comparison.get('view',view)}"
        previous = self.surfaces.get(sid)
        if previous and previous["version"] == version and previous["track_id"] == track_id:
            return previous
        camera = surface.get("last_camera_position_m")
        if camera is None and view == record["view"] and sector == record["sector"]:
            camera = record["camera_position_m"]
        surface = dict(surface, sector=sector, view=view, last_sector=sector, last_view=view,
                       last_camera_position_m=camera, segment=record["segment"],
                       track_id=track_id, version=version)
        folder = self.out/"superficies"
        folder.mkdir(exist_ok=True)
        publish(folder/(sid+".json"),surface)
        keys = ("id","status","views","observations","raw_returns","unique_points","foreground_points",
                "supported_views","mesh_area_m2","view_span_deg","pending_back","sector","view",
                "last_sector","last_view","segment","track_id","version","center_m")
        summary = {k:surface[k] for k in keys if k in surface}
        summary["triangle_count"] = len(surface["triangles"])
        summary["guidance"] = surface["guidance"]
        self.surface_tracks[sid] = track_id
        self.surfaces.pop(sid,None)
        self.surfaces[sid] = summary
        return summary

    def apply(self, record, preserve_track_ids=False):
        observed = []
        prepared = record.get("surface_inputs")
        combined = [None]*len(record["observations"])
        if prepared is not None:
            combined = self.accumulator.observe_prepared(record["segment"], record["view"], record["sector"],
                                                          prepared, record["camera_position_m"])
        if len(combined) != len(record["observations"]):
            raise ValueError("Entradas multivista incompatibles con las observaciones")
        for index, raw in enumerate(record["observations"]):
            obj = dict(raw)
            oid = f"{record['sector']}/{record['view']}/{record['key']}/{index}"
            surface = combined[index]
            prior = self.surface_tracks.get(surface["id"]) if surface and not preserve_track_ids else None
            track = self.tracker.observe(obj["class_name"], record["segment"], oid,
                                         obj["geometry"], view_id=record["view"],spatial_track_id=prior)
            obj["track_id"] = track["id"]
            previous = self.tracks.pop(track["id"], None)
            if surface is not None:
                track["multiview"] = obj["multiview"] = self.publish_surface(surface,track["id"],record)
            elif previous and "multiview" in previous:
                track["multiview"] = previous["multiview"]
            if (previous is None or track["geometry"] is obj["geometry"]
                    or track["geometry"]["status"] != "lidar_supported"):
                track["evidence"] = {k:record[k] for k in ("sector","view","width","height")}
                track["evidence"].update(polygon=obj["polygon"],confidence=obj.get("confidence"),geometry=obj["geometry"])
            else:
                track["evidence"] = previous["evidence"]
            self.tracks[track["id"]] = track
            folder = self.out / "objetos"
            folder.mkdir(exist_ok=True)
            publish(folder / (track["id"]+".json"),track)
            observed.append(obj)
        key = (record["sector"],record["view"])
        if record["key"] == "rgb":
            self.processed.add(key)
            self.last_sector = record["sector"]
            self.latest = {k:record[k] for k in ("sector","view","width","height","inference_ms","segment")}
            self.latest["observations"] = observed
        elif self.latest and key == (self.latest["sector"],self.latest["view"]):
            self.latest["observations"].extend(observed)

    def view_support(self, sector, view):
        folder = self.sectors / f"sector-{sector}"
        obj_file = folder / "sector.obj"
        key = (sector, obj_file.stat().st_mtime_ns)
        if self.mesh_key != key:
            self.mesh = load_sector(obj_file)
            self.mesh_key = key
        material = "foto"+view
        meta = self.mesh.views.get(material,{})
        raw = folder / (view+".pts")
        points = np.fromfile(raw, dtype="<f4").reshape(-1,5) if raw.is_file() else None
        return material, meta, points

    def geometry_for(self, sector, view, width, height, objects):
        material, meta, points = self.view_support(sector,view)
        for o in objects:
            o["geometry"] = measure_polygon(self.mesh,material,o["polygon"],width,height,
                    camera_position_m=meta.get("camera_position_m"),points=points)
        camera = meta.get("camera_position_m")
        segment = meta.get("segment_id")
        prepared = None
        if segment is not None and camera is not None and points is not None and any(
                o["class_name"] == "electrical outlet" for o in objects):
            prepared = self.accumulator.prepare(objects,points,camera)
        segment_key = segment if segment is not None else f"sector:{sector}"
        return segment_key, camera, prepared

    def add(self, sector, view, detect, polygon=None):
        source = self.sectors / f"sector-{sector}" / (view+".tga")
        with Image.open(source) as im:
            w,h = im.size
            if polygon:
                if any(not(0 <= x < w and 0 <= y < h) for x,y in polygon):
                    raise ValueError("El rótulo cae fuera de la fotografía")
                objects = [{"class_name":"logo","source":"manual","confidence":None,"polygon":polygon}]
                key = "logo-"+hashlib.sha256(json.dumps(polygon).encode()).hexdigest()[:20]
                ms = None
            else:
                image = cv2.cvtColor(np.asarray(im.convert("RGB")),cv2.COLOR_RGB2BGR)
                start = time.monotonic()
                objects = detect(image)
                ms = round(1000*(time.monotonic()-start),1)
                key = "rgb"
        p = self.records / f"{sector}-{view}-{key}.json"
        if p.exists():
            if key == "rgb" and (sector,view) not in self.processed:
                self.apply(json.loads(p.read_text()))
            return
        geometry_start = time.monotonic()
        segment, camera, prepared = self.geometry_for(sector,view,w,h,objects)
        record = dict(key=key,sector=sector,view=view,width=w,height=h,segment=segment,
                      observations=objects,inference_ms=ms,model_sha256=self.model_hash)
        if prepared is not None:
            record.update(surface_inputs=prepared, camera_position_m=camera)
        publish(p,record)
        self.apply(record)
        if key == "rgb":
            self.latest["geometry_and_publication_ms"] = round(1000*(time.monotonic()-geometry_start),1)

    def tick(self, detect):
        for p in sorted(self.inbox.glob("*.json"))[:4]:
            req = json.loads(p.read_text())
            self.add(req["sector"],req["view"],detect,req["polygon"])
            p.unlink()
            self.status("ready")
        path = self.sectors/"status.json"
        if not path.exists():
            return
        status = json.loads(path.read_text())
        sector = int(status["sector"])
        publication = (sector,int(status["views"]))
        if sector < 1 or publication == self.last_publication:
            return
        obj = self.sectors / f"sector-{sector}" / "sector.obj"
        ids = MATERIAL.findall(obj.read_text())[:int(status["views"])]
        if not ids:
            return
        if (sector,ids[-1]) in self.processed:
            self.last_publication = publication
            if self.latest and (sector,ids[-1]) == (self.latest["sector"],self.latest["view"]):
                self.status("ready")
            return
        # Prefer fresh views if inference fell behind; record uninspected views explicitly.
        start = max((i+1 for i,v in enumerate(ids) if (sector,v) in self.processed),default=0)
        previous = self.last_sector
        self.add(sector,ids[-1],detect)
        self.last_publication = publication
        self.skipped += max(0,len(ids)-start-1)
        if previous and sector > previous:
            past = self.sectors / f"sector-{previous}" / "sector.obj"
            if past.is_file():
                tail = MATERIAL.findall(past.read_text())
                inspected = max((i+1 for i,v in enumerate(tail) if (previous,v) in self.processed),default=0)
                self.skipped += len(tail)-inspected
        if sector > previous+1:
            self.skipped_sectors += sector-previous-1
        self.status("ready")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("sectors",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("session")
    p.add_argument("--weights",type=Path,default=DEFAULT_OUTLET)
    args = p.parse_args()
    worker = Worker(args.sectors,args.output,args.session)
    stopping = False
    def stop(*_):
        nonlocal stopping
        stopping = True
    signal.signal(signal.SIGTERM,stop)
    worker.model_hash = {"tomas":hashlib.sha256(args.weights.read_bytes()).hexdigest(),
                         "tableros":hashlib.sha256(BASE.read_bytes()).hexdigest()}
    worker.restore()
    worker.status("starting")
    try:
        detect = inference(args.weights)
        worker.status("ready")
        while not stopping:
            try:
                worker.tick(detect)
            except (OSError,ValueError,KeyError) as error:
                worker.status("error",str(error))
                time.sleep(.7)
            time.sleep(.15)
    except Exception as error:
        worker.status("error",str(error))
        raise


if __name__=="__main__":
    main()
