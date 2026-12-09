"""Serve a single ATLAS photographic sector directory to local read-only clients."""
import argparse
from contextlib import contextmanager
import json
import math
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import os
from pathlib import Path
import re
import shutil
import subprocess
from threading import Lock, Thread
from uuid import uuid4
from urllib.parse import parse_qs, urlsplit


PORT = 47778
ROOT = Path(__file__).resolve().parents[2]
OUTLET_MODEL = ROOT / "output/malla-fotografica/ensayo-tomas-tableros/modelo/tomas-tableros-s.pt"
YOLO_PYTHON = ROOT / "build/yolo-venv/bin/python"
STATIC = Path(__file__).with_name("live_photo_viewer")
ASSETS = {"/": ("index.html", "text/html; charset=utf-8"),
          "/viewer.js": ("viewer.js", "text/javascript; charset=utf-8")}
SECTOR_ASSET = re.compile(r"/sector-([1-9][0-9]{0,8})/(sector\.obj|sector\.mtl|[0-9]{1,20}\.tga)")


class SectorRequest(BaseHTTPRequestHandler):
    def log_request(self, code="-", size="-"):
        # Regular polling is expected during capture.
        pass

    def reply(self, code, content_type, length, cache="no-store"):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(length))
        self.send_header("Cache-Control", cache)
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()

    def status(self):
        path = self.server.directory / "status.json"
        if self.server.directory.is_symlink() or path.is_symlink():
            raise FileNotFoundError()
        try:
            info = json.loads(path.read_bytes())
        except FileNotFoundError:
            return {"session": self.server.session, "sector": 0, "views": 0}
        return {"session": self.server.session, "sector": int(info["sector"]), "views": int(info["views"])}

    def do_HEAD(self):
        self.do_GET()

    def json_reply(self, status, document):
        data = json.dumps(document, separators=(",", ":"), allow_nan=False).encode()
        self.reply(status, "application/json", len(data))
        if self.command != "HEAD":
            self.wfile.write(data)

    def do_POST(self):
        if self.path != "/rotulo" or not self.server.object_dir:
            self.send_error(404)
            return
        # Only the same-origin viewer may enqueue a measurement on the local scan.
        if (self.headers.get("Origin") != "http://" + self.headers.get("Host", "") or
                self.headers.get_content_type() != "application/json"):
            self.send_error(403)
            return
        try:
            length = int(self.headers.get("Content-Length", 0))
            if not 0 < length <= 8192:
                self.send_error(413)
                return
            body = json.loads(self.rfile.read(length))
            sector, view, polygon = body["sector"], body["view"], body["polygon"]
            if (body["session"] != self.server.session or type(sector) is not int or sector < 1
                    or not isinstance(view,str) or not re.fullmatch(r"[0-9]{1,20}",view)
                    or not isinstance(polygon,list) or not 3 <= len(polygon) <= 64):
                raise ValueError()
            state = self.object_status()
            if state["state"] != "ready":
                self.send_error(503)
                return
            record = self.server.object_dir / "observaciones" / f"{sector}-{view}-rgb.json"
            frame = json.loads(record.read_text())
            for x,y in polygon:
                if (type(x) not in (int,float) or type(y) not in (int,float)
                        or not math.isfinite(x+y) or not (0 <= x < frame["width"] and 0 <= y < frame["height"])):
                    raise ValueError()
            area2 = sum(a[0]*b[1]-a[1]*b[0] for a,b in zip(polygon,polygon[1:]+polygon[:1]))
            if abs(area2) < 8:
                raise ValueError()
            inbox = self.server.object_dir / "solicitudes"
            with self.server.object_lock:
                if len(list(inbox.glob("*.json"))) >= 16:
                    self.send_error(429)
                    return
                target = inbox / (uuid4().hex+".json")
                temp = target.with_suffix(".tmp")
                temp.write_text(json.dumps(dict(sector=sector,view=view,polygon=polygon)))
                temp.replace(target)
            self.json_reply(202, {"queued":True})
        except FileNotFoundError:
            self.send_error(404)
        except (ValueError,KeyError,TypeError,OverflowError):
            self.send_error(400)
        except OSError:
            self.send_error(503)

    def object_status(self):
        folder = self.server.object_dir
        status = {"session":self.server.session, "state":"disabled" if folder is None else "starting",
                  "latest":None,"tracks":[],"processed":0,"skipped":0}
        if folder and (folder/"objetos.json").is_file():
            stored = json.loads((folder/"objetos.json").read_text())
            if stored.get("session") != self.server.session:
                return dict(status,state="error",message="El directorio de objetos pertenece a otra sesión.")
            status = stored
        process = self.server.object_process
        if process is not None and process.poll() is not None and status["state"] != "error":
            status.update(state="error",message="El clasificador se detuvo. Revisa clasificacion.log.")
        return status

    def do_GET(self):
        url = urlsplit(self.path)
        try:
            cache = "no-store"
            if url.path in ASSETS:
                name, mime = ASSETS[url.path]
                path = STATIC / name
            elif url.path == "/objetos.json":
                session = parse_qs(url.query).get("s")
                if session and session != [self.server.session]:
                    raise FileNotFoundError()
                self.json_reply(200,self.object_status())
                return
            elif (url.path == "/inventario.json" or re.fullmatch(r"/objetos/obj-[0-9]{6,12}\.json",url.path)
                    or re.fullmatch(r"/superficies/mv-[0-9]{6,12}\.json",url.path)):
                if not self.server.object_dir or parse_qs(url.query).get("s") != [self.server.session]:
                    raise FileNotFoundError()
                if self.object_status().get("state") not in ("starting","ready"):
                    raise FileNotFoundError()
                path = self.server.object_dir / url.path.lstrip("/")
                mime = "application/json"
            elif url.path == "/status.json":
                status = self.status()
                if self.server.object_dir:
                    index = self.server.object_dir/"superficies.json"
                    if index.is_file():
                        surface_index = json.loads(index.read_text())
                        if surface_index["session"] == status["session"] and surface_index["surfaces"]:
                            status["surfaces"] = surface_index["surfaces"]
                            if surface_index.get("revision") == [status["sector"],status["views"]]:
                                status["segment"] = surface_index["segment"]
                self.json_reply(200,status)
                return
            else:
                match = SECTOR_ASSET.fullmatch(url.path)
                if not match or int(match[1]) > self.status()["sector"]:
                    raise FileNotFoundError()
                session = parse_qs(url.query).get("s")
                if session and session != [self.server.session]:
                    raise FileNotFoundError()
                directory = self.server.directory / ("sector-" + match[1])
                path = directory / match[2]
                if directory.is_symlink() or path.is_symlink():
                    raise FileNotFoundError()
                mime = "application/octet-stream" if path.suffix == ".tga" else "text/plain"
                if path.suffix == ".tga" and session:
                    cache = "private, max-age=86400, immutable"
            with path.open("rb") as data:
                self.reply(200, mime, os.fstat(data.fileno()).st_size, cache)
                if self.command == "GET":
                    shutil.copyfileobj(data, self.wfile, length=128*1024)
        except (BrokenPipeError, ConnectionResetError):
            return
        except FileNotFoundError:
            self.send_error(404)
        except (OSError, KeyError, ValueError):
            self.send_error(503)


def create_server(directory, session, bind, port=PORT):
    server = ThreadingHTTPServer((bind, port), SectorRequest)
    server.directory = Path(directory).resolve()
    server.session = session
    server.object_dir = None
    server.object_process = None
    server.object_lock = Lock()
    return server


@contextmanager
def object_worker(server, weights=None, output=None):
    if weights is None:
        yield
        return
    folder = output or (server.directory.parent / "objetos-en-vivo" if server.directory.name=="sectores-foto"
                        else server.directory / "objetos-en-vivo")
    folder.mkdir(parents=True,exist_ok=True)
    server.object_dir = folder
    with (folder/"clasificacion.log").open("a") as log:
        command = [str(YOLO_PYTHON),"-m","tools.fusion.live_object_worker",str(server.directory),
                   str(folder),server.session,"--weights",str(weights.resolve())]
        server.object_process = subprocess.Popen(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
        try:
            yield
        finally:
            server.object_process.terminate()
            try:
                server.object_process.wait(timeout=6)
            except subprocess.TimeoutExpired:
                server.object_process.kill()
                server.object_process.wait()


@contextmanager
def capture_viewer(directory, session, bind, advertised, on_status, port=PORT, weights=None):
    try:
        server = create_server(directory, session, bind, port)
    except OSError as error:
        on_status({"available": False, "error": str(error)})
        yield
        return
    with server, object_worker(server,weights):
        thread = Thread(target=server.serve_forever, name="atlas-photo-http", daemon=True)
        thread.start()
        try:
            on_status({"available": True, "port": server.server_port,
                       "urls": [f"http://{host}:{server.server_port}/" for host in advertised]})
            yield
        finally:
            server.shutdown()
            thread.join()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sectors", type=Path, required=True, help="Directorio publicado con status.json y sector-N/")
    parser.add_argument("--bind", default="127.0.0.1", help="Dirección local para escuchar; usa la IP Wi-Fi para Safari")
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--clasificar-en-vivo", action="store_true")
    parser.add_argument("--modelo-tomas", type=Path, default=OUTLET_MODEL)
    parser.add_argument("--objetos-dir", type=Path, help="Directorio para observaciones del ensayo")
    args = parser.parse_args()
    folder = args.sectors.resolve(strict=True)
    if not folder.is_dir():
        parser.error("--sectors requiere un directorio")
    session = folder.parent.name if folder.name == "sectores-foto" else folder.name
    with create_server(folder, session, args.bind, args.port) as server, object_worker(
            server, args.modelo_tomas if args.clasificar_en_vivo else None, args.objetos_dir):
        print(f"Visor de sectores en http://{args.bind}:{server.server_port}/", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
