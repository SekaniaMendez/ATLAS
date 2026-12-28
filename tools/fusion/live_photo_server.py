"""Serve a single ATLAS photographic sector directory to local read-only clients."""
import argparse
from contextlib import contextmanager
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import os
from pathlib import Path
import re
import shutil
from threading import Thread
from urllib.parse import parse_qs, urlsplit


PORT = 47778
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

    def do_GET(self):
        url = urlsplit(self.path)
        try:
            cache = "no-store"
            if url.path in ASSETS:
                name, mime = ASSETS[url.path]
                path = STATIC / name
            elif url.path == "/status.json":
                data = json.dumps(self.status(), separators=(",", ":")).encode()
                self.reply(200, "application/json", len(data))
                if self.command == "GET":
                    self.wfile.write(data)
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
    return server


@contextmanager
def capture_viewer(directory, session, bind, advertised, on_status, port=PORT):
    try:
        server = create_server(directory, session, bind, port)
    except OSError as error:
        on_status({"available": False, "error": str(error)})
        yield
        return
    with server:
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
    args = parser.parse_args()
    folder = args.sectors.resolve(strict=True)
    if not folder.is_dir():
        parser.error("--sectors requiere un directorio")
    session = folder.parent.name if folder.name == "sectores-foto" else folder.name
    with create_server(folder, session, args.bind, args.port) as server:
        print(f"Visor de sectores en http://{args.bind}:{server.server_port}/", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
