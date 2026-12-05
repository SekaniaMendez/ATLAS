"""Display the latest photographic sectors in a separate Blender scene during capture."""
import argparse
import json
from pathlib import Path
import sys

import bpy
from mathutils import Vector


class SectorViewer:
    def __init__(self, directory=None, latest=None, limit=4):
        self.directory = directory
        self.latest = latest
        self.limit = limit
        self.scene = bpy.data.scenes.new("ATLAS · Recorrido en vivo")
        bpy.context.window.scene = self.scene
        self.session = None
        self.patches = {}
        self.last_framed = 0
        self.status = ""
        for area in bpy.context.screen.areas:
            if area.type == "VIEW_3D":
                space = area.spaces.active
                space.shading.type = "SOLID"
                space.shading.light = "FLAT"
                space.shading.color_type = "TEXTURE"
                space.overlay.show_overlays = False
                space.clip_start = .02

    def source(self):
        if self.directory:
            return self.directory
        sources = self.latest.glob("*/sectores-foto/status.json")
        newest = max(sources, key=lambda path: path.stat().st_mtime_ns, default=None)
        return newest.parent if newest else None

    @staticmethod
    def release(objects):
        meshes = {obj.data for obj in objects if obj.type == "MESH"}
        materials = {mat for mesh in meshes for mat in mesh.materials if mat}
        images = {node.image for mat in materials if mat.node_tree for node in mat.node_tree.nodes
                  if node.type == "TEX_IMAGE" and node.image}
        for obj in objects:
            bpy.data.objects.remove(obj, do_unlink=True)
        for data, collection in ((meshes, bpy.data.meshes), (materials, bpy.data.materials),
                                 (images, bpy.data.images)):
            for item in data:
                if not item.users:
                    collection.remove(item)

    def import_sector(self, path):
        before = set(self.scene.objects)
        try:
            result = bpy.ops.wm.obj_import(filepath=str(path), forward_axis="Y", up_axis="Z",
                                           use_split_objects=False, use_split_groups=False)
            imported = list(set(self.scene.objects) - before)
            if "FINISHED" not in result or not any(obj.type == "MESH" and len(obj.data.polygons)
                                                  for obj in imported):
                raise ValueError(f"Sector con geometría incompleta en {path}")
            for obj in imported:
                if obj.type != "MESH":
                    continue
                obj.name = path.parent.name
                for mat in obj.data.materials:
                    if mat and mat.node_tree:
                        tex = next((n for n in mat.node_tree.nodes if n.type == "TEX_IMAGE"), None)
                        if tex:
                            mat.node_tree.nodes.active = tex
            return imported
        except Exception:
            self.release(set(self.scene.objects) - before)
            raise

    def frame(self, objects):
        corners = [obj.matrix_world @ Vector(p) for obj in objects if obj.type == "MESH"
                   for p in obj.bound_box]
        lo = Vector(tuple(min(p[k] for p in corners) for k in range(3)))
        hi = Vector(tuple(max(p[k] for p in corners) for k in range(3)))
        for area in bpy.context.screen.areas:
            if area.type == "VIEW_3D":
                view = area.spaces.active.region_3d
                view.view_location = (lo + hi) / 2
                view.view_distance = max(1., (hi - lo).length)
                area.tag_redraw()

    def update(self):
        # Wait for a committed status and import atomically published OBJ revisions.
        # Keep the viewer independent of any other scene or window the user opens.
        if bpy.context.scene != self.scene:
            return
        directory = self.source()
        if not directory or not (directory / "status.json").is_file():
            return
        status = json.loads((directory / "status.json").read_text())
        sector = int(status["sector"])
        if directory != self.session:
            for _, objects in self.patches.values():
                self.release(objects)
            self.patches.clear()
            self.last_framed = 0
            self.session = directory
        for number in range(max(1, sector - self.limit + 1), sector + 1):
            mesh = directory / f"sector-{number}" / "sector.obj"
            info = mesh.stat()
            revision = (info.st_ino, info.st_mtime_ns, info.st_size)
            previous = self.patches.get(number)
            if previous and revision == previous[0]:
                continue
            objects = self.import_sector(mesh)
            if previous:
                self.release(previous[1])
            self.patches[number] = (revision, objects)
            if number == sector and number != self.last_framed:
                self.frame(objects)
                self.last_framed = sector
        for number in list(self.patches):
            if number <= sector - self.limit:
                self.release(self.patches.pop(number)[1])
        self.scene["ATLAS sesión"] = str(directory)
        self.scene["ATLAS sector"] = sector
        self.scene["ATLAS vistas del sector"] = int(status["views"])

    def tick(self):
        try:
            self.update()
            self.status = ""
        except (OSError, RuntimeError, ValueError, KeyError) as exc:
            if str(exc) != self.status:
                self.status = str(exc)
                print(f"[ATLAS] Esperando la próxima revisión del sector: {exc}", flush=True)
        return .5


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--latest", type=Path, help="Raíz de sesiones, normalmente output/fusion.")
    source.add_argument("--sectors", type=Path, help="Carpeta sectores-foto de una captura concreta.")
    args = parser.parse_args(argv)
    viewer = SectorViewer(directory=args.sectors.resolve() if args.sectors else None,
                          latest=args.latest.resolve() if args.latest else None)
    bpy.app.timers.register(viewer.tick, first_interval=0.)


if __name__ == "__main__":
    main(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
