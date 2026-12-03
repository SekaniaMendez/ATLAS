"""Exercise the Blender viewer on each published revision of a completed sector replay."""
import argparse
import json
import os
from pathlib import Path
import statistics
import sys
import tempfile
from time import perf_counter

import bpy

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.fusion.watch_photo_sectors_blender import SectorViewer


def validate(source):
    folders = sorted(source.glob("sector-*/sector.obj"), key=lambda p: int(p.parent.name[7:]))
    if not folders:
        raise ValueError(f"No hay sectores para comprobar en {source}")
    original = bpy.context.scene
    initial_objects = set(original.objects)
    elapsed = []
    triangles = 0
    with tempfile.TemporaryDirectory() as scratch:
        root = Path(scratch)
        series = root / "prueba" / "sectores-foto"
        series.mkdir(parents=True)
        viewer = SectorViewer(latest=root)
        callback = viewer.tick
        bpy.app.timers.register(callback)
        assert bpy.app.timers.is_registered(callback)
        for obj in folders:
            directory = series / obj.parent.name
            directory.mkdir()
            for file in [obj.with_suffix(".mtl"), *obj.parent.glob("*.tga")]:
                (directory / file.name).symlink_to(file.resolve())
            header, *patches = obj.read_text().split("g foto")
            expected = 0
            sector = int(directory.name[7:])
            for views, patch in enumerate(patches, 1):
                header += "g foto" + patch
                expected += patch.count("\nf ")
                temp = directory / "sector.tmp"
                temp.write_text(header)
                os.replace(temp, directory / "sector.obj")
                temp = series / "status.tmp"
                temp.write_text(json.dumps(dict(sector=sector, views=views)))
                os.replace(temp, series / "status.json")
                started = perf_counter()
                assert callback() == .5 and not viewer.status
                actual = viewer.patches[sector][1]
                assert sum(len(mesh.data.polygons) for mesh in actual) == expected
                assert len(viewer.patches) <= viewer.limit
                assert viewer.scene["ATLAS vistas del sector"] == views
                for mesh in actual:
                    assert mesh.data.uv_layers.active
                    for mat in mesh.data.materials:
                        image = mat.node_tree.nodes.active.image
                        assert image.size[0] > 0 and image.size[1] > 0
                elapsed.append(1000 * (perf_counter() - started))
                old_pointer = actual[0].as_pointer()
                assert callback() == .5
                assert viewer.patches[sector][1][0].as_pointer() == old_pointer
            triangles += expected
        assert set(original.objects) == initial_objects
        bpy.app.timers.unregister(callback)
    durations = sorted(elapsed)
    return dict(sectors=len(folders), updates=len(durations), triangles=triangles,
                median_ms=statistics.median(durations), p95_ms=durations[round(.95 * (len(durations)-1))])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sectors", type=Path)
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
    print(json.dumps(validate(args.sectors.resolve()), indent=2))
