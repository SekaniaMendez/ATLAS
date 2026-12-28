"""Make a side-by-side orbit using the exact cameras saved in an adaptive-mesh comparison."""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile

import numpy as np
from PIL import Image, ImageDraw

from .compare_adaptive_views import Route, font, virtual_rays


def film(base, projected, views, output):
    settings = json.loads(views.read_text())
    cameras = sorted(settings["virtual"], key=lambda v: v["angle_deg"])
    target = np.asarray(settings["target_map_m"])
    anchor = np.asarray(next(v["eye_map_m"] for v in cameras if v["angle_deg"] == 0))
    width_m = settings["view_width_m"]
    for view in cameras:
        _, eye = virtual_rays(target, anchor, view["angle_deg"], width_m, (3, 3))
        if not np.allclose(eye, view["eye_map_m"], atol=.00001, rtol=0):
            raise ValueError("La órbita reconstruida difiere de los encuadres de referencia.")
    if output.exists():
        raise FileExistsError(output)
    models = [Route(base), Route(projected)]
    width, height = 540, 360
    gutter, header = 8, 50
    size = (2 * width + gutter, height + header)
    title_font, angle_font = font(20, True), font(17)
    fps = 15
    steps = np.linspace(cameras[0]["angle_deg"], cameras[-1]["angle_deg"], 51)
    with tempfile.TemporaryDirectory(dir=output.parent, prefix=".giro-") as temp:
        encoded = Path(temp) / "giro.mp4"
        cmd = ["ffmpeg", "-nostdin", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
               "-s", f"{size[0]}x{size[1]}", "-framerate", str(fps), "-i", "-", "-an",
               "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "15", "-threads", "2",
               "-movflags", "+faststart", str(encoded)]
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as encoder:
            try:
                for i, angle in enumerate(steps):
                    rays, _ = virtual_rays(target, anchor, angle, width_m, (width*2, height*2))
                    frame = Image.new("RGB", size, "#f4f3ee")
                    draw = ImageDraw.Draw(frame)
                    for n, (model, name) in enumerate(zip(models, ("Textura anterior", "Fotos reproyectadas"))):
                        photo, _ = model.render(rays)
                        photo = Image.fromarray(photo).resize((width, height), Image.Resampling.BOX)
                        x = n*(width+gutter)
                        frame.paste(photo, (x, header))
                        draw.text((x + 12, 12), name, font=title_font, fill="#183333")
                    draw.text((size[0]-68, 15), f"{angle:+.0f}°", font=angle_font, fill="#365353")
                    pixels = frame.tobytes()
                    repeat = 10 if i in (0, len(steps)//2, len(steps)-1) else 1
                    for _ in range(repeat):
                        encoder.stdin.write(pixels)
            finally:
                encoder.stdin.close()
            if encoder.wait():
                raise RuntimeError("Falló la codificación del giro.")
        encoded.rename(output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for argument in ("base", "projected", "views", "output"):
        parser.add_argument(argument, type=Path)
    args = parser.parse_args()
    film(args.base, args.projected, args.views, args.output)
