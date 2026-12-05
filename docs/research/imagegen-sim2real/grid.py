"""Raw sim | translated | real grid for the pitch folder."""

import glob
import sys

from PIL import Image, ImageDraw, ImageFont

root = "/private/tmp/claude-501/s/472834116084/scratchpad/sim_f24b_x/telemetry/raw/sim/2026-12-05"
tr, out = sys.argv[1], sys.argv[2]
rows = [r.split(":") for r in sys.argv[3].split(",")]  # id:cam:real_id
W, H, T = 640, 360, 34
img = Image.new("RGB", (3 * W + 20, len(rows) * (H + 10) + T), "white")
d = ImageDraw.Draw(img)
try:
    f = ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", 22)
except OSError:
    f = None
for k, t in enumerate(
    (
        "Sim render (Antioch)",
        "Translated by gpt-image-2.6 (p3)",
        "Real webcam, same camera",
    )
):
    d.text((k * (W + 10) + 8, 6), t, fill="black", font=f)
for i, (eid, cam, real) in enumerate(rows):
    ep = glob.glob(f"{root}/{eid}*")[0]
    ims = [
        Image.open(f"{ep}/images/before-{cam}.jpg"),
        Image.open(glob.glob(f"{tr}/{eid}*")[0] + f"/before-{cam}.png"),
        Image.open(
            f"/private/tmp/claude-501/s/472834116084/scratchpad/ig/real/{real}/{cam}.jpg"
        ),
    ]
    for k, im in enumerate(ims):
        img.paste(im.convert("RGB").resize((W, H)), (k * (W + 10), T + i * (H + 10)))
img.save(out)
