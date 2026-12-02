#!/usr/bin/env python3
"""Generate the arena floor textures used by the sim (MuJoCo and the browser 3D view).

    python tools/make_floor.py                    # writes models/textures/nhrl_floor_{3lb,12lb}.png
    python tools/make_floor.py --style my.json    # override colours / corner / logo layout

What's modelled: painted plywood (Behr Pro i300 dead flat), sheet seams with screw rows, light wear,
coloured start corners and an optional logo image. The NHRL wiki doesn't document the markings, so
the corner layout below is a placeholder to be matched against a photo of the real cage.

Logo: put your own PNG (transparent background works best) at models/textures/logo.png, or point
"logo.file" at it. It is composited at each position in "logo.positions" (in feet from the arena
centre, +x right, +y up), scaled to "logo.width_ft".

Image orientation matches MuJoCo's plane texture with texrepeat 1 1: image left = world -x,
image top = world +y.
"""

from __future__ import annotations

import argparse
import json
import pathlib

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

ROOT = pathlib.Path(__file__).resolve().parent.parent
TEX = ROOT / "models" / "textures"

STYLE = {
    "base_rgb": [104, 105, 108],          # dead-flat mid gray
    "wear": 0.25,                         # 0 = pristine, 1 = heavily scuffed
    "corners": {                          # placeholder layout; adjust to match the real cage
        "shape": "square",                # "square" or "triangle"
        "size_ft": {"3lb": 1.25, "12lb": 2.5},
        "colors": {"bl": [200, 40, 40], "tr": [40, 90, 210], "tl": None, "br": None},
        "alpha": 0.85,
        "outline_rgb": [235, 235, 235], "outline_in": 0.75,
    },
    "logo": {"file": "logo.png", "width_ft": {"3lb": 2.5, "12lb": 5.0}, "positions": [[0, 0]], "alpha": 0.9},
    "arenas": {
        "3lb": {"ft": 8, "px": 1024, "seams_x": [4], "seams_y": []},     # two 4'x8' sheets
        "12lb": {"ft": 16, "px": 1536, "seams_x": [8], "seams_y": [8]},  # one panel per quadrant
    },
}


def deep_update(a, b):
    for k, v in b.items():
        a[k] = deep_update(dict(a.get(k, {})), v) if isinstance(v, dict) and isinstance(a.get(k), dict) else v
    return a


def blur_noise(rng, n, scale, amp):
    small = rng.standard_normal((max(2, n // scale),) * 2).astype(np.float32)
    im = Image.fromarray(((small - small.min()) / (np.ptp(small) + 1e-9) * 255).astype(np.uint8)).resize((n, n), Image.BICUBIC)
    return (np.asarray(im, np.float32) / 255 - 0.5) * amp


def make(arena: str, st: dict, out: pathlib.Path, seed=7):
    rng = np.random.default_rng(seed)
    A = st["arenas"][arena]
    n, ft = A["px"], A["ft"]
    pf = n / ft
    lum = blur_noise(rng, n, 64, 10) + blur_noise(rng, n, 16, 5) + rng.normal(0, 1.5, (n, n))
    # tire scuffs
    sc = Image.new("L", (n, n), 0)
    d = ImageDraw.Draw(sc)
    for _ in range(int(st["wear"] * 40 * ft / 8)):
        x0, y0 = rng.uniform(0, n, 2)
        ang, L = rng.uniform(0, np.pi), rng.uniform(0.5, 2.5) * pf
        pts = [(x0 + np.cos(ang) * L * t, y0 + np.sin(ang) * L * t + np.sin(t * 3) * 0.2 * pf) for t in np.linspace(0, 1, 12)]
        d.line(pts, fill=int(rng.uniform(4, 14)), width=max(2, int(0.08 * pf)))
    lum -= np.asarray(sc.filter(ImageFilter.GaussianBlur(pf * 0.03)), np.float32)
    rgb = np.stack([np.full((n, n), c, np.float32) for c in st["base_rgb"]], -1) + lum[..., None]

    # coloured corners
    C = st["corners"]
    s = int(C["size_ft"][arena] * pf)
    ow = max(1, int(C["outline_in"] / 12 * pf))
    yy, xx = np.mgrid[0:n, 0:n]
    for key, col in C["colors"].items():
        if not col:
            continue
        cx = 0 if key[1] == "l" else n - 1
        cy = 0 if key[0] == "t" else n - 1
        dx, dy = np.abs(xx - cx), np.abs(yy - cy)
        if C["shape"] == "triangle":
            inside, edge = dx + dy < s, (dx + dy >= s - ow) & (dx + dy < s)
        else:
            inside = (dx < s) & (dy < s)
            edge = inside & ((dx >= s - ow) | (dy >= s - ow))
        a = C["alpha"]
        rgb[inside] = rgb[inside] * (1 - a) + np.array(col, np.float32) * a + lum[inside][:, None] * a
        if C.get("outline_rgb"):
            rgb[edge] = np.array(C["outline_rgb"], np.float32)

    # seams + screw rows
    w = max(2, n // 1400)
    r = max(2, int(0.025 * pf))
    for sx in A["seams_x"]:
        c = int(sx * pf)
        rgb[:, c - w:c + w] -= 38
        for side in (-1, 1):
            for v in np.arange(0.5, ft, 1.0):
                px, py = c + side * int(0.12 * pf), int(v * pf)
                rgb[py - r:py + r, px - r:px + r] -= 18
    for sy in A["seams_y"]:
        c = int(sy * pf)
        rgb[c - w:c + w, :] -= 38
        for side in (-1, 1):
            for v in np.arange(0.5, ft, 1.0):
                py, px = c + side * int(0.12 * pf), int(v * pf)
                rgb[py - r:py + r, px - r:px + r] -= 18

    img = Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8))
    L = st["logo"]
    lf = pathlib.Path(L["file"])
    lf = lf if lf.is_absolute() else TEX / lf
    if lf.exists():
        logo = Image.open(lf).convert("RGBA")
        wpx = int(L["width_ft"][arena] * pf)
        logo = logo.resize((wpx, max(1, int(logo.height * wpx / logo.width))), Image.LANCZOS)
        alpha = logo.getchannel("A").point(lambda v: int(v * L["alpha"]))
        for x_ft, y_ft in L["positions"]:
            px = int((x_ft + ft / 2) * pf - logo.width / 2)
            py = int((ft / 2 - y_ft) * pf - logo.height / 2)
            img.paste(logo.convert("RGB"), (px, py), alpha)
        print(f"  logo: {lf.name} at {L['positions']}")
    img.save(out, optimize=True)
    print(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--style", help="JSON file overriding parts of STYLE")
    ap.add_argument("--out", default=str(TEX))
    a = ap.parse_args()
    st = deep_update(json.loads(json.dumps(STYLE)), json.load(open(a.style)) if a.style else {})
    for arena in st["arenas"]:
        make(arena, st, pathlib.Path(a.out) / f"nhrl_floor_{arena}.png")


if __name__ == "__main__":
    main()
