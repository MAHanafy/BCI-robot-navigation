#!/usr/bin/env python3
"""
render_keepout_figure.py -- turn the keepout mask into a presentation-
quality figure.

The mask ROS actually consumes is a 126x178 PNG at 0.05 m/px -- about a
kilobyte, and roughly a thumbnail on screen. Useful to Nav2, useless on a
slide. This upscales it with NEAREST resampling (so one mask cell stays
one visible square rather than being blurred into a gradient that isn't
there), colourises it by what each value MEANS to the planner, and
overlays the real waypoints read from the waypoint YAML.

The mask is not binary: the six-corner mask carries 52 distinct values --
0 (lethal), 254 (free), and a baked inflation ramp between them. Showing
that ramp is the point. A two-colour rendering would imply a hard wall
where the planner actually sees a soft cost gradient, which is precisely
the thing this project keeps having to explain.

Usage:
    python3 render_keepout_figure.py
    python3 render_keepout_figure.py --scale 10 --out /tmp/fig.png
    python3 render_keepout_figure.py \
        --mask  path/to/hardware_keepout_mask.png \
        --yaml  path/to/hardware_keepout_mask.yaml \
        --waypoints path/to/hardware_waypoints.yaml

Re-run it against the regenerated hardware mask once the real room has
been mapped -- same figure, real geometry.
"""
import argparse
import os

import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFont

WS = os.path.expanduser("~/exchange/tiago_ws/src/config")
DEF_MASK = os.path.join(WS, "keepout_masks/six_corner_keepout_mask.png")
DEF_YAML = os.path.join(WS, "keepout_masks/six_corner_keepout_mask.yaml")
DEF_WPTS = os.path.join(WS, "waypoints/six_corner_waypoints.yaml")

# Palette shared with the project's written deliverables so figures,
# slides and the transfer plan read as one document set.
INK      = (28, 32, 28)
MUTED    = (107, 113, 106)
SHEET    = (250, 251, 248)
RULE     = (212, 215, 208)
DRIVABLE = (255, 255, 255)
RAMP_LO  = (239, 228, 203)   # just inside the drivable corridor
RAMP_HI  = (168, 118, 12)    # approaching lethal
LETHAL   = (44, 42, 36)
ACCENT   = (168, 118, 12)
GOALC    = (62, 107, 79)

FONT_DIRS = [
    "/usr/share/fonts/truetype/dejavu",
    "/usr/share/fonts/truetype/liberation",
]


def font(name, size):
    for d in FONT_DIRS:
        p = os.path.join(d, name)
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def colourise(mask):
    """Map mask values to planner meaning.

    254        -> drivable
    1..253     -> inflation ramp, interpolated lo->hi as cost rises
    0          -> lethal / keepout
    """
    h, w = mask.shape
    rgb = np.zeros((h, w, 3), dtype=np.uint8)

    rgb[mask == 0] = LETHAL
    rgb[mask >= 254] = DRIVABLE

    mid = (mask > 0) & (mask < 254)
    if mid.any():
        # t = 0 at the free end of the ramp, 1 at the lethal end
        t = 1.0 - (mask[mid].astype(np.float32) / 254.0)
        for c in range(3):
            rgb[..., c][mid] = (
                RAMP_LO[c] + (RAMP_HI[c] - RAMP_LO[c]) * t
            ).astype(np.uint8)
    return rgb


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--mask", default=DEF_MASK)
    ap.add_argument("--yaml", default=DEF_YAML)
    ap.add_argument("--waypoints", default=DEF_WPTS)
    ap.add_argument("--scale", type=int, default=9, help="px per mask cell (default 9)")
    ap.add_argument("--out", default=os.path.expanduser("~/six_corner_keepout_figure.png"))
    ap.add_argument("--title", default="Keepout mask — six-corner maze")
    args = ap.parse_args()

    mask = np.array(Image.open(args.mask).convert("L"))
    h, w = mask.shape

    with open(args.yaml) as f:
        meta = yaml.safe_load(f)
    res = float(meta.get("resolution", 0.05))
    ox, oy, *_ = meta.get("origin", [0.0, 0.0, 0.0])

    waypoints, turns = {}, {}
    if os.path.exists(args.waypoints):
        with open(args.waypoints) as f:
            wp = yaml.safe_load(f) or {}
        waypoints = wp.get("waypoints", {}) or {}
        turns = wp.get("turn_directions", {}) or {}

    s = args.scale
    body = Image.fromarray(colourise(mask), "RGB").resize(
        (w * s, h * s), Image.NEAREST
    )

    pad_l, pad_t, pad_r, pad_b = 74, 96, 300, 96
    W, H = body.width + pad_l + pad_r, body.height + pad_t + pad_b
    canvas = Image.new("RGB", (W, H), SHEET)
    canvas.paste(body, (pad_l, pad_t))
    d = ImageDraw.Draw(canvas)
    d.rectangle([pad_l, pad_t, pad_l + body.width, pad_t + body.height],
                outline=RULE, width=2)

    f_title = font("DejaVuSans-Bold.ttf", 34)
    f_sub   = font("DejaVuSans.ttf", 17)
    f_lbl   = font("DejaVuSansMono-Bold.ttf", 17)
    f_small = font("DejaVuSansMono.ttf", 14)
    f_leg   = font("DejaVuSans.ttf", 16)

    d.text((pad_l, 30), args.title, font=f_title, fill=INK)
    d.text((pad_l, 70),
           f"{w}×{h} cells · {res:.2f} m/cell · "
           f"{w*res:.2f} m × {h*res:.2f} m · origin ({ox:.3f}, {oy:.3f})",
           font=f_sub, fill=MUTED)

    def to_px(x, y):
        return (pad_l + ((x - ox) / res) * s,
                pad_t + (h - 1 - ((y - oy) / res)) * s)

    # true-path polyline, in corner order
    seq = ["START"] + [f"C{i}" for i in range(1, 7)] + ["GOAL"]
    pts = [to_px(waypoints[n]["x"], waypoints[n]["y"])
           for n in seq if n in waypoints]
    if len(pts) > 1:
        d.line(pts, fill=ACCENT, width=3, joint="curve")

    for name in seq:
        if name not in waypoints:
            continue
        px, py = to_px(waypoints[name]["x"], waypoints[name]["y"])
        goal = name == "GOAL"
        col = GOALC if goal else INK
        r = 9 if name in ("START", "GOAL") else 7
        d.ellipse([px - r, py - r, px + r, py + r],
                  fill=SHEET, outline=col, width=3)

        label = name
        if name in turns:
            label = f"{name} · {turns[name][0]}"
        tw = d.textlength(label, font=f_lbl)
        # keep labels inside the frame
        lx = px + 16 if px < pad_l + body.width * 0.62 else px - 16 - tw
        ly_ = py - 9
        # Knock a panel out behind the label: waypoints sit ON the path
        # polyline, so an unbacked label gets struck through by it.
        d.rectangle([lx - 6, ly_ - 4, lx + tw + 6, ly_ + 22],
                    fill=SHEET, outline=RULE, width=1)
        d.text((lx, ly_), label, font=f_lbl, fill=col)

    # dead-end stubs, drawn from the *_WRONG waypoints that exist
    for name, wpt in waypoints.items():
        if not name.endswith("_WRONG"):
            continue
        base = name[:-6]
        if base not in waypoints:
            continue
        a = to_px(waypoints[base]["x"], waypoints[base]["y"])
        b = to_px(wpt["x"], wpt["y"])
        d.line([a, b], fill=(155, 44, 30), width=3)
        d.ellipse([b[0] - 5, b[1] - 5, b[0] + 5, b[1] + 5], fill=(155, 44, 30))

    # scale bar: one metre
    bx, by = pad_l, pad_t + body.height + 34
    one_m = (1.0 / res) * s
    d.line([bx, by, bx + one_m, by], fill=INK, width=3)
    for e in (bx, bx + one_m):
        d.line([e, by - 7, e, by + 7], fill=INK, width=3)
    d.text((bx + one_m + 12, by - 10), "1 m", font=f_small, fill=MUTED)

    # legend
    lx, ly = pad_l + body.width + 34, pad_t + 4
    d.text((lx, ly), "WHAT THE PLANNER SEES", font=f_small, fill=ACCENT)
    ly += 34

    def swatch(fill, title, note, outline=None):
        nonlocal ly
        d.rectangle([lx, ly, lx + 34, ly + 20], fill=fill,
                    outline=outline or RULE, width=2)
        d.text((lx + 46, ly - 2), title, font=f_leg, fill=INK)
        d.text((lx + 46, ly + 18), note, font=f_small, fill=MUTED)
        ly += 52

    swatch(DRIVABLE, "Drivable", "value 254 — free")
    grad = Image.new("RGB", (34, 20))
    gd = ImageDraw.Draw(grad)
    for i in range(34):
        t = i / 33.0
        gd.line([i, 0, i, 20], fill=tuple(
            int(RAMP_LO[c] + (RAMP_HI[c] - RAMP_LO[c]) * t) for c in range(3)))
    canvas.paste(grad, (lx, ly))
    d.rectangle([lx, ly, lx + 34, ly + 20], outline=RULE, width=2)
    d.text((lx + 46, ly - 2), "Inflation ramp", font=f_leg, fill=INK)
    d.text((lx + 46, ly + 18), "rising cost, not a wall", font=f_small, fill=MUTED)
    ly += 52
    swatch(LETHAL, "Keepout", "value 0 — lethal")

    ly += 10
    d.line([lx, ly, lx + 250, ly], fill=RULE, width=2)
    ly += 22
    d.line([lx, ly + 9, lx + 34, ly + 9], fill=ACCENT, width=3)
    d.text((lx + 46, ly - 1), "True path", font=f_leg, fill=INK)
    ly += 38
    d.line([lx, ly + 9, lx + 34, ly + 9], fill=(155, 44, 30), width=3)
    d.text((lx + 46, ly - 1), "Wrong-turn dead end", font=f_leg, fill=INK)
    ly += 46

    d.text((lx, ly),
           "The corridor boundary is\n"
           "enforced entirely by this\n"
           "mask. No physical wall\n"
           "exists along it.",
           font=f_leg, fill=MUTED, spacing=7)

    canvas.save(args.out)
    print(f"wrote {args.out}  ({canvas.width}×{canvas.height})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
