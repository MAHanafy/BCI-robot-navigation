#!/usr/bin/env python3
"""
Bakes the landmark pillars into large_maze_map.png so AMCL's likelihood
field (computed from the static map) actually expects them, instead of
treating every pillar-return as an unexplained anomaly.
"""
import sys
import numpy as np
from PIL import Image

sys.path.insert(0, "/tmp")
from generate_large_maze_world import SEGMENTS, pillars_for_segment, PILLAR_SIZE
import math

MAP_PNG = "/home/user/exchange/tiago_ws/src/config/maps/large_maze_map.png"
RES = 0.05
ORIGIN = [-3.0, -15.0, 0.0]


def world_to_pixel(x, y, origin, resolution, height):
    ox, oy = origin[0], origin[1]
    col = int((x - ox) / resolution)
    row = int(height - 1 - ((y - oy) / resolution))
    return col, row


def main():
    img = Image.open(MAP_PNG)
    arr = np.array(img)
    h, w = arr.shape

    all_pillars = []
    for p1, p2 in SEGMENTS:
        all_pillars.extend(pillars_for_segment(p1, p2))
    deduped = []
    for x, y in all_pillars:
        if not any(math.hypot(x - ex, y - ey) < 1.0 for ex, ey in deduped):
            deduped.append((x, y))

    sx, sy, _ = PILLAR_SIZE
    half_px = int((max(sx, sy) / 2.0) / RES) + 1  # +1 pixel margin

    for x, y in deduped:
        col, row = world_to_pixel(x, y, ORIGIN, RES, h)
        r0, r1 = max(0, row - half_px), min(h, row + half_px + 1)
        c0, c1 = max(0, col - half_px), min(w, col + half_px + 1)
        arr[r0:r1, c0:c1] = 0  # occupied

    out = Image.fromarray(arr)
    out.save(MAP_PNG)
    print(f"Baked {len(deduped)} pillars into {MAP_PNG}")


if __name__ == "__main__":
    main()
