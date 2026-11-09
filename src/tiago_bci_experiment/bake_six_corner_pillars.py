#!/usr/bin/env python3
"""
Bakes the six-corner maze's landmark pillars into six_corner_maze_map.png
so AMCL's likelihood field (computed from the static map) actually
expects them, instead of treating every pillar return as an unexplained
anomaly -- the exact same reason large_maze_map's bake_pillars_into_map.py
exists; see that file and generate_six_corner_maze_world.py's docstring
for the full story of why this maze needs pillars at all despite being
much smaller than large_maze_map.
"""
import sys
import math
import numpy as np
from PIL import Image

sys.path.insert(0, "/home/user/exchange/tiago_ws/src/tiago_bci_experiment")
from generate_six_corner_maze_world import PILLARS, PILLAR_SIZE, ORIGIN

MAP_PNG = "/home/user/exchange/tiago_ws/src/config/maps/six_corner_maze_map.png"
RES = 0.05


def world_to_pixel(x, y, origin, resolution, height):
    ox, oy = origin[0], origin[1]
    col = int((x - ox) / resolution)
    row = int(height - 1 - ((y - oy) / resolution))
    return col, row


def main():
    img = Image.open(MAP_PNG)
    arr = np.array(img)
    h, w = arr.shape

    sx, sy, _ = PILLAR_SIZE
    half_px = int((max(sx, sy) / 2.0) / RES) + 1

    for x, y in PILLARS:
        col, row = world_to_pixel(x, y, ORIGIN, RES, h)
        r0, r1 = max(0, row - half_px), min(h, row + half_px + 1)
        c0, c1 = max(0, col - half_px), min(w, col + half_px + 1)
        arr[r0:r1, c0:c1] = 0  # occupied

    out = Image.fromarray(arr)
    out.save(MAP_PNG)
    print(f"Baked {len(PILLARS)} pillars into {MAP_PNG}")


if __name__ == "__main__":
    main()
