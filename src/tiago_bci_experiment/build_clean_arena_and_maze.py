#!/usr/bin/env python3
"""
build_clean_arena_and_maze.py
Generates a complete, self-contained clean open arena and multi-turn virtual maze:
1. config/maps/open_arena_map.png & .yaml (20m x 20m empty space)
2. config/keepout_masks/multi_turn_maze_mask.png & .yaml (Wide 1.4m multi-turn virtual corridor)
3. config/waypoints/multi_turn_waypoints.yaml (START, P1, GOAL_LEFT, GOAL_RIGHT)
"""

import os
import numpy as np
from PIL import Image, ImageDraw
import yaml


def world_to_pixel(x, y, origin, resolution, height):
    ox, oy = origin[0], origin[1]
    col = int((x - ox) / resolution)
    row = int(height - 1 - ((y - oy) / resolution))
    return col, row


def draw_corridor(draw, p1, p2, width_m, origin, resolution, height, fill=254):
    x1, y1 = p1
    x2, y2 = p2
    half_w = width_m / 2.0
    min_x, max_x = min(x1, x2) - half_w, max(x1, x2) + half_w
    min_y, max_y = min(y1, y2) - half_w, max(y1, y2) + half_w
    c1, r1 = world_to_pixel(min_x, min_y, origin, resolution, height)
    c2, r2 = world_to_pixel(max_x, max_y, origin, resolution, height)
    col_min, col_max = min(c1, c2), max(c1, c2)
    row_min, row_max = min(r1, r2), max(r1, r2)
    draw.rectangle([col_min, row_min, col_max, row_max], fill=fill)


def main():
    pkg_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    maps_dir = os.path.join(pkg_root, 'config', 'maps')
    masks_dir = os.path.join(pkg_root, 'config', 'keepout_masks')
    wp_dir = os.path.join(pkg_root, 'config', 'waypoints')

    os.makedirs(maps_dir, exist_ok=True)
    os.makedirs(masks_dir, exist_ok=True)
    os.makedirs(wp_dir, exist_ok=True)

    resolution = 0.05  # 5cm/pixel
    size_m = 20.0      # 20m x 20m
    pixels = int(size_m / resolution)  # 400x400
    origin = [-10.0, -10.0, 0.0]

    print(f"=== Generating Clean Arena & Multi-Turn Virtual Maze ===")

    # 1. Base Arena Map (White floor, Black border walls)
    arena_arr = np.full((pixels, pixels), 254, dtype=np.uint8)
    arena_img = Image.fromarray(arena_arr)
    arena_draw = ImageDraw.Draw(arena_img)
    wall_th = 6
    arena_draw.rectangle([0, 0, pixels - 1, wall_th], fill=0)
    arena_draw.rectangle([0, pixels - 1 - wall_th, pixels - 1, pixels - 1], fill=0)
    arena_draw.rectangle([0, 0, wall_th, pixels - 1], fill=0)
    arena_draw.rectangle([pixels - 1 - wall_th, 0, pixels - 1, pixels - 1], fill=0)

    arena_png = os.path.join(maps_dir, 'open_arena_map.png')
    arena_yaml = os.path.join(maps_dir, 'open_arena_map.yaml')
    arena_img.save(arena_png)
    with open(arena_yaml, 'w') as f:
        yaml.dump({
            'image': 'open_arena_map.png',
            'mode': 'trinary',
            'resolution': resolution,
            'origin': origin,
            'negate': 0,
            'occupied_thresh': 0.65,
            'free_thresh': 0.25
        }, f, default_flow_style=False)
    print(f" Saved Base Map: {arena_png} & {arena_yaml}")

    # 2. Multi-Turn Keepout Mask (Black 0 = Lethal Keepout, White 254 = Free Corridor)
    mask_arr = np.zeros((pixels, pixels), dtype=np.uint8)
    mask_img = Image.fromarray(mask_arr)
    mask_draw = ImageDraw.Draw(mask_img)

    w = 1.4  # Spacious 1.4 meter wide corridor for smooth turns

    # Stem: START (0,0) -> P1 (3.0, 0.0)
    draw_corridor(mask_draw, (0.0, 0.0), (3.0, 0.0), w, origin, resolution, pixels)

    # Left Branch (3 Turns):
    draw_corridor(mask_draw, (3.0, 0.0), (3.0, 3.0), w, origin, resolution, pixels)
    draw_corridor(mask_draw, (3.0, 3.0), (6.0, 3.0), w, origin, resolution, pixels)
    draw_corridor(mask_draw, (6.0, 3.0), (6.0, 6.0), w, origin, resolution, pixels)

    # Right Branch (3 Turns):
    draw_corridor(mask_draw, (3.0, 0.0), (3.0, -3.0), w, origin, resolution, pixels)
    draw_corridor(mask_draw, (3.0, -3.0), (6.0, -3.0), w, origin, resolution, pixels)
    draw_corridor(mask_draw, (6.0, -3.0), (6.0, -6.0), w, origin, resolution, pixels)

    mask_png = os.path.join(masks_dir, 'multi_turn_maze_mask.png')
    mask_yaml = os.path.join(masks_dir, 'multi_turn_maze_mask.yaml')
    mask_img.save(mask_png)
    with open(mask_yaml, 'w') as f:
        yaml.dump({
            'image': 'multi_turn_maze_mask.png',
            'mode': 'scale',
            'resolution': resolution,
            'origin': origin,
            'negate': 0,
            'occupied_thresh': 0.65,
            'free_thresh': 0.25
        }, f, default_flow_style=False)
    print(f" Saved Keepout Mask: {mask_png} & {mask_yaml}")

    # 3. Waypoints
    wp_yaml = os.path.join(wp_dir, 'multi_turn_waypoints.yaml')
    with open(wp_yaml, 'w') as f:
        yaml.dump({
            'waypoints': {
                'START': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0},
                'P1': {'x': 3.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0},
                'GOAL_LEFT': {'x': 6.0, 'y': 6.0, 'z': 0.0, 'yaw': 1.5708},
                'GOAL_RIGHT': {'x': 6.0, 'y': -6.0, 'z': 0.0, 'yaw': -1.5708}
            }
        }, f, default_flow_style=False)
    print(f" Saved Waypoints: {wp_yaml}")
    print("=== Complete! ===")


if __name__ == '__main__':
    main()
