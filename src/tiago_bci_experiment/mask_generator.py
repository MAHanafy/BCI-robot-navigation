#!/usr/bin/env python3
"""
Nav2 Keepout Mask & Map Generator Utility
Generates:
1. 'arena'       : Open arena base map (20m x 20m) with perimeter walls.
2. 'multi_turn'  : Multi-turn S-bend / multi-corner virtual maze inside a bounding box.
3. 't_maze'      : Standard T-junction virtual corridor.
"""

import os
import sys
import argparse
import numpy as np
from PIL import Image, ImageDraw

try:
    import yaml
except ImportError:
    yaml = None


def load_map_yaml(yaml_path: str):
    """Loads map metadata from YAML file."""
    if yaml is not None:
        with open(yaml_path, 'r') as f:
            return yaml.safe_load(f)

    data = {}
    with open(yaml_path, 'r') as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#') or ':' not in line:
                continue
            k, v = line.split(':', 1)
            k, v = k.strip(), v.strip()
            if v.startswith('[') and v.endswith(']'):
                data[k] = [float(x.strip()) for x in v[1:-1].split(',') if x.strip()]
            else:
                try:
                    data[k] = float(v)
                except ValueError:
                    data[k] = v
    return data


def save_yaml(data: dict, out_path: str):
    """Saves dictionary as YAML."""
    if yaml is not None:
        with open(out_path, 'w') as f:
            yaml.dump(data, f, default_flow_style=False)
        return

    with open(out_path, 'w') as f:
        for k, v in data.items():
            if isinstance(v, list):
                f.write(f"{k}: [{', '.join(str(x) for x in v)}]\n")
            else:
                f.write(f"{k}: {v}\n")


def world_to_map_pixel(x: float, y: float, origin: list, resolution: float, height: int):
    """Converts (x, y) meters in map frame to (col, row) image pixel."""
    ox, oy = origin[0], origin[1]
    col = int((x - ox) / resolution)
    row = int(height - 1 - ((y - oy) / resolution))
    return col, row


def draw_corridor_segment(draw, p1, p2, width_m, origin, resolution, height, fill_val=254):
    """Draws a thick corridor rectangle between two endpoints p1=(x1,y1) and p2=(x2,y2)."""
    x1, y1 = p1
    x2, y2 = p2
    half_w = width_m / 2.0

    min_x, max_x = min(x1, x2) - half_w, max(x1, x2) + half_w
    min_y, max_y = min(y1, y2) - half_w, max(y1, y2) + half_w

    c1, r1 = world_to_map_pixel(min_x, min_y, origin, resolution, height)
    c2, r2 = world_to_map_pixel(max_x, max_y, origin, resolution, height)

    col_min, col_max = min(c1, c2), max(c1, c2)
    row_min, row_max = min(r1, r2), max(r1, r2)
    draw.rectangle([col_min, row_min, col_max, row_max], fill=fill_val)


def bake_inflation_gradient(mask_arr, resolution: float, gradient_width_m: float = 0.55,
                             free_val: int = 254, occupied_val: int = 0):
    """Softens a hard binary keepout mask into a graduated one.

    nav2_costmap_2d::KeepoutFilter applies the mask value as real cost onto
    the master costmap (via the costmap_filter_info_server's base/multiplier,
    both 0.0/1.0 here -- effectively a 1:1 passthrough of the mask's implied
    occupancy into cost). A purely binary mask (every pixel either fully
    free or fully occupied, as draw_corridor_segment produces) therefore
    gives KeepoutFilter cells zero inflation cushion: cost jumps straight
    from 0 to LETHAL with no gradient, unlike every other obstacle source
    in this stack (ObstacleLayer/VoxelLayer/StaticLayer), which all get a
    smooth cost ramp from InflationLayer. This was the original Phase 7
    finding and, per the 2026-09-02 reliability sweep, the root cause of
    every keepout-boundary wedge found since (at turn corners AND on plain
    straight corridor edges) -- point-fixes (corridor/pocket widening)
    only patched specific observed wedge locations, not the general
    problem.

    This function keeps the caller's exact hard-boundary geometry (the
    binary mask already drawn via draw_corridor_segment + any corner
    pockets) as the true keepout line, and only ramps DOWN the free-side
    pixel values within `gradient_width_m` of that line -- from fully
    free (free_val, cost 0) at the ramp's outer edge down toward fully
    occupied (occupied_val, cost LETHAL) right at the boundary. Pixels
    already on the occupied side are left untouched at occupied_val: the
    true keepout boundary itself stays exactly where it was drawn, this
    only adds real inflation-like cost buildup approaching it from the
    free side -- mirroring how a normal obstacle's inflation footprint
    works, using the same default `gradient_width_m` as this project's
    InflationLayer.inflation_radius (0.55m) for consistency with every
    other cost source DWB already reacts to.

    A linear ramp is used rather than InflationLayer's exponential decay
    curve (cost_scaling_factor) -- gives DWB real gradient information to
    steer on well before the hard edge, which is the actual fix; matching
    the exact curve shape was not attempted.
    """
    from scipy.ndimage import distance_transform_edt

    is_free = mask_arr == free_val
    # For each free pixel, Euclidean distance (in pixels) to the nearest
    # non-free (occupied) pixel -- i.e. how far it sits from the hard
    # keepout boundary.
    dist_px = distance_transform_edt(is_free)
    dist_m = dist_px * resolution

    gradient_width_m = max(gradient_width_m, 1e-6)
    ramp_fraction = np.clip(dist_m / gradient_width_m, 0.0, 1.0)

    out = mask_arr.copy()
    ramped_val = np.round(occupied_val + ramp_fraction * (free_val - occupied_val)).astype(mask_arr.dtype)
    out[is_free] = ramped_val[is_free]
    return out


def generate_open_arena(output_map_yaml: str, size_m: float = 20.0, resolution: float = 0.05):
    """Creates a clean, open 2D arena map with outer perimeter walls."""
    out_dir = os.path.dirname(os.path.abspath(output_map_yaml))
    os.makedirs(out_dir, exist_ok=True)

    pixels = int(size_m / resolution)
    origin = [-size_m / 2.0, -size_m / 2.0, 0.0]

    # White floor (254 = free)
    img_arr = np.full((pixels, pixels), 254, dtype=np.uint8)
    img = Image.fromarray(img_arr)
    draw = ImageDraw.Draw(img)

    # 4 boundary walls (0 = occupied obstacle)
    wall_th = 6
    draw.rectangle([0, 0, pixels - 1, wall_th], fill=0)
    draw.rectangle([0, pixels - 1 - wall_th, pixels - 1, pixels - 1], fill=0)
    draw.rectangle([0, 0, wall_th, pixels - 1], fill=0)
    draw.rectangle([pixels - 1 - wall_th, 0, pixels - 1, pixels - 1], fill=0)

    png_filename = "open_arena_map.png"
    png_path = os.path.join(out_dir, png_filename)
    img.save(png_path)

    yaml_data = {
        'image': png_filename,
        'mode': 'trinary',
        'resolution': resolution,
        'origin': origin,
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.25
    }
    save_yaml(yaml_data, output_map_yaml)
    print(f"Generated Open Arena Base Map -> {png_path} & {output_map_yaml}")


def generate_multi_turn_maze(
    map_yaml_path: str,
    output_mask_yaml_path: str,
    output_waypoints_path: str,
    corridor_width: float = 1.3
):
    """
    Generates a multi-turn virtual maze inside the arena box:
    - START: (0, 0)
    - Stem: (0,0) -> P1 (2.5, 0)
    - LEFT ROUTE (3 turns): P1 -> (2.5, 2.5) -> (5.0, 2.5) -> GOAL_LEFT (5.0, 5.0)
    - RIGHT ROUTE (3 turns): P1 -> (2.5, -2.5) -> (5.0, -2.5) -> GOAL_RIGHT (5.0, -5.0)
    """
    map_data = load_map_yaml(map_yaml_path)
    map_dir = os.path.dirname(os.path.abspath(map_yaml_path))
    image_filename = str(map_data.get('image', 'open_arena_map.png'))
    image_path = os.path.join(map_dir, image_filename) if not os.path.isabs(image_filename) else image_filename

    resolution = float(map_data.get('resolution', 0.05))
    origin = map_data.get('origin', [-10.0, -10.0, 0.0])

    if os.path.exists(image_path):
        src_img = Image.open(image_path)
        width, height = src_img.size
    else:
        width, height = 400, 400

    # 0 = Lethal Keepout / Purple
    mask_arr = np.zeros((height, width), dtype=np.uint8)
    mask_img = Image.fromarray(mask_arr)
    draw = ImageDraw.Draw(mask_img)

    # 1. Main Stem: START -> P1 (1.6m)
    draw_corridor_segment(draw, (0.0, 0.0), (1.6, 0.0), corridor_width, origin, resolution, height)

    # 2. Left Branch: 3 sequential turns (fits inside open lobby)
    draw_corridor_segment(draw, (1.6, 0.0), (1.6, 1.4), corridor_width, origin, resolution, height)
    draw_corridor_segment(draw, (1.6, 1.4), (3.0, 1.4), corridor_width, origin, resolution, height)
    draw_corridor_segment(draw, (3.0, 1.4), (3.0, 2.2), corridor_width, origin, resolution, height)

    # 3. Right Branch: 3 sequential turns (fits inside open lobby)
    draw_corridor_segment(draw, (1.6, 0.0), (1.6, -1.4), corridor_width, origin, resolution, height)
    draw_corridor_segment(draw, (1.6, -1.4), (3.0, -1.4), corridor_width, origin, resolution, height)
    draw_corridor_segment(draw, (3.0, -1.4), (3.0, -2.2), corridor_width, origin, resolution, height)

    out_dir = os.path.dirname(os.path.abspath(output_mask_yaml_path))
    os.makedirs(out_dir, exist_ok=True)
    mask_png_name = "multi_turn_maze_mask.png"
    mask_png_path = os.path.join(out_dir, mask_png_name)
    mask_img.save(mask_png_path)

    mask_yaml_data = {
        'image': mask_png_name,
        'mode': 'scale',
        'resolution': resolution,
        'origin': origin,
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.25
    }
    save_yaml(mask_yaml_data, output_mask_yaml_path)
    print(f"Generated Multi-Turn Mask -> {mask_png_path} & {output_mask_yaml_path}")

    # Generate corresponding waypoints
    waypoints_data = {
        'waypoints': {
            'START': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0},
            'P1': {'x': 1.6, 'y': 0.0, 'z': 0.0, 'yaw': 0.0},
            'CORNER_L1': {'x': 1.6, 'y': 1.4, 'z': 0.0, 'yaw': 1.5708},
            'CORNER_L2': {'x': 3.0, 'y': 1.4, 'z': 0.0, 'yaw': 0.0},
            'GOAL_LEFT': {'x': 3.0, 'y': 2.2, 'z': 0.0, 'yaw': 1.5708},
            'CORNER_R1': {'x': 1.6, 'y': -1.4, 'z': 0.0, 'yaw': -1.5708},
            'CORNER_R2': {'x': 3.0, 'y': -1.4, 'z': 0.0, 'yaw': 0.0},
            'GOAL_RIGHT': {'x': 3.0, 'y': -2.2, 'z': 0.0, 'yaw': -1.5708}
        }
    }
    wp_dir = os.path.dirname(os.path.abspath(output_waypoints_path))
    os.makedirs(wp_dir, exist_ok=True)
    save_yaml(waypoints_data, output_waypoints_path)
    print(f"Generated Multi-Turn Waypoints -> {output_waypoints_path}")


def generate_t_maze_keepout(
    map_yaml_path: str,
    output_mask_yaml_path: str,
    corridor_width: float = 1.2,
    corridor_length: float = 2.0,
    branch_width: float = 1.2,
    branch_span: float = 3.0,
    start_x: float = 0.0,
    start_y: float = 0.0
):
    """Creates a standard T-junction virtual corridor mask."""
    map_data = load_map_yaml(map_yaml_path)
    map_dir = os.path.dirname(os.path.abspath(map_yaml_path))

    image_filename = str(map_data.get('image', 'maze_map.png'))
    image_path = os.path.join(map_dir, image_filename) if not os.path.isabs(image_filename) else image_filename

    resolution = float(map_data.get('resolution', 0.05))
    origin = map_data.get('origin', [-5.0, -5.0, 0.0])

    if os.path.exists(image_path):
        src_img = Image.open(image_path)
        width, height = src_img.size
    else:
        width, height = 200, 200

    mask_arr = np.zeros((height, width), dtype=np.uint8)
    mask_img = Image.fromarray(mask_arr)
    draw = ImageDraw.Draw(mask_img)

    # 1. Main Stem
    draw_corridor_segment(draw, (start_x, start_y), (start_x + corridor_length, start_y), corridor_width, origin, resolution, height)

    # 2. Cross Branch
    bx = start_x + corridor_length
    draw_corridor_segment(draw, (bx, start_y - branch_span / 2.0), (bx, start_y + branch_span / 2.0), branch_width, origin, resolution, height)

    out_dir = os.path.dirname(os.path.abspath(output_mask_yaml_path))
    os.makedirs(out_dir, exist_ok=True)
    mask_img_filename = "maze_keepout_mask.png"
    mask_img_path = os.path.join(out_dir, mask_img_filename)
    mask_img.save(mask_img_path)

    mask_yaml_content = {
        'image': mask_img_filename,
        'mode': 'scale',
        'resolution': resolution,
        'origin': origin,
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.25
    }
    save_yaml(mask_yaml_content, output_mask_yaml_path)
    print(f"Generated T-Maze Mask -> {mask_img_path} & {output_mask_yaml_path}")


def main():
    parser = argparse.ArgumentParser(description="Generate Nav2 Keepout Masks and Arena Maps for TIAGo")
    parser.add_argument('--type', type=str, default='multi_turn', choices=['multi_turn', 't_maze', 'arena'], help='Generation type')
    parser.add_argument('--map-yaml', type=str, default='config/maps/open_arena_map.yaml', help='Path to source map YAML')
    parser.add_argument('--out-mask-yaml', type=str, default='config/keepout_masks/multi_turn_maze_mask.yaml', help='Output mask YAML')
    parser.add_argument('--out-wp-yaml', type=str, default='config/waypoints/multi_turn_waypoints.yaml', help='Output waypoints YAML')
    parser.add_argument('--corridor-width', type=float, default=1.3, help='Width of corridor in meters')

    args = parser.parse_args()

    if args.type == 'arena':
        generate_open_arena(output_map_yaml=args.map_yaml)
    elif args.type == 'multi_turn':
        # Generate arena map first if not existing
        if not os.path.exists(args.map_yaml):
            generate_open_arena(output_map_yaml=args.map_yaml)
        generate_multi_turn_maze(
            map_yaml_path=args.map_yaml,
            output_mask_yaml_path=args.out_mask_yaml,
            output_waypoints_path=args.out_wp_yaml,
            corridor_width=args.corridor_width
        )
    elif args.type == 't_maze':
        generate_t_maze_keepout(
            map_yaml_path=args.map_yaml,
            output_mask_yaml_path=args.out_mask_yaml,
            corridor_width=args.corridor_width
        )


if __name__ == '__main__':
    main()
