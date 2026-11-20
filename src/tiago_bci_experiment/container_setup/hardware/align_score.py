#!/usr/bin/env python3
"""align_score.py -- how well a laser scan agrees with the saved map at a given
pose, robust to clutter that is not in the map (2026-11-19).

The old score (share of laser hits within 10 / 25 cm of a mapped wall) drops
whenever new furniture, a desk or people stand near the maze, which changes
daily outside the roped area: at START it read 34-45% with the robot correctly
placed, close to the guard's stop limit.

This score sorts every beam:
  match : the beam's endpoint lies within MATCH (0.10 / 0.25 m) of a mapped wall
          (as the old score; robust to walls hit at a shallow angle)
  short : not a match, and the measured range is SHORTER than the range at which
          a ray cast through the map first meets a wall -> something in front of
          the wall that the map doesn't have (clutter, people). Consistent with a
          correct pose, so it is left out of the score.
  long  : measured range clearly LONGER than expected -> the beam passed where
          the map has a wall. A correctly placed robot cannot see through a wall,
          so this is evidence of a pose error.
  score = match / (match + long)
Beams whose expected ray leaves the map / exceeds max range without a wall are
ignored (no information).
"""
import math

import numpy as np

TOL = 0.15          # m, |measured - expected| counted as a match
STEP = 0.025        # m, ray-cast step (half a 0.05 m map cell)


class MapScorer:
    def __init__(self, occ, resolution, origin_xy, max_range=10.0):
        """occ: bool array (rows top->bottom as in the map image), True = wall."""
        from scipy.ndimage import distance_transform_edt
        self.occ = occ
        self.dist = distance_transform_edt(~occ) * float(resolution)
        self.res = float(resolution)
        self.ox, self.oy = float(origin_xy[0]), float(origin_xy[1])
        self.H, self.W = occ.shape
        self.max_range = max_range
        self.steps = np.arange(STEP, max_range + STEP, STEP)

    @classmethod
    def from_grid_msg(cls, msg, max_range=10.0):
        i = msg.info
        grid = np.array(msg.data, dtype=np.int16).reshape(i.height, i.width)   # rows bottom->top
        occ = (grid >= 65)[::-1, :]                                             # to image order
        return cls(occ, i.resolution, (i.origin.position.x, i.origin.position.y), max_range)

    def expected_ranges(self, lx, ly, angles):
        """Ray-cast from laser position (map frame) along absolute angles."""
        ca, sa = np.cos(angles)[:, None], np.sin(angles)[:, None]
        xs = lx + ca * self.steps[None, :]
        ys = ly + sa * self.steps[None, :]
        cols = ((xs - self.ox) / self.res).astype(np.int64)
        rows = self.H - 1 - ((ys - self.oy) / self.res).astype(np.int64)
        inside = (cols >= 0) & (cols < self.W) & (rows >= 0) & (rows < self.H)
        hit = np.zeros(xs.shape, bool)
        hit[inside] = self.occ[rows[inside], cols[inside]]
        first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
        exp = np.where(first >= 0, self.steps[np.maximum(first, 0)], np.nan)
        return exp

    def endpoint_dist(self, px, py):
        cols = ((px - self.ox) / self.res).astype(np.int64)
        rows = self.H - 1 - ((py - self.oy) / self.res).astype(np.int64)
        inside = (cols >= 0) & (cols < self.W) & (rows >= 0) & (rows < self.H)
        d = np.full(len(px), 9.9)
        d[inside] = self.dist[rows[inside], cols[inside]]
        return d

    def score(self, lx, ly, lyaw, ranges, angle_min, angle_inc, range_min=0.05, match=0.10):
        """Returns score (%) = matches / (matches + long beams); short beams
        (clutter in front of a mapped wall) and beams with no wall along the ray
        are left out. Also the old score (all beams) for comparison."""
        r = np.asarray(ranges, dtype=float)
        ang = lyaw + angle_min + angle_inc * np.arange(len(r))
        valid = np.isfinite(r) & (r > max(range_min, 0.18)) & (r < self.max_range)
        m, a = r[valid], ang[valid]
        d = self.endpoint_dist(lx + m * np.cos(a), ly + m * np.sin(a))
        is_match = d < match
        exp = self.expected_ranges(lx, ly, a[~is_match])
        known = np.isfinite(exp)
        short = int(np.sum(known & (m[~is_match] < exp - TOL)))
        long_ = int(np.sum(known & (m[~is_match] > exp + TOL)))
        nm = int(is_match.sum())
        n = nm + long_
        return dict(score=(100.0 * nm / n) if n else float('nan'), match=nm, short=short, long=long_,
                    beams=int(valid.sum()), old=(100.0 * nm / len(m)) if len(m) else float('nan'))


def laser_pose(base_x, base_y, base_yaw, laser_x=0.202, laser_y=0.0):
    c, s = math.cos(base_yaw), math.sin(base_yaw)
    return base_x + c * laser_x - s * laser_y, base_y + s * laser_x + c * laser_y, base_yaw
