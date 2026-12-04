"""navcore.py - occupancy grid, inflation, safe waypoint validation and A* preview paths.

Pure numpy (no ROS). Used by the web UI in both modes: the simulator drives with it, and on the real rover
it validates every click and draws the planned path before Nav2 gets the goal.
Grid convention follows ROS map_server: row 0 is the BOTTOM of the map, origin = world (x, y) of cell (0, 0)'s corner.
Cell values: 0 free, 100 occupied, -1 unknown. Unknown space is treated as blocked.
"""
from __future__ import annotations

import heapq
import math
import os
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np

FREE, OCC, UNK = 0, 100, -1


@dataclass
class Robot:
    """Footprint used for planning (m). Defaults match the prototype: about 0.61 m long, 0.54 m wide."""
    length: float = 0.62
    width: float = 0.56
    margin: float = 0.10           # extra safety gap on top of the circumscribed radius

    @property
    def radius(self) -> float:     # circumscribed circle; simple and conservative for a skid-steer that turns in place
        return math.hypot(self.length / 2, self.width / 2)

    @property
    def inflate_m(self) -> float:
        return self.radius + self.margin


@dataclass
class Grid:
    data: np.ndarray               # int8 H x W
    res: float                     # m per cell
    origin: Tuple[float, float] = (0.0, 0.0)
    keepouts: List[Tuple[float, float, float, float]] = field(default_factory=list)   # (x0, y0, x1, y1) world rects

    @property
    def h(self) -> int: return self.data.shape[0]
    @property
    def w(self) -> int: return self.data.shape[1]

    def to_cell(self, x: float, y: float) -> Tuple[int, int]:           # (row, col)
        return int(math.floor((y - self.origin[1]) / self.res)), int(math.floor((x - self.origin[0]) / self.res))

    def to_world(self, r: int, c: int) -> Tuple[float, float]:           # cell centre
        return self.origin[0] + (c + 0.5) * self.res, self.origin[1] + (r + 0.5) * self.res

    def inside(self, r: int, c: int) -> bool:
        return 0 <= r < self.h and 0 <= c < self.w

    # ---- loading / saving (PGM + YAML as written by nav2 map_saver) ----
    @staticmethod
    def load(yaml_path: str) -> "Grid":
        import yaml
        from PIL import Image
        meta = yaml.safe_load(open(yaml_path))
        img = Image.open(os.path.join(os.path.dirname(yaml_path), meta["image"])).convert("L")
        px = np.array(img, dtype=np.float32)[::-1]                       # flip so row 0 = bottom
        occ_t, free_t = meta.get("occupied_thresh", 0.65), meta.get("free_thresh", 0.25)
        p = (255.0 - px) / 255.0 if not meta.get("negate", 0) else px / 255.0
        d = np.full(px.shape, UNK, np.int8)
        d[p > occ_t] = OCC
        d[p < free_t] = FREE
        return Grid(d, float(meta["resolution"]), (float(meta["origin"][0]), float(meta["origin"][1])))

    def save(self, base: str, name: str = "lab") -> str:
        from PIL import Image
        os.makedirs(base, exist_ok=True)
        px = np.where(self.data == OCC, 0, np.where(self.data == FREE, 254, 205)).astype(np.uint8)[::-1]
        Image.fromarray(px).save(os.path.join(base, name + ".pgm"))
        y = os.path.join(base, name + ".yaml")
        with open(y, "w") as f:
            f.write("image: %s.pgm\nmode: trinary\nresolution: %s\norigin: [%s, %s, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n"
                    % (name, self.res, self.origin[0], self.origin[1]))
        return y

    @staticmethod
    def from_floor_plan(png_path: str, res: float, dark_is_wall: bool = True) -> "Grid":
        """Hand-drawn floor plan: dark pixels = walls/furniture, light = free. res = metres per pixel."""
        from PIL import Image
        px = np.array(Image.open(png_path).convert("L"), dtype=np.uint8)[::-1]
        wall = px < 128 if dark_is_wall else px > 128
        return Grid(np.where(wall, OCC, FREE).astype(np.int8), res)

    # ---- clearance and inflation ----
    def clearance(self, max_m: float, extra: Optional[np.ndarray] = None) -> np.ndarray:
        """Distance (m) from each cell to the nearest occupied/keep-out/extra cell, capped at max_m."""
        occ = (self.data == OCC)
        if extra is not None:
            occ = occ | extra
        for x0, y0, x1, y1 in self.keepouts:
            r0, c0 = self.to_cell(min(x0, x1), min(y0, y1)); r1, c1 = self.to_cell(max(x0, x1), max(y0, y1))
            occ[max(r0, 0):max(r1 + 1, 0), max(c0, 0):max(c1 + 1, 0)] = True
        R = int(math.ceil(max_m / self.res))
        dist = np.full(self.data.shape, max_m, np.float32)
        H, W = occ.shape
        offs = sorted(((dr, dc, math.hypot(dr, dc) * self.res) for dr in range(-R, R + 1) for dc in range(-R, R + 1)
                       if math.hypot(dr, dc) * self.res <= max_m), key=lambda t: t[2])
        for dr, dc, d in offs:
            src = occ[max(0, -dr):H - max(0, dr), max(0, -dc):W - max(0, dc)]
            dst = dist[max(0, dr):H - max(0, -dr), max(0, dc):W - max(0, -dc)]
            np.minimum(dst, np.where(src, np.float32(d), np.float32(max_m)), out=dst)
        return dist

    def blocked(self, robot: Robot, extra: Optional[np.ndarray] = None) -> Tuple[np.ndarray, np.ndarray]:
        """(hard-blocked mask, clearance array). Hard = within the inflation radius of an obstacle, unknown, or extra."""
        clr = self.clearance(max(robot.inflate_m * 2.0, 0.6), extra)
        hard = (clr < robot.inflate_m) | (self.data == UNK)
        return hard, clr


@dataclass
class PlanResult:
    ok: bool
    reason: str = ""
    path: List[Tuple[float, float]] = field(default_factory=list)
    length: float = 0.0
    min_clearance: float = 0.0


def validate_point(g: Grid, robot: Robot, x: float, y: float, extra: Optional[np.ndarray] = None) -> Tuple[bool, str]:
    r, c = g.to_cell(x, y)
    if not g.inside(r, c):
        return False, "outside the map"
    if g.data[r, c] == UNK:
        return False, "unknown space (not scanned yet)"
    if g.data[r, c] == OCC:
        return False, "inside a wall or furniture"
    hard, clr = g.blocked(robot, extra)
    for x0, y0, x1, y1 in g.keepouts:
        if min(x0, x1) <= x <= max(x0, x1) and min(y0, y1) <= y <= max(y0, y1):
            return False, "inside a keep-out zone"
    if hard[r, c]:
        return False, "too close to an obstacle (needs %.2f m clearance, has %.2f m)" % (robot.inflate_m, clr[r, c])
    return True, ""


_N8 = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]


def _line_free(hard: np.ndarray, a: Tuple[int, int], b: Tuple[int, int]) -> bool:
    n = max(abs(b[0] - a[0]), abs(b[1] - a[1]), 1)
    for i in range(n + 1):
        r = a[0] + round((b[0] - a[0]) * i / n); c = a[1] + round((b[1] - a[1]) * i / n)
        if hard[r, c]:
            return False
    return True


def plan(g: Grid, robot: Robot, start: Tuple[float, float], goal: Tuple[float, float],
         extra: Optional[np.ndarray] = None, spacing: float = 0.10) -> PlanResult:
    """A* on the inflated grid with a soft cost that prefers staying away from walls."""
    ok, why = validate_point(g, robot, goal[0], goal[1], extra)
    if not ok:
        return PlanResult(False, "goal refused: " + why)
    hard, clr = g.blocked(robot, extra)
    s = g.to_cell(*start); t = g.to_cell(*goal)
    if not g.inside(*s):
        return PlanResult(False, "robot is outside the map")
    if hard[s]:                        # robot may start inside the margin; free its immediate surroundings
        hard = hard.copy(); r0, c0 = s
        hard[max(0, r0 - 3):r0 + 4, max(0, c0 - 3):c0 + 4] &= (g.data[max(0, r0 - 3):r0 + 4, max(0, c0 - 3):c0 + 4] != OCC)
    soft = np.clip((robot.inflate_m * 2.0 - clr) / robot.inflate_m, 0, 1) * 3.0   # extra cost near walls
    H, W = hard.shape
    best = {s: 0.0}; prev = {}
    pq = [(0.0, s)]
    h = lambda p: math.hypot(p[0] - t[0], p[1] - t[1])
    while pq:
        f, u = heapq.heappop(pq)
        if u == t:
            break
        gu = best[u]
        if f - h(u) > gu + 1e-9:
            continue
        for dr, dc, w in _N8:
            v = (u[0] + dr, u[1] + dc)
            if not (0 <= v[0] < H and 0 <= v[1] < W) or hard[v]:
                continue
            if dr and dc and (hard[u[0] + dr, u[1]] or hard[u[0], u[1] + dc]):
                continue                 # no cutting corners
            gv = gu + w * (1.0 + soft[v])
            if gv < best.get(v, 1e18):
                best[v] = gv; prev[v] = u
                heapq.heappush(pq, (gv + h(v), v))
    if t not in best:
        return PlanResult(False, "no safe path (blocked by walls, keep-out zones or tight gaps narrower than the robot plus margin)")
    cells = [t]
    while cells[-1] != s:
        cells.append(prev[cells[-1]])
    cells.reverse()
    # line-of-sight shortcuts, then resample
    keep = [cells[0]]; i = 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1 and not _line_free(hard, cells[i], cells[j]):
            j -= 1
        keep.append(cells[j]); i = j
    pts = [g.to_world(*c) for c in keep]
    pts[0] = start; pts[-1] = goal
    out = [pts[0]]
    for a, b in zip(pts, pts[1:]):
        d = math.hypot(b[0] - a[0], b[1] - a[1]); n = max(int(d / spacing), 1)
        out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(out, out[1:]))
    mc = min(float(clr[g.to_cell(x, y)]) for x, y in out if g.inside(*g.to_cell(x, y)))
    return PlanResult(True, "", out, length, mc)


def demo_lab(res: float = 0.05) -> Grid:
    """A made-up 10 m x 7 m robotics lab for sim mode: outer walls, two benches, a pillar, a partition with a doorway."""
    W, H = int(10 / res), int(7 / res)
    d = np.full((H, W), FREE, np.int8)
    t = int(0.15 / res)
    d[:t, :] = OCC; d[-t:, :] = OCC; d[:, :t] = OCC; d[:, -t:] = OCC
    def box(x0, y0, x1, y1): d[int(y0 / res):int(y1 / res), int(x0 / res):int(x1 / res)] = OCC
    box(1.5, 1.2, 4.5, 2.0)         # bench 1
    box(5.5, 1.2, 8.5, 2.0)         # bench 2
    box(4.8, 4.0, 5.2, 4.4)         # pillar
    box(0.15, 3.2, 3.2, 3.4)        # partition wall with a 1.4 m doorway at x 3.2 - 4.6
    box(4.6, 3.2, 7.0, 3.4)
    box(8.0, 4.5, 9.8, 6.8)         # storage cage
    return Grid(d, res)
