"""simrobot.py - fake rover for sim mode: follows a path, senses obstacles with ray casts, and slows/stops
with the same distance ramp as the V5 Brain's avoid_core.h (stop 0.30 m, slow 1.00 m)."""
from __future__ import annotations

import math
from typing import List, Optional, Tuple

import numpy as np

import navcore as nc

STOP_FRONT, SLOW_FRONT = 0.30, 1.00


def ramp(d: float, stop: float = STOP_FRONT, slow: float = SLOW_FRONT) -> float:
    return 0.0 if d <= stop else 1.0 if d >= slow else (d - stop) / (slow - stop)


class SimRobot:
    def __init__(self, grid: nc.Grid, robot: nc.Robot, start=(1.0, 1.0, 0.0)):
        self.g, self.robot = grid, robot
        self.x, self.y, self.th = start
        self.path: List[Tuple[float, float]] = []
        self.status = "IDLE"          # IDLE | MOVING | ARRIVED | BLOCKED | ESTOP
        self.discs: List[Tuple[float, float, float]] = []      # hidden obstacles the planner does not know about
        self.extra = np.zeros(grid.data.shape, bool)           # obstacles the robot has seen (live costmap)
        self.front = 2.0
        self.new_obstacle_seen = False
        self.vmax, self.wmax = 0.40, 1.0
        self.vx = self.wz = 0.0

    # ---- sensing ----
    def _hit(self, x: float, y: float) -> bool:
        r, c = self.g.to_cell(x, y)
        if not self.g.inside(r, c) or self.g.data[r, c] == nc.OCC:
            return True
        return any((x - ox) ** 2 + (y - oy) ** 2 <= orad ** 2 for ox, oy, orad in self.discs)

    def ray(self, ang: float, max_r: float = 2.0) -> Tuple[float, Optional[Tuple[float, float]]]:
        a = self.th + ang
        d = 0.0
        while d < max_r:
            d += 0.02
            px, py = self.x + d * math.cos(a), self.y + d * math.sin(a)
            if self._hit(px, py):
                return max(d - self.robot.length / 2, 0.0), (px, py)
        return max_r, None

    def sense(self):
        self.front, _ = self.ray(0.0)
        for deg in range(-40, 41, 10):
            d, pt = self.ray(math.radians(deg), 1.5)
            if pt is not None and d < 1.2:
                r, c = self.g.to_cell(*pt)
                if self.g.inside(r, c) and self.g.data[r, c] != nc.OCC and not self.extra[r, c]:
                    self.extra[max(r - 1, 0):r + 2, max(c - 1, 0):c + 2] = True
                    self.new_obstacle_seen = True

    # ---- control ----
    def set_path(self, path):
        self.path = list(path)
        self.status = "MOVING" if len(path) > 1 else "ARRIVED"

    def stop(self, status="IDLE"):
        self.path = []; self.status = status; self.vx = self.wz = 0.0

    def step(self, dt: float):
        self.sense()
        if self.status != "MOVING" or not self.path:
            self.vx = self.wz = 0.0
            return
        gx, gy = self.path[-1]
        dist_goal = math.hypot(gx - self.x, gy - self.y)
        if dist_goal < 0.12:
            self.stop("ARRIVED"); return
        # pure pursuit: nearest path index, then a point 0.4 m ahead
        i = min(range(len(self.path)), key=lambda k: (self.path[k][0] - self.x) ** 2 + (self.path[k][1] - self.y) ** 2)
        j = i
        while j < len(self.path) - 1 and math.hypot(self.path[j][0] - self.x, self.path[j][1] - self.y) < 0.4:
            j += 1
        tx, ty = self.path[j]
        err = math.atan2(math.sin(math.atan2(ty - self.y, tx - self.x) - self.th), math.cos(math.atan2(ty - self.y, tx - self.x) - self.th))
        wz = max(-self.wmax, min(self.wmax, 2.0 * err))
        vx = 0.0 if abs(err) > 0.6 else min(self.vmax, 0.6 * dist_goal + 0.05) * math.cos(err)
        f = ramp(self.front)                       # same governor as the Brain
        vx *= f
        if f == 0.0 and abs(err) < 0.6:
            self.vx, self.wz = 0.0, 0.0
            self.status = "BLOCKED"
            return
        self.vx, self.wz = vx, wz
        self.th += wz * dt
        self.x += vx * math.cos(self.th) * dt
        self.y += vx * math.sin(self.th) * dt
