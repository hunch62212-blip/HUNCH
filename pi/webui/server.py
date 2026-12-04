#!/usr/bin/env python3
"""server.py - lab map + waypoint web UI for the rover (aiohttp, no cloud).

  python3 pi/webui/server.py --backend sim                 # test on the Mac: fake lab, fake rover
  python3 pi/webui/server.py --backend ros --map ~/maps/lab.yaml   # on the Pi with Nav2 running (UNTESTED on hardware)

Safety rules enforced here (the Brain's distance governor and E-stop still sit underneath):
  * a waypoint is refused if it is outside the map, in unknown space, in a wall, in a keep-out zone, or closer to
    an obstacle than the robot radius + margin;
  * the path preview is computed before Go; no path means no motion;
  * E-STOP always works, in every state.
"""
import argparse
import asyncio
import io
import json
import math
import os
import sys

import numpy as np
from aiohttp import web

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import navcore as nc  # noqa: E402
from simrobot import SimRobot  # noqa: E402

DATA = os.path.join(HERE, "data")


def _load(name, default):
    try:
        return json.load(open(os.path.join(DATA, name)))
    except (OSError, ValueError):
        return default


def _save(name, obj):
    os.makedirs(DATA, exist_ok=True)
    json.dump(obj, open(os.path.join(DATA, name), "w"), indent=1)


class App:
    def __init__(self, backend: str, map_yaml: str = ""):
        self.backend = backend
        self.robot_cfg = nc.Robot()
        self.grid = nc.Grid.load(map_yaml) if map_yaml else nc.demo_lab()
        self.grid.keepouts = [tuple(z) for z in _load("zones.json", [])]
        self.places = _load("places.json", {"whiteboard": [1.2, 5.8, 3.14], "doorway": [3.9, 4.3, 0.0], "storage": [7.0, 5.8, 0.0]} if not map_yaml else {})
        self.sim = SimRobot(self.grid, self.robot_cfg, start=(1.0, 1.0, 0.0)) if backend == "sim" else None
        self.ros = None
        if backend == "ros":
            from ros_backend import RosBackend
            self.ros = RosBackend()
        self.queue = []              # list of [x, y, th, name]
        self.goal = None
        self.message = "Click the map to choose a waypoint."
        self.estopped = False
        self.last_replan = 0.0
        self.t = 0.0

    # ---- state ----
    def pose(self):
        if self.sim:
            return self.sim.x, self.sim.y, self.sim.th
        return self.ros.pose()

    def state(self):
        x, y, th = self.pose()
        s = self.sim
        return {"pose": [x, y, th], "status": "ESTOP" if self.estopped else (s.status if s else self.ros.status()),
                "path": s.path[::3] if s else self.ros.path(), "goal": self.goal, "queue": self.queue, "msg": self.message,
                "front": round(s.front, 2) if s else None, "places": self.places,
                "obstacles": [[ox, oy, r] for ox, oy, r in s.discs] if s else [], "zones": self.grid.keepouts}

    def extra(self):
        return self.sim.extra if self.sim else None

    # ---- actions ----
    def plan_to(self, x, y):
        px, py, _ = self.pose()
        return nc.plan(self.grid, self.robot_cfg, (px, py), (x, y), self.extra())

    def go(self, x, y, th, name=""):
        if self.estopped:
            self.message = "E-STOP is latched. Press Clear E-STOP first."; return False
        res = self.plan_to(x, y)
        if not res.ok:
            self.message = res.reason; return False
        self.goal = [x, y, th, name]
        self.message = "Going to %s: %.1f m path, %.2f m closest clearance." % (name or "waypoint", res.length, res.min_clearance)
        if self.sim:
            self.sim.set_path(res.path)
        else:
            self.ros.go(x, y, th)
        return True

    def stop(self, estop=False):
        self.queue = [] if estop else self.queue
        self.goal = None
        if self.sim:
            self.sim.stop("ESTOP" if estop else "IDLE")
        elif self.ros:
            self.ros.cancel(estop)
        if estop:
            self.estopped = True; self.message = "E-STOP: stopped. The Brain brakes; clear it with controller Y, then the button here."
        else:
            self.message = "Stopped."

    def tick(self, dt):
        self.t += dt
        if not self.sim:
            return
        s = self.sim
        s.step(dt)
        if s.status == "MOVING" and s.new_obstacle_seen and self.goal and self.t - self.last_replan > 0.5:
            s.new_obstacle_seen = False; self.last_replan = self.t
            res = self.plan_to(self.goal[0], self.goal[1])
            if res.ok:
                s.path = res.path; self.message = "Obstacle seen: replanned (%.1f m)." % res.length
            else:
                s.stop("BLOCKED"); self.message = "Obstacle blocks the way and there is no other safe route. Stopped."
        if s.status == "BLOCKED" and self.goal and self.t - self.last_replan > 1.0:
            self.last_replan = self.t
            res = self.plan_to(self.goal[0], self.goal[1])
            if res.ok:
                s.set_path(res.path); self.message = "Rerouted around the obstacle."
        if s.status == "ARRIVED" and self.goal:
            self.message = "Arrived at %s." % (self.goal[3] or "waypoint"); self.goal = None
            if self.queue:
                nx = self.queue.pop(0); self.go(*nx)


# ---- HTTP ----
def build(app: App) -> web.Application:
    routes = web.RouteTableDef()

    @routes.get("/")
    async def index(_):
        return web.FileResponse(os.path.join(HERE, "static", "index.html"))

    @routes.get("/api/map.png")
    async def map_png(_):
        from PIL import Image
        d = app.grid.data
        px = np.where(d == nc.OCC, 20, np.where(d == nc.FREE, 245, 150)).astype(np.uint8)[::-1]
        b = io.BytesIO(); Image.fromarray(px).save(b, "PNG")
        return web.Response(body=b.getvalue(), content_type="image/png")

    @routes.get("/api/meta")
    async def meta(_):
        g = app.grid
        return web.json_response({"w": g.w, "h": g.h, "res": g.res, "origin": g.origin, "backend": app.backend,
                                  "radius": app.robot_cfg.inflate_m, "state": app.state()})

    @routes.get("/api/costmap.png")
    async def costmap(_):
        from PIL import Image
        hard, _clr = app.grid.blocked(app.robot_cfg, app.extra())
        px = np.zeros(hard.shape + (4,), np.uint8)
        px[hard] = (220, 60, 60, 90)
        b = io.BytesIO(); Image.fromarray(px[::-1], "RGBA").save(b, "PNG")
        return web.Response(body=b.getvalue(), content_type="image/png")

    @routes.post("/api/plan")
    async def plan(req):
        j = await req.json()
        res = app.plan_to(j["x"], j["y"])
        return web.json_response({"ok": res.ok, "reason": res.reason, "path": res.path[::3], "length": res.length, "clearance": res.min_clearance})

    @routes.post("/api/goto")
    async def goto(req):
        j = await req.json()
        ok = app.go(j["x"], j["y"], j.get("th", 0.0), j.get("name", ""))
        return web.json_response({"ok": ok, "msg": app.message})

    @routes.post("/api/queue")
    async def queue(req):
        j = await req.json()
        ok, why = nc.validate_point(app.grid, app.robot_cfg, j["x"], j["y"], app.extra())
        if not ok:
            app.message = "Not queued: " + why
            return web.json_response({"ok": False, "msg": app.message})
        app.queue.append([j["x"], j["y"], j.get("th", 0.0), j.get("name", "")])
        if app.goal is None and (not app.sim or app.sim.status in ("IDLE", "ARRIVED")):
            app.go(*app.queue.pop(0))
        return web.json_response({"ok": True, "msg": app.message})

    @routes.post("/api/clear_queue")
    async def clear_queue(_):
        app.queue = []; app.message = "Queue cleared."
        return web.json_response({"ok": True})

    @routes.post("/api/stop")
    async def stop(_):
        app.stop(False); return web.json_response({"ok": True})

    @routes.post("/api/estop")
    async def estop(_):
        app.stop(True); return web.json_response({"ok": True})

    @routes.post("/api/clear_estop")
    async def clear_estop(_):
        app.estopped = False
        if app.sim: app.sim.status = "IDLE"
        app.message = "E-STOP cleared. Choose a waypoint."
        return web.json_response({"ok": True})

    @routes.post("/api/place")
    async def place(req):
        j = await req.json()
        ok, why = nc.validate_point(app.grid, app.robot_cfg, j["x"], j["y"])
        if not ok:
            return web.json_response({"ok": False, "msg": "Cannot save: " + why})
        app.places[j["name"]] = [j["x"], j["y"], j.get("th", 0.0)]; _save("places.json", app.places)
        return web.json_response({"ok": True})

    @routes.post("/api/place_delete")
    async def place_delete(req):
        j = await req.json(); app.places.pop(j["name"], None); _save("places.json", app.places)
        return web.json_response({"ok": True})

    @routes.post("/api/zone")
    async def zone(req):
        j = await req.json()
        if j.get("clear"):
            app.grid.keepouts = []
        else:
            app.grid.keepouts.append((j["x0"], j["y0"], j["x1"], j["y1"]))
        _save("zones.json", app.grid.keepouts)
        return web.json_response({"ok": True})

    @routes.post("/api/sim/obstacle")
    async def sim_obstacle(req):
        if not app.sim:
            return web.json_response({"ok": False})
        j = await req.json()
        app.sim.discs.append((j["x"], j["y"], 0.18)); app.message = "Hidden obstacle added: the rover will find it with its sensors."
        return web.json_response({"ok": True})

    @routes.post("/api/sim/clear_obstacles")
    async def sim_clear(_):
        if app.sim:
            app.sim.discs = []; app.sim.extra[:] = False
        return web.json_response({"ok": True})

    @routes.post("/api/import_plan")
    async def import_plan(req):
        """multipart: file (PNG floor plan, dark = wall) and res (metres per pixel)."""
        form = await req.post()
        res = float(form["res"])
        os.makedirs(DATA, exist_ok=True)
        p = os.path.join(DATA, "floorplan_upload.png")
        open(p, "wb").write(form["file"].file.read())
        app.grid = nc.Grid.from_floor_plan(p, res)
        if app.sim:
            app.sim.g = app.grid; app.sim.extra = np.zeros(app.grid.data.shape, bool)
        app.message = "Floor plan imported (%d x %d cells). Replace it with a scan once you have driven the lab." % (app.grid.w, app.grid.h)
        return web.json_response({"ok": True})

    @routes.get("/ws")
    async def ws(req):
        s = web.WebSocketResponse(); await s.prepare(req)
        try:
            while not s.closed:
                await s.send_json(app.state()); await asyncio.sleep(0.1)
        except (ConnectionResetError, asyncio.CancelledError):
            pass
        return s

    async def loop(_):
        async def run():
            while True:
                app.tick(0.05); await asyncio.sleep(0.05)
        task = asyncio.create_task(run()); yield; task.cancel()

    a = web.Application(client_max_size=20 * 1024 * 1024)
    a.add_routes(routes); a.cleanup_ctx.append(loop)
    return a


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", choices=["sim", "ros"], default="sim")
    ap.add_argument("--map", default="", help="map yaml (nav2 map_saver output); sim uses a demo lab if omitted")
    ap.add_argument("--host", default="0.0.0.0"); ap.add_argument("--port", type=int, default=8080)
    a = ap.parse_args()
    web.run_app(build(App(a.backend, a.map)), host=a.host, port=a.port)


if __name__ == "__main__":
    main()
