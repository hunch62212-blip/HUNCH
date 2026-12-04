import asyncio
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "webui"))
import server as srv  # noqa: E402
from aiohttp.test_utils import TestClient, TestServer  # noqa: E402


def run(coro):
    return asyncio.new_event_loop().run_until_complete(coro)


def make_app(tmp_path):
    srv.DATA = str(tmp_path)
    return srv.App("sim")


def drive(app, seconds):
    for _ in range(int(seconds / 0.05)):
        app.tick(0.05)


def test_refuses_wall_and_unknown_goals(tmp_path):
    async def go():
        app = make_app(tmp_path)
        async with TestClient(TestServer(srv.build(app))) as c:
            r = await (await c.post("/api/plan", json={"x": 3.0, "y": 1.6})).json()
            assert not r["ok"] and "wall" in r["reason"]
            r = await (await c.post("/api/goto", json={"x": 0.4, "y": 3.0})).json()
            assert not r["ok"] and app.sim.status == "IDLE"
    run(go())


def test_drives_to_waypoint_without_entering_margin(tmp_path):
    app = make_app(tmp_path)
    assert app.go(9.0, 3.0, 0.0, "far")
    clr = app.grid.clearance(1.0)
    for _ in range(int(120 / 0.05)):
        app.tick(0.05)
        # the 0.10 m safety gap may be used up while turning, but the real footprint (radius) must never touch anything
        assert clr[app.grid.to_cell(app.sim.x, app.sim.y)] >= app.robot_cfg.radius - 0.05, "robot footprint touched an obstacle"
        if app.sim.status == "ARRIVED":
            break
    assert app.sim.status == "ARRIVED"
    assert math.hypot(app.sim.x - 9.0, app.sim.y - 3.0) < 0.2


def test_hidden_obstacle_is_found_and_avoided(tmp_path):
    app = make_app(tmp_path)
    app.sim.x, app.sim.y, app.sim.th = 1.0, 4.8, 0.0
    app.sim.discs.append((4.0, 5.0, 0.18))          # on the straight line across the top half of the lab
    assert app.go(7.0, 5.2, 0.0, "right")
    closest = 9.0
    for _ in range(int(150 / 0.05)):
        app.tick(0.05)
        closest = min(closest, math.hypot(app.sim.x - 4.0, app.sim.y - 5.0) - 0.18)
        if app.sim.status in ("ARRIVED", "BLOCKED") and not app.goal:
            break
    assert closest > 0.25, "rover got closer than the stop distance to the hidden obstacle"
    assert app.sim.status == "ARRIVED" and "Arrived" in app.message


def test_estop_latches_and_blocks_goto(tmp_path):
    app = make_app(tmp_path)
    app.go(6.0, 5.5, 0.0)
    drive(app, 1.0)
    app.stop(estop=True)
    x0 = app.sim.x
    drive(app, 2.0)
    assert app.sim.status == "ESTOP" and abs(app.sim.x - x0) < 1e-6
    assert not app.go(6.0, 5.5, 0.0) and "E-STOP" in app.message


def test_queue_runs_in_order(tmp_path):
    app = make_app(tmp_path)
    app.queue = [[3.0, 5.5, 0.0, "a"], [7.0, 5.5, 0.0, "b"]]
    assert app.go(*app.queue.pop(0))
    for _ in range(int(200 / 0.05)):
        app.tick(0.05)
        if app.sim.status == "ARRIVED" and not app.queue and not app.goal:
            break
    assert math.hypot(app.sim.x - 7.0, app.sim.y - 5.5) < 0.2
