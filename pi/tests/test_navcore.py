import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "webui"))
import navcore as n  # noqa: E402


def test_inflation_blocks_cells_near_walls():
    g = n.demo_lab()
    r = n.Robot()
    # 0.3 m from the outer wall is inside the inflation radius (about 0.42 + 0.10 m): refused
    ok, why = n.validate_point(g, r, 0.45, 3.0)
    assert not ok and "too close" in why
    ok, _ = n.validate_point(g, r, 2.5, 5.5)            # open floor
    assert ok


def test_goal_in_wall_unknown_outside_keepout_refused():
    g = n.demo_lab(); r = n.Robot()
    assert n.validate_point(g, r, 3.0, 1.6)[1] == "inside a wall or furniture"
    assert n.validate_point(g, r, -1.0, 1.0)[1] == "outside the map"
    g2 = n.Grid(g.data.copy(), g.res); g2.data[100:140, 100:140] = n.UNK
    assert n.validate_point(g2, r, 6.0, 5.5)[1].startswith("unknown space")
    g.keepouts.append((6.0, 5.0, 7.5, 6.5))
    assert n.validate_point(g, r, 6.5, 5.5)[1] == "inside a keep-out zone"


def _wall_with_gap(gap_m):
    res = 0.05
    d = np.zeros((int(4 / res), int(8 / res)), np.int8)
    d[:3, :] = n.OCC; d[-3:, :] = n.OCC; d[:, :3] = n.OCC; d[:, -3:] = n.OCC
    mid = int(4.0 / res); lo = int((2.0 - gap_m / 2) / res); hi = int((2.0 + gap_m / 2) / res)
    d[:lo, mid - 2:mid + 2] = n.OCC; d[hi:, mid - 2:mid + 2] = n.OCC
    return n.Grid(d, res)


def test_planner_will_not_squeeze_through_a_gap_narrower_than_the_robot():
    r = n.Robot()                                   # inflate_m about 0.52 m, so it needs a gap of about 1.04 m
    tight = n.plan(_wall_with_gap(0.80), r, (1.5, 2.0), (6.5, 2.0))
    assert not tight.ok and "no safe path" in tight.reason
    wide = n.plan(_wall_with_gap(1.40), r, (1.5, 2.0), (6.5, 2.0))
    assert wide.ok and wide.min_clearance >= r.inflate_m - 0.06


def test_path_around_obstacles_respects_clearance():
    g = n.demo_lab(); r = n.Robot()
    p = n.plan(g, r, (0.9, 0.9), (9.0, 3.0))
    assert p.ok, p.reason
    assert p.min_clearance >= r.inflate_m - 0.06
    assert p.length >= math.hypot(8.1, 2.1) - 0.1
    # every path point is on free, non-blocked cells
    hard, _ = g.blocked(r)
    for x, y in p.path:
        assert not hard[g.to_cell(x, y)]


def test_keepout_zone_forces_detour_or_refusal():
    g = n.demo_lab(); r = n.Robot()
    direct = n.plan(g, r, (0.9, 0.9), (9.0, 3.0))
    g.keepouts.append((4.5, 0.2, 5.4, 1.1))
    around = n.plan(g, r, (0.9, 0.9), (9.0, 3.0))
    assert around.ok and around.length >= direct.length - 1e-6
    for x, y in around.path:
        assert not (4.5 <= x <= 5.4 and 0.2 <= y <= 1.1)


def test_save_load_roundtrip_and_floor_plan(tmp_path):
    g = n.demo_lab()
    y = g.save(str(tmp_path), "lab")
    g2 = n.Grid.load(y)
    assert g2.data.shape == g.data.shape and g2.res == g.res
    assert (g2.data == n.OCC).sum() == (g.data == n.OCC).sum()
    from PIL import Image
    img = np.full((40, 60), 255, np.uint8); img[:, 0] = 0; img[0, :] = 0
    Image.fromarray(img).save(tmp_path / "plan.png")
    fp = n.Grid.from_floor_plan(str(tmp_path / "plan.png"), 0.1)
    assert fp.data.shape == (40, 60) and (fp.data == n.OCC).sum() == 40 + 60 - 1
