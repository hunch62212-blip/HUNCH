# 60_wiring.py - ASM_WIRING: every cable on the real build, swept as pipes along 3D splines.
#   V5 Smart Cables: 4 drive motors + lift motor + 3 distance sensors -> V5 Brain (bundled along the side rails,
#   zip-tied to the rocker arms and the rail trunk), V5 Battery -> Brain, V5 Radio -> Brain,
#   Pi 4 USB-A -> V5 Brain (serial link), Pi 4 USB-A -> EXP Brain, power bank -> Pi USB-C, CSI ribbon camera -> Pi.
# Routes keep clear of the moving rocker/bogie links (cables run outboard of the link planes with slack loops
# at each pivot). SIM mm frame: +X fwd, +Y up, +Z starboard.
import adsk.core
import adsk.fusion
import aegis_cad as A
import vex_lib as V

P = V.CFG
R_SMART = 2.3      # V5 Smart Cable, 4-wire, about 4.6 mm across
R_USB = 2.0
R_PWR = 2.6


def lib_app(nm):
    d = A.design()
    a = d.appearances.itemByName(nm)
    if a is None:
        a = d.appearances.addByCopy(A.app.materialLibraries.itemByName('Fusion Appearance Library').appearances.itemByName(nm), nm)
    return a


def _cr(pts, step=5.0):
    """Centripetal-ish Catmull-Rom samples through pts (uniform parameter, ~step mm apart)."""
    ext = [pts[0]] + list(pts) + [pts[-1]]
    out = [pts[0]]
    for i in range(1, len(ext) - 2):
        p0, p1, p2, p3 = ext[i - 1], ext[i], ext[i + 1], ext[i + 2]
        L = sum((p2[k] - p1[k]) ** 2 for k in range(3)) ** 0.5
        m = max(1, int(L / step))
        for j in range(1, m + 1):
            t = j / m
            t2, t3 = t * t, t * t * t
            out.append(tuple(0.5 * (2 * p1[k] + (-p0[k] + p2[k]) * t + (2 * p0[k] - 5 * p1[k] + 4 * p2[k] - p3[k]) * t2
                                    + (-p0[k] + 3 * p1[k] - 3 * p2[k] + p3[k]) * t3) for k in range(3)))
    return out


def _chain(pts, r):
    s = _cr(pts)
    tb = A.sphere(s[0], r)
    for a, b in zip(s, s[1:]):
        if sum((b[k] - a[k]) ** 2 for k in range(3)) < 0.01:
            continue
        A.union(tb, A.cyl(a, b, r))
        A.union(tb, A.sphere(b, r))
    return tb


def pipe(comp, name, pts, r, appear):
    """Swept pipe along a fitted 3D spline; falls back to a fine cylinder chain if the sweep self-intersects."""
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.name = 'SK_' + name
    oc = adsk.core.ObjectCollection.create()
    for p in pts:
        oc.add(A.V(*p))
    sp = sk.sketchCurves.sketchFittedSplines.add(oc)
    try:
        path = comp.features.createPath(sp, False)
        pi = comp.features.pipeFeatures.createInput(path, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        pi.sectionSize = adsk.core.ValueInput.createByReal(2 * r * A.MM)
        f = comp.features.pipeFeatures.add(pi)
        b = f.bodies.item(0)
        b.name = name
        sk.isVisible = False
    except Exception:
        sk.deleteMe()
        b = A.add_body(comp, name, _chain(pts, r), None, 'cable')
        for bb in comp.bRepBodies:
            if bb.name == name:
                b = bb
    b.appearance = appear
    return b


def ring(p, d, ro, ri, w=2.5):
    """Zip-tie band around axis d (unit, sim) centred on p."""
    n = (d[0] ** 2 + d[1] ** 2 + d[2] ** 2) ** 0.5
    d = (d[0] / n, d[1] / n, d[2] / n)
    a = (p[0] - d[0] * w / 2, p[1] - d[1] * w / 2, p[2] - d[2] * w / 2)
    b = (p[0] + d[0] * w / 2, p[1] + d[1] * w / 2, p[2] + d[2] * w / 2)
    t = A.cyl(a, b, ro)
    A.cut(t, A.cyl((a[0] - d[0], a[1] - d[1], a[2] - d[2]), (b[0] + d[0], b[1] + d[1], b[2] + d[2]), ri))
    # locking head on the outside
    return t


TRUNK = [(95.0, 126.0), (60.0, 126.0), (25.0, 141.0), (-12.7, 145.0), (-45.0, 138.0), (-75.0, 126.0), (-105.0, 126.0)]
LANES = [(0.0, 0.0), (4.8, 0.0), (2.4, 4.2)]
TY = 251.0


def trunk_pts(s, x_from, lane):
    dy, dz = LANES[lane]
    return [(x, TY + dy, s * (zb + dz)) for x, zb in TRUNK if x <= x_from + 0.1]


def trunk_base(x):
    for (x0, z0), (x1, z1) in zip(TRUNK, TRUNK[1:]):
        if x1 <= x <= x0:
            t = (x - x0) / (x1 - x0)
            return z0 + (z1 - z0) * t
    return TRUNK[-1][1]


def tail(s, xp):
    if s < 0:
        return [(-114.0, 255.0, -122.0), (xp + 8.0, 259.0, -121.0), (xp, 262.0, -117.6)]
    return [(-110.0, 255.0, 118.0), (-109.0, 256.0, 60.0), (-112.0, 258.0, 12.0), (xp + 6.0, 260.0, -6.0), (xp, 262.0, -12.4)]


def run(_context: str):
    if not V.doc_ok():
        return
    asm = A.asm('ASM_WIRING')
    V.clear_asm_occurrences(asm)
    blk = lib_app('Plastic - Glossy (Black)')
    gry = lib_app('Plastic - Glossy (Grey)')
    red = lib_app('Plastic - Glossy (Red)')
    wht = lib_app('Plastic - Glossy (White)')
    tie_app = lib_app('Plastic - Matte (Black)')
    n = 0

    _, cs = A.fresh_component(asm, 'BUY_V5_SMART_CABLES')
    ties = None

    def add_tie(tb):
        nonlocal ties
        if ties is None:
            ties = tb
        else:
            A.union(ties, tb)

    for s, sn in ((-1, 'L'), (1, 'R')):
        # Front drive motor: out of the pod top, along the rocker front arm (outboard of the link plane), up past
        # the rocker pivot with a slack loop, into the rail trunk.
        fm = [(152.0, 104.0, s * 182.0), (120.0, 125.0, s * 181.0), (80.0, 147.0, s * 181.0), (45.0, 167.0, s * 181.0),
              (24.0, 196.0, s * 176.0), (26.0, 230.0, s * 158.0)] + trunk_pts(s, 25.0, 1) + tail(s, -150.0)
        pipe(cs, 'SMART_FRONT_MOTOR_' + sn, fm, R_SMART, blk); n += 1
        add_tie(ring((100.0, 136.0, s * 181.0), (-1.0, 0.556, 0.0), R_SMART + 1.4, R_SMART + 0.1))
        add_tie(ring((62.0, 157.0, s * 181.0), (-1.0, 0.556, 0.0), R_SMART + 1.4, R_SMART + 0.1))

        # Rear drive motor: along the bogie rear arm and the rocker hub to the trunk.
        rm = [(-150.0, 112.0, s * 182.0), (-115.0, 143.0, s * 182.0), (-80.0, 165.0, s * 181.0), (-50.0, 181.0, s * 179.0),
              (-34.0, 206.0, s * 172.0), (-40.0, 234.0, s * 152.0)] + trunk_pts(s, -45.0, 2) + tail(s, -175.0)
        pipe(cs, 'SMART_REAR_MOTOR_' + sn, rm, R_SMART, blk); n += 1
        add_tie(ring((-97.0, 156.0, s * 181.5), (1.0, 0.507, 0.0), R_SMART + 1.4, R_SMART + 0.1))

        # Side distance sensor: from its rear Smart Port up onto the trunk.
        ds = [(128.0, 230.0, s * 150.0), (118.0, 246.0, s * 140.0), (100.0, TY, s * 128.0)] + trunk_pts(s, 95.0, 0) + tail(s, -200.0 if s > 0 else -225.0)
        pipe(cs, 'SMART_DIST_SIDE_' + sn, ds, R_SMART, blk); n += 1

        # Trunk zip ties around the 3-cable bundle.
        for x in (52.0, -30.0, -90.0):
            zb = trunk_base(x)
            add_tie(ring((x, TY + 2.4, s * (zb + 1.6)), (1.0, 0.0, 0.0), 7.6, 6.3))

    # Lift motor (port side of the belly lift) -> Brain.
    lm = [(-41.0, 236.0, -108.0), (-62.0, 250.0, -116.0), (-100.0, 254.0, -121.0), (-190.0, 259.0, -120.0), (-200.0, 262.0, -117.6)]
    pipe(cs, 'SMART_LIFT_MOTOR', lm, R_SMART, blk); n += 1
    # Rear distance sensor -> Brain (between the Brain and the battery).
    rs = [(-284.0, 247.0, 6.0), (-272.0, 252.0, 18.0), (-255.0, 256.0, 12.0), (-243.0, 259.0, -4.0), (-240.0, 262.0, -12.4)]
    pipe(cs, 'SMART_DIST_REAR', rs, R_SMART, blk); n += 1
    # V5 Radio -> Brain.
    pipe(cs, 'SMART_RADIO', [(-176.0, 262.0, -6.0), (-182.0, 266.0, -10.0), (-188.0, 262.0, -12.4)], R_SMART, blk); n += 1
    if ties is not None:
        A.add_body(cs, 'ZIP_TIES', ties, None, 'Nylon zip ties 2.5 mm')
        for b in cs.bRepBodies:
            if b.name == 'ZIP_TIES':
                b.appearance = tie_app

    _, cp = A.fresh_component(asm, 'BUY_POWER_CABLES')
    # V5 Battery -> Brain (battery cable, heavier gauge).
    pipe(cp, 'V5_BATTERY_CABLE', [(-114.0, 262.0, 70.0), (-103.0, 268.0, 48.0), (-106.0, 269.0, 12.0), (-122.0, 266.0, -8.0), (-132.0, 264.0, -12.4)], R_PWR, red); n += 1
    # Power bank -> Pi 4 USB-C (looped over the Pi).
    pipe(cp, 'USB_C_PI_POWER', [(224.0, 258.0, 82.0), (236.0, 266.0, 74.0), (238.0, 284.0, 40.0), (190.0, 292.0, 0.0),
                                (150.0, 284.0, -22.0), (133.0, 266.0, -26.0), (133.0, 257.0, -20.5)], R_USB, wht); n += 1

    _, cu = A.fresh_component(asm, 'BUY_USB_CABLES')
    # Pi 4 USB-A -> V5 Brain USB (the Pi talks to the Brain over its USB serial port), arched over the
    # differential bridge.
    pipe(cu, 'USB_PI_TO_V5', [(210.0, 262.0, 22.0), (222.0, 280.0, 18.0), (190.0, 296.0, 8.0), (100.0, 300.0, 0.0),
                              (20.0, 304.0, -10.0), (-12.7, 307.0, -30.0), (-60.0, 298.0, -60.0), (-105.0, 280.0, -82.0),
                              (-120.0, 266.0, -86.0), (-123.0, 260.0, -86.0)], R_USB, gry); n += 1
    # Pi 4 USB-A -> EXP Brain USB.
    pipe(cu, 'USB_PI_TO_EXP', [(210.0, 260.0, -6.0), (230.0, 266.0, -24.0), (233.0, 263.0, -52.0), (226.0, 260.0, -62.0)], R_USB, gry); n += 1

    # CSI ribbon: camera board -> Pi CSI connector (flat 16 mm ribbon, 0.2 mm copper + 0.6 mm cover).
    _, cr = A.fresh_component(asm, 'BUY_CSI_RIBBON')
    pts = [(263.0, 274.0), (252.0, 281.0), (225.0, 284.0), (196.0, 278.0), (178.0, 266.0), (167.0, 256.5)]
    rib = None
    for p0, p1 in zip(pts, pts[1:]):
        seg = A.bar_xy(p0, p1, 0.9, 2.0, 18.0)
        A.union(seg, A.cylz(2.0, 18.0, p1[0], p1[1], 0.45))
        if rib is None:
            rib = seg
        else:
            A.union(rib, seg)
    A.add_body(cr, 'CSI_RIBBON', rib, 'white', '150 mm CSI-2 FFC ribbon')

    print('cables:', n, '| bodies in ASM_WIRING:', sum(o.component.bRepBodies.count for o in asm.occurrences))
