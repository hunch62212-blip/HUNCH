# 20_suspension.py - Rocker-bogie: VEX 2x C-channel arms joined by printed hub nodes on 608 bearings, wheel carriers
# with V5 Smart Motors hidden inside the driven wheels, and the deck-top differential (bar + two vertical tie rods).
# One top-level assembly per rigid moving body so the sim can pose them: ASM_ROCKER_L/R, ASM_BOGIE_L/R, ASM_DIFF,
# ASM_TIE_L/R. Stations: rocker pivot P, bogie pivot B and wheel centres from the V2 sim (GEOM / K).
import math
import aegis_cad as A
import vex_lib as V

P = V.CFG
MOTOR_FACE = P['tr_z'] - P['wh_w'] / 2.0 + 9.3      # |z| of the motor output face, 9.3 mm outboard of the tyre's inner face
DIFF_Y = 578.0                                        # differential bar pivot height


def lobe(pts_r, z0, z1):
    """Convex-hull-ish printed node: discs at points joined by bars (smooth 'bone' shape)."""
    b = None
    for (x, y, r) in pts_r:
        c = A.cylz(z0, z1, x, y, r)
        b = c if b is None else A.union(b, c)
    for (x0, y0, r0), (x1, y1, r1) in zip(pts_r[:-1], pts_r[1:]):
        A.union(b, A.bar_xy((x0, y0), (x1, y1), 2.0 * min(r0, r1), z0, z1))
    return b


def bearing(asm, name, x, y, z0, z1):
    b = A.tube_z(z0, z1, x, y, 11.0, 4.0)
    A.union(b, A.tube_z(min(z0, z1) - 0.3, max(z0, z1) + 0.3, x, y, 7.0, 4.0))
    V.part(asm, name, b, 'steel', '608-2RS bearing')


def motor(asm, name, w, toward):
    """V5 Smart Motor inside the drum: output shaft on the wheel axis pointing inboard, body toward `toward` (x, y)."""
    s = w['side']
    ang = math.degrees(math.atan2(toward[1] - w['y'], toward[0] - w['x'])) + 180.0   # body extends along local -x
    rots = [('x', -90.0 if s > 0 else 90.0), ('z', ang)]
    return V.place_pt(asm, 'V5 Motor Simple (11W).f3d', name, rots, (12.7, 44.2, 0.0), (w['x'], w['y'], s * MOTOR_FACE))


def carrier(asm, name, w, link_z0, driven):
    """Printed wheel carrier: flange on the link layer + can reaching into the drum, M3 bolt circle."""
    s = w['side']
    x, y = w['x'], w['y']
    zin = s * (MOTOR_FACE + 71.6) if driven else s * (P['tr_z'] + 18.0)
    can = A.cylz(zin, s * link_z0, x, y, 30.0 if driven else 22.0)
    A.union(can, A.cylz(s * (link_z0 - 4.0), s * link_z0, x, y, 36.0))
    A.cut(can, A.cylz(zin - s * 1.0, zin + s * 6.0, x, y, 10.0))
    for k in range(6):
        a = math.radians(30 + 60 * k)
        A.cut(can, A.cylz(s * (link_z0 - 6.0), s * (link_z0 + 1.0), x + 31.0 * math.cos(a), y + 31.0 * math.sin(a), 1.7))
    V.part(asm, name, can, 'white', 'PLA carrier, 4 walls', printed=True)
    heads = V.bolt_heads([(x + 31.0 * math.cos(math.radians(30 + 60 * k)), y + 31.0 * math.sin(math.radians(30 + 60 * k)),
                           s * (link_z0 - 4.0)) for k in range(6)], 'z', -s, r=2.8, h=2.0)
    V.part(asm, name + '_BOLTS', heads, 'black', 'M3 socket caps')
    if not driven:   # idler: 1/2 in shaft stub + bearing flat
        V.part(asm, name + '_AXLE', A.box(x - 3.175, x + 3.175, y - 3.175, y + 3.175, s * (P['tr_z'] - 40.0), zin), 'steel', 'HS shaft')
        bearing(asm, name + '_BRG', x, y, zin - s * 0.5, zin + s * 6.5)


def rocker(sn, s):
    asm = A.asm('ASM_ROCKER_' + sn)
    V.clear_asm_occurrences(asm)
    W = V.wheels()
    Pp = (P['rb_P_x'], P['rb_P_y'])
    Bp = (P['rb_B_x'], P['rb_B_y'])
    F = (W['F' + sn]['x'], W['F' + sn]['y'])
    E = (P['diff_x'], P['rb_P_y'])
    zc = s * (P['rocker_z0'] + P['rocker_z1']) / 2.0
    V.channel_link(asm, 'ARM_FRONT_' + sn, Pp, F, zc, -s)
    V.channel_link(asm, 'ARM_REAR_' + sn, Pp, Bp, zc, -s)
    z0, z1 = s * (P['rocker_z0'] - 1.5), s * (P['rocker_z1'] + 1.5)
    hub = lobe([(Pp[0], Pp[1], 27.0), (E[0], E[1], 13.0)], z0, z1)
    A.cut(hub, A.cylz(z0 - 1, z1 + 1, Pp[0], Pp[1], 11.2))
    A.cut(hub, A.cylz(z0 - 1, z1 + 1, E[0], E[1], 4.2))
    for a in (25, 155, 205, 335):                     # channel clamp bolts
        r = math.radians(a)
        A.cut(hub, A.cylz(z0 - 1, z1 + 1, Pp[0] + 19 * math.cos(r), Pp[1] + 19 * math.sin(r), 1.7))
    V.part(asm, 'PRT_ROCKER_HUB_' + sn, hub, 'orange', 'PLA, 6 walls, 608 x2', printed=True)
    bearing(asm, 'BRG_P_' + sn, Pp[0], Pp[1], s * P['rocker_z0'], s * (P['rocker_z0'] + 7.0))
    node = lobe([(Bp[0], Bp[1], 20.0)], z0, z1)
    A.cut(node, A.cylz(z0 - 1, z1 + 1, Bp[0], Bp[1], 4.2))
    V.part(asm, 'PRT_ROCKER_NODE_B_' + sn, node, 'orange', 'PLA node', printed=True)
    pin = A.cylz(s * (P['bogie_z0'] - 5.0), s * (P['rocker_z1'] + 4.0), Bp[0], Bp[1], 4.0)
    A.union(pin, A.cylz(s * (P['rocker_z1'] + 1.5), s * (P['rocker_z1'] + 5.0), Bp[0], Bp[1], 7.0))
    V.part(asm, 'BOGIE_PIN_' + sn, pin, 'steel', '8 mm shoulder bolt')
    # ear stud + rod-end ball for the tie rod
    stud = A.cylz(s * (P['tie_z'] - 2.0), z0, E[0], E[1], 4.0)
    A.union(stud, A.sphere((E[0], E[1], s * P['tie_z']), 6.0))
    V.part(asm, 'EAR_STUD_' + sn, stud, 'steel', 'M8 ball stud')
    # front wheel carrier + drive motor
    w = W['F' + sn]
    carrier(asm, 'PRT_CARRIER_F' + sn, w, P['rocker_z0'] - 1.5, True)
    motor(asm, 'V5_MOTOR_F' + sn, w, Pp)
    node = lobe([(F[0], F[1], 22.0)], z0, z1)
    V.part(asm, 'PRT_ROCKER_NODE_F_' + sn, node, 'orange', 'PLA node', printed=True)


def bogie(sn, s):
    asm = A.asm('ASM_BOGIE_' + sn)
    V.clear_asm_occurrences(asm)
    W = V.wheels()
    Bp = (P['rb_B_x'], P['rb_B_y'])
    M = (W['M' + sn]['x'], W['M' + sn]['y'])
    R = (W['R' + sn]['x'], W['R' + sn]['y'])
    zc = s * (P['bogie_z0'] + P['bogie_z1']) / 2.0
    V.channel_link(asm, 'ARM_MID_' + sn, Bp, M, zc, -s)
    V.channel_link(asm, 'ARM_AFT_' + sn, Bp, R, zc, -s)
    z0, z1 = s * (P['bogie_z0'] - 1.5), s * (P['bogie_z1'] + 0.8)
    hub = lobe([(Bp[0], Bp[1], 24.0)], z0, z1)
    A.union(hub, A.bar_xy(Bp, (Bp[0] + 0.45 * (M[0] - Bp[0]), Bp[1] + 0.45 * (M[1] - Bp[1])), 26.0, z0, z1))
    A.union(hub, A.bar_xy(Bp, (Bp[0] + 0.45 * (R[0] - Bp[0]), Bp[1] + 0.45 * (R[1] - Bp[1])), 26.0, z0, z1))
    A.cut(hub, A.cylz(z0 - 1, z1 + 1, Bp[0], Bp[1], 11.2))
    V.part(asm, 'PRT_BOGIE_HUB_' + sn, hub, 'orange', 'PLA, 6 walls, 608 x2', printed=True)
    bearing(asm, 'BRG_B_' + sn, Bp[0], Bp[1], s * P['bogie_z0'], s * (P['bogie_z0'] + 7.0))
    for key, pt, driven in (('M', M, False), ('R', R, True)):
        w = W[key + sn]
        carrier(asm, 'PRT_CARRIER_%s%s' % (key, sn), w, P['bogie_z0'] - 1.5, driven)
        if driven:
            motor(asm, 'V5_MOTOR_%s%s' % (key, sn), w, Bp)
        V.part(asm, 'PRT_BOGIE_NODE_%s_%s' % (key, sn), lobe([(pt[0], pt[1], 20.0)], z0, z1), 'orange', 'PLA node', printed=True)


def diff():
    asm = A.asm('ASM_DIFF')
    V.clear_asm_occurrences(asm)
    x, y, tz = P['diff_x'], DIFF_Y, P['tie_z']
    V.channel(asm, 'DIFF_BAR', 45, (0, 0, 1), (0, -1, 0), (('c', x), ('c', y), ('c', 0.0)))
    hub = A.rbox_x(x - 16.0, x + 16.0, y - 14.0, y + 14.0, -30.0, 30.0, 6.0)
    A.cut(hub, A.cylx(x - 20, x + 20, y, 0.0, 4.2))
    for sz in (-1, 1):
        za, zb = sorted((sz * (tz - 14.0), sz * (tz + 8.0)))
        cap = A.rbox_x(x - 14.0, x + 14.0, y - 12.0, y + 12.0, za, zb, 5.0)
        A.union(hub, cap)
        A.union(hub, A.sphere((x, y - 12.0, sz * tz), 6.0))
    V.part(asm, 'PRT_DIFF_HUB', hub, 'yellow', 'PLA, yellow', printed=True)
    # fixed tower on the deck is static: ASM_CHASSIS
    ch = A.asm('ASM_CHASSIS')
    tower = A.rbox_z(x - 22.0, x + 22.0, P['deck_y1'], y + 4.0, -40.0, -18.0, 4.0)
    A.union(tower, A.rbox_z(x - 22.0, x + 22.0, P['deck_y1'], y + 4.0, 18.0, 40.0, 4.0))
    A.union(tower, A.rbox_y(x - 30.0, x + 30.0, P['deck_y1'], P['deck_y1'] + 5.0, -46.0, 46.0, 5.0))
    A.cut(tower, A.cylx(x - 30, x + 30, y, 0.0, 4.2))
    V.part(ch, 'PRT_DIFF_TOWER', tower, 'darkgrey', 'PLA tower', printed=True)
    V.part(ch, 'DIFF_AXLE', A.cylx(x - 26.0, x + 26.0, y, 0.0, 4.0), 'steel', '8 mm pin')


def tie(sn, s):
    asm = A.asm('ASM_TIE_' + sn)
    V.clear_asm_occurrences(asm)
    x, tz = P['diff_x'], s * P['tie_z']
    y0, y1 = P['rb_P_y'], DIFF_Y - 12.0
    rod = A.cyly(y0 + 12.0, y1 - 12.0, x, tz, 4.0)
    for yy, d in ((y0, 1), (y1, -1)):
        eye = A.cylx(x - 7.0, x + 7.0, yy, tz, 9.0)
        A.cut(eye, A.sphere((x, yy, tz), 6.2))
        A.union(eye, A.cyly(yy + d * 7.0, yy + d * 16.0, x, tz, 5.5))
        A.union(rod, eye)
    V.part(asm, 'TIE_ROD_' + sn, rod, 'steel', 'M8 rod + rod ends')


def run(_context: str):
    if not V.doc_ok():
        return
    for sn, s in V.SIDES:
        rocker(sn, s)
        bogie(sn, s)
        tie(sn, s)
    diff()
    for n in ('ASM_ROCKER_R', 'ASM_BOGIE_R', 'ASM_DIFF', 'ASM_TIE_R'):
        o = A.find_occ(A.root(), n)
        print(n, [round(v, 1) for v in V.sim_bbox_visible(o)])
