# 45_sensors.py - ASM_SENSORS (FUSION2): sensor hardware at the sim positions (sensors.js / config.js x print_s), REF_SWEEP keep-out.
#   PRT_SENSOR_NOSE (ASA)      low nose platform hung from the front cross rail: YDLIDAR X2L on 4 x M2.5 inserts (the print-scale
#                              rover's working LiDAR, kept from v1.8), 2 x M5 up into the rail T-nuts. FUSION2 fix: the M5 now
#                              goes through the 4 mm top flange (v1.8 drilled 1 mm of it) and its head sits in a gap between the
#                              hanger webs, reached with a ball-end key through a 10 mm hole in the platform.
#   PRT_OS1_MOUNT_A / _B (ASA) SCALED REPRESENTATION of the two Ouster OS1-32 heads (87 x 58.35 mm / print_K, non-functional):
#                              plinth flange + tapered pylon + head tilted os1_tilt, at the sim x / y, built |z| = os1_z_built
#                              (the sim |z| collides with the upper arm at pregrasp / pick: hand-off). 2 x M5 into the stub T-nuts.
#   PRT_CAMERA_POD (ASA)       stereo pod at cam_x / cam_y pitched cam_pitch: 2 x OV5647 on M2.5 insert standoffs, 28 mm baseline
#                              (cam_base_built), open back. Print front face down (no supports).
#   PRT_CAMERA_POD_BACK (ASA)  rear cover with a locating lip, 2 x M2.5 (counterbored) into side-wall inserts.
#   PRT_CAMERA_MAST (ASA)      flange + column + saddle cut to the pod floor plane; pod held by 2 x M2.5 from inside the pod into
#                              saddle inserts; FFC channel down the column into the deck slot; 2 x M5 (front rail) + 2 x M3 (rivet nuts).
#   PRT_ANTENNA_FIN (ASA)      hollow swept radome on the rear deck (outside the arm sweep) for the telemetry antenna; open
#                              underside, 1 x M5 (rear rail) + 1 x M3 (rivet nut), pigtail through the deck.
#   REF_SWEEP                  hidden keep-out box of the arm. Intrusions by SWEEP_ALLOW parts are expected (the sim puts the
#                              OS1s and the cameras there); the harness / 95_pose sweep checks them against the moving arm and ACM.
import math
import adsk.core, adsk.fusion
import aegis_cad as A

SWEEP_ALLOW = A.SWEEP_ALLOW     # lib (shared with 99_verify.py)

# camera pod, local frame (u forward, v up, z) before the cam_pitch rotation about (cam_x, cam_y)
POD = dict(u0=-17.0, u1=0.0, hv=15.5, hz=35.0, r=6.0, front_t=2.5, cav_hv=12.6, cav_hz=27.4,
           back_t=3.0, lip=2.0, slot_u=(-13.0, -9.5), screw_u=-12.25, screw_z=12.5, back_ins_z=31.2,
           pcb_u=(-7.0, -6.0), mast_x=(250.0, 261.5), mast_hz=16.5, saddle_gap=0.1)


def run(_context: str):
    if not A.doc_ok():
        return
    P = A.P
    asm = A.asm('ASM_SENSORS')
    deck_y = P('ch_deckY')
    rail_y0 = P('ch_rail_y1') - P('ext_size')
    cx = P('ch_cross_x')
    ld, lh = P('lidar_d'), P('lidar_h')

    # ================= front nose (X2L) ==================================================================
    lx, ly = P('sen_nose_x'), P('sen_nose_y')
    plat_y1 = ly - lh / 2; plat_y0 = plat_y1 - 8.0
    rail_front = cx + P('ext_size') / 2
    _, c = A.fresh_component(asm, 'PRT_SENSOR_NOSE')
    nose = A.rbox_y(lx - ld / 2 - 5, rail_front, plat_y0, plat_y1, -63, 63, 4.0)
    A.cut(nose, A.cyly(plat_y0 - 1, plat_y1 + 1, lx, 0, 14.0))                       # cable pass-through
    for sx in (-1, 1):
        for sz in (-1, 1):
            A.cut(nose, A.insert_hole((lx + sx * 28, plat_y1, sz * 28), (0, -1, 0), 'm25'))
    for s in (1, -1):
        for (z0, z1) in ((33.0, 42.5), (53.5, 63.0)):                               # hanger webs, gap for the M5 head
            A.union(nose, A.box(rail_front - 12, rail_front, plat_y0, rail_y0 - 3.9, s * z0, s * z1))
        fl = A.box(cx - 10, cx + 10, rail_y0 - 4, rail_y0, s * 33, s * 63)          # top flange under the rail
        A.cut(fl, A.hole((cx, rail_y0 - 4, s * 48), (0, 1, 0), P('bolt_m5_clr'), 5.0, over=1))
        A.union(nose, fl)
        A.cut(nose, A.cyly(plat_y0 - 1, plat_y1 + 1, cx, s * 48, 5.0))               # key access through the platform
    A.add_body(c, 'SENSOR_NOSE', nose, 'asa', 'ASA 4 walls; UV-stable')
    _, c = A.fresh_component(asm, 'BUY_LIDAR_FRONT')
    li = A.cyly(plat_y1, plat_y1 + lh, lx, 0, ld / 2)
    A.union(li, A.cyly(plat_y1 + lh, plat_y1 + lh + 4, lx, 0, ld / 2 - 12))
    A.add_body(c, 'LIDAR_FRONT', li, 'buy', 'YDLIDAR X2L stand-in [VERIFY]')

    # ================= OS1-32 dummies (SCALED REPRESENTATION) =============================================
    r, h, hc = P('os1_d') / 2, P('os1_h'), P('os1_hcap')
    rz = P('ch_rail_z')
    for tag, x, y, z in A.os1_units():
        s = 1 if z > 0 else -1
        _, c = A.fresh_component(asm, 'PRT_OS1_MOUNT_' + tag)
        b = A.rbox_y(x - 21.5, x + 21.5, deck_y, deck_y + 5.0, z - 10.0, z + 10.0, 6.0)       # plinth flange
        for dx in (-A.OS1_M5_DX, A.OS1_M5_DX):
            A.cut(b, A.cbore((x + dx, deck_y + 5.0, s * rz), (0, -1, 0), P('bolt_m5_clr'), 6.0, 10.5, 3.0))
        A.union(b, A.cone((x, deck_y + 4.5, z), 7.5, (x, y - h / 2 - 1.0, z), r - 0.6))          # tapered pylon
        yb = y - h / 2
        hd = A.cyly(yb - 6.0, yb - 0.6, x, z, r - 0.6)                                            # neck
        A.union(hd, A.cone((x, yb - 0.6, z), r - 0.6, (x, yb, z), r))                            # 45 deg chamfer
        A.union(hd, A.cyly(yb, yb + hc, x, z, r))                                                 # head + halo cap
        A.cut(hd, A.tube_y(y - 2.0, y + 0.2, x, z, r + 1.0, r - 0.8))                            # window band
        ch = A.cyly(y + 0.2, y + 1.0, x, z, r + 1.0)                                              # 45 deg top of the band
        A.cut(ch, A.cone((x, y + 0.2, z), r - 0.8, (x, y + 1.0, z), r))
        A.cut(hd, ch)
        A.rot_about(hd, 'z', P('os1_tilt'), (x, y, z))
        A.union(b, hd)
        A.add_body(c, 'OS1_DUMMY_' + tag, b, 'asa',
                   'SCALED REPRESENTATION of OS1-32 (87 x 58.35 mm / print_K), non-functional; the rover scans with the X2L. ASA')

    # ================= stereo camera pod + mast ===========================================================
    cam_x, cam_y, pitch = P('cam_x'), P('cam_y'), P('cam_pitch')
    Q = POD

    def LB(u0, u1, v0, v1, z0, z1):
        return A.box(cam_x + u0, cam_x + u1, cam_y + v0, cam_y + v1, z0, z1)

    def pr(b):
        return A.rot_about(b, 'z', pitch, (cam_x, cam_y, 0.0))

    def world(u, v):
        t = math.radians(pitch)
        return cam_x + u * math.cos(t) - v * math.sin(t), cam_y + u * math.sin(t) + v * math.cos(t)

    hb = P('cam_base_built') / 2
    hx, hy = P('cam_hx') / 2, P('cam_hy') / 2
    _, c = A.fresh_component(asm, 'PRT_CAMERA_POD')
    pod = A.rbox_x(cam_x + Q['u0'], cam_x + Q['u1'], cam_y - Q['hv'], cam_y + Q['hv'], -Q['hz'], Q['hz'], Q['r'])
    A.cut(pod, LB(Q['u0'] - 1.0, -Q['front_t'], -Q['cav_hv'], Q['cav_hv'], -Q['cav_hz'], Q['cav_hz']))     # cavity, open back
    for cz in (-hb, hb):
        for dz in (-hx, hx):
            for dv in (-hy, hy):
                A.union(pod, A.cylx(cam_x + Q['pcb_u'][1], cam_x - Q['front_t'] + 0.1, cam_y + dv, cz + dz, 3.8))   # standoff
                A.cut(pod, A.insert_hole((cam_x + Q['pcb_u'][1], cam_y + dv, cz + dz), (1, 0, 0), 'm25'))
        A.cut(pod, A.cylx(cam_x - Q['front_t'] - 1.0, cam_x + 1.0, cam_y, cz, 4.5))             # lens window
    su0, su1 = Q['slot_u']
    A.cut(pod, LB(su0, su1, -Q['hv'] - 1.0, -Q['cav_hv'] + 1.0, -A.CAM_SLOT_HZ, A.CAM_SLOT_HZ))  # FFC slot through the floor
    for s in (-1, 1):
        A.cut(pod, A.hole((cam_x + Q['screw_u'], cam_y - Q['cav_hv'], s * Q['screw_z']), (0, -1, 0), P('bolt_m25_clr'), 3.5))
        A.cut(pod, A.insert_hole((cam_x + Q['u0'], cam_y, s * Q['back_ins_z']), (1, 0, 0), 'm25'))
    pr(pod)
    A.add_body(c, 'CAMERA_POD', pod, 'asa', 'ASA; print front face down (lay the lens face on the bed), no supports')

    _, c = A.fresh_component(asm, 'PRT_CAMERA_POD_BACK')
    bk = A.rbox_x(cam_x + Q['u0'] - Q['back_t'], cam_x + Q['u0'], cam_y - Q['hv'], cam_y + Q['hv'], -Q['hz'], Q['hz'], Q['r'])
    lv, lz = Q['cav_hv'] - P('clr_slip'), Q['cav_hz'] - P('clr_slip')
    lip = A.box(cam_x + Q['u0'] - 0.1, cam_x + Q['u0'] + Q['lip'], cam_y - lv, cam_y + lv, -lz, lz)
    A.cut(lip, LB(Q['u0'], Q['u0'] + Q['lip'] + 1.0, -lv + 1.6, lv - 1.6, -lz + 1.6, lz - 1.6))
    A.union(bk, lip)
    for s in (-1, 1):
        A.cut(bk, A.cbore((cam_x + Q['u0'] - Q['back_t'], cam_y, s * Q['back_ins_z']), (1, 0, 0), P('bolt_m25_clr'), 4.0, 4.8, 1.6))
    pr(bk)
    A.add_body(c, 'CAMERA_POD_BACK', bk, 'asa', 'ASA; print flat, lip up')

    _, c = A.fresh_component(asm, 'BUY_CAM_OV5647')
    for cz, sn in ((hb, 'STBD'), (-hb, 'PORT')):
        p0, p1 = Q['pcb_u']
        bd = LB(p0, p1, -P('cam_W') / 2, P('cam_W') / 2, cz - P('cam_L') / 2, cz + P('cam_L') / 2)    # PCB 25 x 24
        A.union(bd, LB(p1, p1 + 3.0, -4.25, 4.25, cz - 4.25, cz + 4.25))                            # lens holder
        A.union(bd, A.cylx(cam_x + p1 + 3.0, cam_x - 0.5, cam_y, cz, 3.5))                           # lens barrel
        A.union(bd, LB(-0.5 - P('cam_H'), p0, -P('cam_W') / 2, -6.0, cz - 8.0, cz + 8.0))             # FFC connector, back
        pr(bd)
        A.add_body(c, 'CAM_' + sn, bd, 'pcb', 'OV5647 board; 4 x M2.5 x 6 into the pod standoff inserts')

    _, c = A.fresh_component(asm, 'PRT_CAMERA_MAST')
    mx0, mx1 = Q['mast_x']; mz = Q['mast_hz']
    m3 = A.sensor_mount_pts()[:2]
    fx0 = min(x for x, _ in m3) - 6.5
    mast = A.rbox_y(fx0, cx + 8.0, deck_y, deck_y + 5.0, -27.0, 27.0, 6.0)                          # base flange
    col = A.rbox_y(mx0, mx1, deck_y + 4.0, cam_y, -mz, mz, 2.0)
    A.cut(col, pr(LB(-80.0, 40.0, -Q['hv'] - Q['saddle_gap'], 80.0, -40.0, 40.0)))                 # saddle = pod floor plane
    A.union(mast, col)
    slot_x = cam_x + A.CAM_SLOT_DX
    A.cut(mast, A.box(slot_x - A.CAM_SLOT_W / 2, slot_x + A.CAM_SLOT_W / 2, deck_y - 1.0, cam_y, -A.CAM_SLOT_HZ, A.CAM_SLOT_HZ))
    for s in (-1, 1):
        A.cut(mast, pr(A.insert_hole((cam_x + Q['screw_u'], cam_y - Q['hv'] - Q['saddle_gap'], s * Q['screw_z']), (0, -1, 0), 'm25')))
    for z in A.cross_m5_z(True):
        if abs(z) < 27.0:
            A.cut(mast, A.cbore((cx, deck_y + 5.0, z), (0, -1, 0), P('bolt_m5_clr'), 6.0, 10.5, 3.0))
    for (x, z) in m3:
        A.cut(mast, A.cbore((x, deck_y + 5.0, z), (0, -1, 0), P('bolt_m3_clr'), 6.0, 6.4, 3.2))
    A.add_body(c, 'CAMERA_MAST', mast, 'asa', 'ASA; print flange down, no supports')
    sx_a = world(sum(Q['slot_u']) / 2, -Q['hv'])[0] - cam_x
    if abs(sx_a - A.CAM_SLOT_DX) > 0.05:
        print('WARN camera FFC slot: pod floor slot at cam_x %+.2f but CAM_SLOT_DX %.2f (deck slot / mast channel)' % (sx_a, A.CAM_SLOT_DX))

    # ================= antenna fin (rear deck) ============================================================
    F = A.ANT_FIN
    _, c = A.fresh_component(asm, 'PRT_ANTENNA_FIN')
    fl_x0, fl_x1, fl_hz = F['flange']
    y0 = deck_y + 5.0; yt = y0 + F['top']
    fin = A.rbox_y(fl_x0, fl_x1, deck_y, y0, -fl_hz, fl_hz, 6.0)
    outer = [(F['x0'], y0 - 1.0), (F['x1'], y0 - 1.0), (F['crest'][1], yt), (F['crest'][0], yt)]
    A.union(fin, A.poly_prism_z(outer, -F['half_t'], F['half_t']))
    ylow = deck_y - 3.0                                                     # extend the side lines below the flange
    xl = lambda xa, xb: xa + (xb - xa) * (ylow - (y0 - 1.0)) / (yt - (y0 - 1.0))
    inner = _offset_convex([(xl(F['x0'], F['crest'][0]), ylow), (xl(F['x1'], F['crest'][1]), ylow)] + outer[2:], F['wall'])
    A.cut(fin, A.poly_prism_z(inner, -F['half_t'] + F['wall'], F['half_t'] - F['wall']))           # hollow radome, open below
    A.cut(fin, A.cbore((-cx, y0, 0.0), (0, -1, 0), P('bolt_m5_clr'), 6.0, 10.5, 3.0))
    A.cut(fin, A.cbore((F['m3_x'], y0, 0.0), (0, -1, 0), P('bolt_m3_clr'), 6.0, 6.4, 3.2))
    A.add_body(c, 'ANTENNA_FIN', fin, 'asa', 'ASA (RF-transparent, no CF fill); print flange down; antenna inside, pigtail down')

    # ================= REF_SWEEP + intrusion check ========================================================
    sw = A.fresh_component(A.root(), 'REF_SWEEP')
    sx0, sx1, hw, sy0, sy1 = P('sweep_x0'), P('sweep_x1'), P('sweep_halfW'), deck_y + 10.0, P('sweep_top')
    A.add_body(sw[1], 'REF_SWEEP_VOLUME', A.box(sx0, sx1, sy0, sy1, -hw, hw), 'red', 'reference only (arm keep-out)')
    sw[0].isLightBulbOn = False
    bad, ok = [], []
    for o in A.root().allOccurrences:
        fp = o.fullPathName
        if any(k in fp for k in ('REF_', 'ASM_ARM', 'ASM_DECK', 'ASM_ACM')):
            continue
        for b in o.component.bRepBodies:
            bb = b.boundingBox
            pts = [adsk.core.Point3D.create(x, y, z) for x in (bb.minPoint.x, bb.maxPoint.x) for y in (bb.minPoint.y, bb.maxPoint.y)
                   for z in (bb.minPoint.z, bb.maxPoint.z)]
            for p in pts:
                p.transformBy(o.transform)
            xs = [p.x * 10 for p in pts]; zs = [-p.y * 10 for p in pts]; ys = [p.z * 10 for p in pts]
            if min(xs) < sx1 and max(xs) > sx0 and min(zs) < hw and max(zs) > -hw and min(ys) < sy1 and max(ys) > sy0:
                (ok if A.bn(o.component.name) in SWEEP_ALLOW else bad).append(A.bn(o.component.name) + '/' + b.name)
    print('keep-out intrusions:', bad if bad else 'none')
    print('keep-out by design (sim sensor positions; checked against the arm / ACM pose sweep):', ', '.join(ok) if ok else 'none')


def _offset_convex(pts, d):
    """Inward offset (by d) of a convex CCW polygon in the XY plane: intersect the shifted edge lines."""
    n = len(pts)
    lines = []
    for i in range(n):
        (ax, ay), (bx, by) = pts[i], pts[(i + 1) % n]
        L = math.hypot(bx - ax, by - ay)
        nx, ny = -(by - ay) / L, (bx - ax) / L                     # left normal = inward for CCW
        lines.append((ax + nx * d, ay + ny * d, bx - ax, by - ay))
    out = []
    for i in range(n):
        x1, y1, dx1, dy1 = lines[i - 1]
        x2, y2, dx2, dy2 = lines[i]
        den = dx1 * dy2 - dy1 * dx2
        t = ((x2 - x1) * dy2 - (y2 - y1) * dx2) / den
        out.append((x1 + t * dx1, y1 + t * dy1))
    return out
