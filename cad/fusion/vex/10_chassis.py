# 10_chassis.py - ASM_CHASSIS: the gantry. A VEX 2x C-channel deck box (stacked side rails, end rails, cross rails,
# aluminium top plate and belly pan) carried on two machined side A-frames that drop to the rocker pivots.
# Stations follow the V2 sim (GEOM / K = 8.16): deck underside 490.2 mm, deck top 551.5 mm, rocker pivot (0, 183.8).
import adsk.core
import aegis_cad as A
import vex_lib as V

P = V.CFG
PI = V.PITCH


def a_frame_plate(s):
    z0, z1 = sorted((s * P['frame_z0'], s * P['frame_z1']))
    Px, Py = P['rb_P_x'], P['rb_P_y']
    pts = [(-32.0, 176.0), (32.0, 176.0), (175.0, 512.0), (175.0, 548.0), (-175.0, 548.0), (-175.0, 512.0)]
    b = A.poly_prism_z(pts, z0, z1)
    A.union(b, A.cylz(z0, z1, Px, Py, 34.0))
    # lightening windows: two triangles and a slot, 9 mm webs
    for tri in ([(-20.0, 262.0), (20.0, 262.0), (0.0, 228.0)],
                [(-118.0, 505.0), (-44.0, 505.0), (-44.0, 330.0)],
                [(44.0, 505.0), (118.0, 505.0), (44.0, 330.0)]):
        ccw = (tri[1][0] - tri[0][0]) * (tri[2][1] - tri[0][1]) - (tri[1][1] - tri[0][1]) * (tri[2][0] - tri[0][0]) > 0
        A.cut(b, A.poly_prism_z(tri if ccw else [tri[0], tri[2], tri[1]], z0 - 1, z1 + 1))
    A.cut(b, A.rbox_z(-26.0, 26.0, 290.0, 480.0, z0 - 1, z1 + 1, 12.0))
    # pivot bore + VEX hole column along the spine
    A.cut(b, A.cylz(z0 - 1, z1 + 1, Px, Py, 4.6))
    for y in (512.7, 525.4, 538.1):
        for x in (-160.0, -147.3, 147.3, 160.0):
            A.cut(b, A.cylz(z0 - 1, z1 + 1, x, y, 2.2))
    return b


def run(_context: str):
    if not V.doc_ok():
        return
    asm = A.asm('ASM_CHASSIS')
    V.clear_asm_occurrences(asm)
    # rotation check: python 90-degree algebra vs Fusion matrices
    r = V.ch_rots((1, 0, 0), (0, 0, 1))
    v = A.VV(0, 1, 0); v.transformBy(A.mat(rots=r))
    print('ch_rots check', r, 'python', V.rot_vec(r, (0, 1, 0)), 'fusion', (round(v.x), round(v.z), round(-v.y)))

    X, Z = P['deck_x'], P['deck_z']
    yb = 500.0                                   # deck frame underside (carriage pocket 490.2..498.2 below)
    # ---- side box beams: two stacked 47-hole rails per side, flanges inboard ----
    for sn, s in V.SIDES:
        for lvl, y in (('LO', yb), ('HI', yb + 25.4)):
            V.channel(asm, 'RAIL_%s_%s' % (sn, lvl), 47, (1, 0, 0), (0, 0, -s),
                      (('c', 0.0), ('lo', y), ('hi', Z) if s > 0 else ('lo', -Z)))
    # ---- end rails (front / rear), flanges inboard, between the side rails ----
    for nm, sx in (('FWD', 1), ('AFT', -1)):
        for lvl, y in (('LO', yb), ('HI', yb + 25.4)):
            V.channel(asm, 'END_%s_%s' % (nm, lvl), 45, (0, 0, 1), (-sx, 0, 0),
                      (('hi', X - 12.0) if sx > 0 else ('lo', -X + 12.0), ('lo', y), ('c', 0.0)))
    # ---- cross rails under the top plate, flanges down ----
    for i, x in enumerate((-190.5, -95.25, 0.0, 95.25, 190.5)):
        V.channel(asm, 'CROSS_%d' % i, 45, (0, 0, 1), (0, -1, 0), (('c', x), ('hi', 548.3), ('c', 0.0)))
    # ---- top plate: 3.2 mm 5052 sheet with lightening windows and a VEX hole border ----
    top = A.rbox_y(-X + 12.0, X - 12.0, 548.3, P['deck_y1'], -Z + 12.7, Z - 12.7, 10.0)
    for x0, x1 in ((-262.0, -205.0), (-176.0, -110.0), (-81.0, -14.0), (14.0, 81.0), (110.0, 176.0), (205.0, 262.0)):
        for z0, z1 in ((-262.0, -40.0), (40.0, 262.0)):
            if (x0 > 100 and z0 < 0) or (x0 < -100 and z0 > 0):
                continue                         # solid pads under the electronics
            A.cut(top, A.rbox_y(x0, x1, 540.0, 560.0, z0, z1, 9.0))
    for k in range(-21, 22, 3):
        for z in (-Z + 19.0, Z - 19.0):
            A.cut(top, A.cyly(540.0, 560.0, k * PI, z, 2.3))
    for sz in (-1, 1):                           # tie-rod slots (differential)
        A.cut(top, A.rbox_y(P['diff_x'] - 14.0, P['diff_x'] + 14.0, 540.0, 560.0, sz * P['tie_z'] - 7.0, sz * P['tie_z'] + 7.0, 6.0))
    V.part(asm, 'TOP_PLATE', top, 'alu', '5052-H32 aluminium sheet 3.2 mm')
    # ---- belly pan with the carriage screw and pin openings ----
    pan = A.rbox_y(-X + 12.0, X - 12.0, yb, yb + 2.0, -Z + 12.7, Z - 12.7, 10.0)
    for sx in (-1, 1):
        for sz in (-1, 1):
            A.cut(pan, A.cyly(yb - 5, yb + 5, sx * P['lf_screw_x'], sz * P['lf_screw_z'], 7.0))
        A.cut(pan, A.rbox_y(sx * 60.0, sx * 230.0, yb - 5, yb + 5, -120.0, 120.0, 20.0))
    for sz in (-1, 1):
        A.cut(pan, A.rbox_y(P['diff_x'] - 14.0, P['diff_x'] + 14.0, yb - 5, yb + 5, sz * P['tie_z'] - 7.0, sz * P['tie_z'] + 7.0, 6.0))
    V.part(asm, 'BELLY_PAN', pan, 'darkgrey', '1.5 mm polycarbonate, black')
    # ---- side A-frames, VEX spine channel on the outer face, gusset feet on the side rails ----
    for sn, s in V.SIDES:
        V.part(asm, 'AFRAME_' + sn, a_frame_plate(s), 'alu', '6061-T6 6 mm plate, waterjet')
        fz = P['frame_z1']
        V.channel(asm, 'SPINE_' + sn, 26, (0, 1, 0), (0, 0, -s),
                  (('c', 0.0), ('lo', 215.0), ('lo', fz) if s > 0 else ('hi', -fz)))
        # spacer blocks between the A-frame and the deck rails (|z| 302..306)
        for x in (-150.0, 150.0):
            V.part(asm, 'FRAME_SPACER_%s_%d' % (sn, int(x)), A.rbox_z(x - 22.0, x + 22.0, 505.0, 546.0, s * Z, s * P['frame_z0'], 3.0),
                   'black', 'Delrin spacer', printed=False)
        # pivot: 1/2 in HS shaft (square 12.7) stub on the frame, bearing flat outside, clamping collar
        Py = P['rb_P_y']
        shaft = A.box(-3.175, 3.175, Py - 3.175, Py + 3.175, s * (P['rocker_z0'] - 3.0), s * (fz + 14.0))
        V.part(asm, 'PIVOT_SHAFT_' + sn, shaft, 'steel', '1/4 in HS square shaft')
        boss = A.tube_z(s * fz, s * (fz + 9.0), 0.0, Py, 26.0, 4.6)
        A.union(boss, V.bolt_heads([(x, Py + y, s * (fz + 9.0)) for x, y in ((18.0, 18.0), (-18.0, 18.0), (18.0, -18.0), (-18.0, -18.0))], 'z', s))
        V.part(asm, 'PRT_PIVOT_CAP_' + sn, boss, 'orange', 'PLA pivot cap, 608 seat', printed=True)
        V.place_box(asm, 'HS Clamping Shaft Collar (Assembled).f3d', 'COLLAR_P_' + sn, [('x', 90.0)] if s > 0 else [('x', -90.0)],
                    (('c', 0.0), ('c', Py), ('lo', fz + 9.0) if s > 0 else ('hi', -fz - 9.0)))
    n = sum(1 for _ in asm.allOccurrences)
    print('ASM_CHASSIS occurrences:', n)
    for o in asm.occurrences:
        bb = V.sim_bbox_visible(o)
        if bb and o.name.startswith(('RAIL_R_LO', 'END_FWD_LO', 'CROSS_2', 'SPINE_R', 'AFRAME_R', 'GUSSET_R_F')):
            print(o.name, [round(v, 1) for v in bb])
