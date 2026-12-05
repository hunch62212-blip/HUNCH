# 55_lift.py - Belly lift. ASM_LIFT (static): four V5 motors standing on the deck corners driving 8 mm lead screws
# through the deck, with pillow-block bearings under the belly pan. ASM_CARRIAGE (moves down by the sim's F.lift):
# the carriage plate with four flanged lead nuts and the two module pins at the sim's pin pitch.
import math
import aegis_cad as A
import vex_lib as V

P = V.CFG


def run(_context: str):
    if not V.doc_ok():
        return
    asm = A.asm('ASM_LIFT')
    V.clear_asm_occurrences(asm)
    yt, yb = P['deck_y1'], 500.0
    sx_, sz_ = P['lf_screw_x'], P['lf_screw_z']
    y_end = P['deck_y0'] - P['lf_stroke'] - 14.0
    screws = None
    for sx in (-1, 1):
        for sz in (-1, 1):
            x, z = sx * sx_, sz * sz_
            V.place_pt(asm, 'V5 Motor Simple (11W).f3d', 'LIFT_MOTOR_%d%d' % (sx, sz), [('x', 180.0), ('y', 90.0 * sz)],
                       (12.7, 44.2, 0.0), (x, yt + 2.0, z))
            sc = A.cyly(y_end, yt + 2.0, x, z, P['lf_screw_d'] / 2.0)
            for k in range(int((yb - y_end) / 4.0)):                      # thread rings (visual)
                y = y_end + 2.0 + 4.0 * k
                A.union(sc, A.cyly(y, y + 1.2, x, z, P['lf_screw_d'] / 2.0 + 0.6))
            screws = sc if screws is None else A.union(screws, sc)
            blk = A.rbox_y(x - 20.0, x + 20.0, yb - 12.0, yb, z - 14.0, z + 14.0, 4.0)
            A.cut(blk, A.cyly(yb - 13.0, yb + 1.0, x, z, 6.0))
            V.part(asm, 'PRT_SCREW_BLOCK_%d%d' % (sx, sz), blk, 'darkgrey', 'PLA bearing block, 608', printed=True)
    V.part(asm, 'LEAD_SCREWS', screws, 'steel', 'Tr8x8 lead screws')
    car = A.asm('ASM_CARRIAGE')
    V.clear_asm_occurrences(car)
    y0 = P['deck_y0']
    y1 = y0 + P['lf_plate_t']
    X, Z = P['lf_plate_x'], P['lf_plate_z']
    plate = A.rbox_y(-X, X, y0, y1, -Z, Z, 18.0)
    for x0, x1 in ((-205.0, -95.0), (-70.0, 70.0), (95.0, 205.0)):
        for z0, z1 in ((-150.0, -20.0), (20.0, 150.0)):
            A.cut(plate, A.rbox_y(x0, x1, y0 - 1, y1 + 1, z0, z1, 12.0))
    for sx in (-1, 1):                                                  # perimeter ribs
        A.union(plate, A.box(sx * X - (6.0 if sx > 0 else -6.0), sx * X, y0 - 10.0, y1, -Z + 10, Z - 10))
    V.part(car, 'PRT_CARRIAGE_PLATE', plate, 'white', 'PLA, 5 walls, rib-stiffened', printed=True)
    nuts = None
    for sx in (-1, 1):
        for sz in (-1, 1):
            x, z = sx * sx_, sz * sz_
            n = A.cyly(y0 - 14.0, y1 + 3.0, x, z, 11.0)
            A.union(n, A.cyly(y1, y1 + 3.0, x, z, 16.0))
            A.cut(n, A.cyly(y0 - 15.0, y1 + 4.0, x, z, P['lf_screw_d'] / 2.0 + 0.4))
            nuts = n if nuts is None else A.union(nuts, n)
    V.part(car, 'LEAD_NUTS', nuts, 'gold', 'brass flanged lead nuts')
    pins = None
    for sx in (-1, 1):
        x = sx * P['pin_pitch'] / 2.0
        r = P['pin_d'] / 2.0
        p = A.cyly(y0 - 26.0, y0, x, 0.0, r)
        A.union(p, A.cone((x, y0 - 26.0, 0.0), r, (x, y0 - 38.0, 0.0), 3.0))
        A.union(p, A.cyly(y0 - 4.0, y1, x, 0.0, r + 7.0))
        pins = p if pins is None else A.union(pins, p)
    V.part(car, 'MODULE_PINS', pins, 'steel', 'hardened pins with lead-in cone')
    print('ASM_CARRIAGE', [round(v, 1) for v in V.sim_bbox_visible(A.find_occ(A.root(), 'ASM_CARRIAGE'))])
