# 25_wheels.py - ASM_WHEEL_xx: six printed hoop wheels, 130 mm OD x 75 mm (sim wheelR / wheelW / K): an open-window
# hoop band with chevron grousers (the 1:8.16 model of the woven steel hoop tyre), an inboard spoke disc on the motor
# shaft and an outboard lip ring. Driven wheels hide the V5 motor in the drum (20_suspension.py).
import math
import aegis_cad as A
import vex_lib as V

P = V.CFG
N_GROUSER = 18


def wheel_body(parts):
    """Build the wheel at the origin, axis +z, inboard face at z = -w/2 (right-side orientation)."""
    r, hw = P['wh_r'], P['wh_w'] / 2.0
    band = A.tube_z(-hw + 3.0, hw - 3.0, 0, 0, r - 2.6, r - 6.6)
    for k in range(N_GROUSER):
        a = 360.0 * (k + 0.5) / N_GROUSER
        for zc in (-17.0, 17.0):
            win = A.rbox_y(-6.0, 6.0, r - 12.0, r + 1.0, zc - 10.5, zc + 10.5, 2.5)
            A.rot_about(win, 'z', a, (0, 0, 0))
            A.cut(band, win)
    for zc in (-hw + 1.5, hw - 1.5):                        # bead rings
        A.union(band, A.tube_z(zc - 1.5, zc + 1.5, 0, 0, r - 1.5, r - 7.5))
    parts['BAND'] = (band, 'alu', 'printed PETG-CF hoop, 2.4 mm wall')
    gr = None
    for k in range(N_GROUSER):
        a = 360.0 * k / N_GROUSER
        for zs, tilt in ((-1, 12.0), (1, -12.0)):            # chevron: two half-bars
            g = A.box(-2.0, 2.0, r - 3.0, r, 0.0 if zs > 0 else -hw + 1.0, hw - 1.0 if zs > 0 else 0.0)
            A.rot_about(g, 'y', 0.0, (0, 0, 0))
            A.rot_about(g, 'z', a + tilt * 0.25 * zs, (0, 0, 0))
            gr = g if gr is None else A.union(gr, g)
    parts['GROUSERS'] = (gr, 'darkgrey', 'TPU 95A grousers')
    disc = A.cylz(-hw, -hw + 5.0, 0, 0, r - 4.0)
    for k in range(6):
        cut = A.rbox_z(17.0, r - 13.0, -9.0, 9.0, -hw - 1, -hw + 6, 7.0)
        A.rot_about(cut, 'z', 60.0 * k + 30.0, (0, 0, 0))
        A.cut(disc, cut)
    A.union(disc, A.cylz(-hw - 3.0, -hw + 12.0, 0, 0, 15.0))
    A.cut(disc, A.box(-3.3, 3.3, -3.3, 3.3, -hw - 5, -hw + 14))
    for k in range(6):
        a = math.radians(60.0 * k)
        A.union(disc, A.bar_xy((0.0, 0.0), ((r - 6.0) * math.cos(a), (r - 6.0) * math.sin(a)), 6.0, -hw + 5.0, -hw + 8.0))
    parts['DISC'] = (disc, 'orange', 'PLA spoke disc, 5 walls')
    lip = A.tube_z(hw - 4.0, hw, 0, 0, r - 4.0, r - 11.0)
    parts['LIP'] = (lip, 'white', 'PLA lip ring')
    bolts = V.bolt_heads([(10.0 * math.cos(math.radians(60 * k + 30)), 10.0 * math.sin(math.radians(60 * k + 30)), -hw - 3.0)
                          for k in range(6)], 'z', -1, r=2.4, h=1.8)
    parts['BOLTS'] = (bolts, 'black', 'M3 socket caps')
    return parts


def run(_context: str):
    if not V.doc_ok():
        return
    base = wheel_body({})
    W = V.wheels()
    for k in V.WHEEL_KEYS:
        w = W[k]
        asm = A.asm('ASM_WHEEL_' + k)
        V.clear_asm_occurrences(asm)
        for nm, (tb, ap, note) in base.items():
            b = A.copy(tb)
            if w['side'] < 0:
                A.rot_about(b, 'y', 180.0, (0, 0, 0))       # mirror inboard/outboard for the port side
            A.move(b, w['x'], w['y'], w['z'])
            V.part(asm, 'PRT_WHEEL_%s_%s' % (k, nm) if nm not in ('BOLTS',) else 'WHEEL_%s_%s' % (k, nm), b, ap, note,
                   printed=nm in ('BAND', 'DISC', 'LIP', 'GROUSERS'))
    o = A.find_occ(A.root(), 'ASM_WHEEL_FR')
    print('FR', [round(v, 1) for v in V.sim_bbox_visible(o)])
