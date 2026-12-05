# 60_wiring.py - V5 smart cables and power leads. Body runs (brain -> deck edge -> down the A-frame spine) live in
# ASM_WIRING; the runs along the rocker and bogie arms live in those assemblies so they move with the links.
import aegis_cad as A
import vex_lib as V

P = V.CFG
R = 2.2


class Bundle:
    """Several cable bodies in one component (disjoint temp bodies cannot be unioned)."""
    def __init__(self):
        self.bodies = []

    def add(self, b):
        self.bodies.append(b)

    def commit(self, parent, name, appear, note):
        _o, c = A.fresh_component(parent, name)
        for i, b in enumerate(self.bodies):
            A.add_body(c, '%s_%d' % (name, i), b, appear, note)


def run(_context: str):
    if not V.doc_ok():
        return
    asm = A.asm('ASM_WIRING')
    V.clear_asm_occurrences(asm)
    yt = P['deck_y1']
    W = V.wheels()
    Pp = (P['rb_P_x'], P['rb_P_y'])
    Bp = (P['rb_B_x'], P['rb_B_y'])
    body = Bundle()
    for sn, s in V.SIDES:
        zo = s * (P['frame_z1'] + 16.0)
        for k, dz in enumerate((-3.0, 3.0)):
            pts = [(150.0, yt + 10.0, -75.0 + 20.0 * k), (90.0, yt + 6.0, s * 150.0), (14.0, yt + 4.0, s * (P['deck_z'] - 20.0)),
                   (14.0 + 4 * k, yt - 2.0, zo + dz), (14.0 + 4 * k, 230.0, zo + dz), (10.0 + 4 * k, 205.0, s * (P['rocker_z1'] + 6.0))]
            body.add(V.polyline(pts, R))
        for sx in (-1, 1):                                           # lift motor leads
            c = V.polyline([(150.0, yt + 10.0, -75.0), (sx * 210.0, yt + 8.0, s * 140.0), (sx * 240.0, yt + 40.0, s * P['lf_screw_z'])], R)
            body.add(c)
        # sensor leads
        body.add(V.polyline([(200.0, yt + 10.0, -60.0), (230.0, yt + 3.0, s * 200.0), (235.0, 540.0, s * (P['deck_z'] + 8.0))], R))
    body.add(V.polyline([(150.0, yt + 10.0, -40.0), (60.0, yt + 4.0, 0.0), (-150.0, yt + 4.0, 0.0), (-288.0, 540.0, 0.0)], R))
    body.add(V.polyline([(240.0, yt + 10.0, 0.0), (262.0, yt + 20.0, 10.0), (262.0, yt + 160.0, 10.0)], 1.6))
    body.commit(asm, 'V5_CABLES_BODY', 'black', 'V5 smart cables')
    pw = Bundle()
    pw.add(V.polyline([(-182.0, yt + 12.0, 46.0), (-60.0, yt + 4.0, 0.0), (110.0, yt + 4.0, -40.0), (118.0, yt + 12.0, -60.0)], 2.8))
    pw.add(V.polyline([(-182.0, yt + 12.0, 98.0), (-190.0, yt + 10.0, 120.0)], 2.8))
    pw.commit(asm, 'POWER_LEADS', 'red', 'battery leads')
    # ---- link runs: ride 15 mm above the channels, zip-tied ----
    for sn, s in V.SIDES:
        zr = s * (P['rocker_z1'] + 5.0)
        F = W['F' + sn]
        c = Bundle()
        c.add(V.polyline([(10.0, 205.0, zr), (40.0, Pp[1] + 6.0, zr), (F['x'] - 40.0, F['y'] + 36.0, zr), (F['x'] - 16.0, F['y'] + 22.0, s * (P['rocker_z1'] - 2.0))], R))
        c.add(V.polyline([(-10.0, Pp[1] + 10.0, zr), (Bp[0] + 18.0, Bp[1] + 26.0, zr), (Bp[0], Bp[1] + 22.0, s * (P['bogie_z1'] + 4.0))], R))
        c.commit(A.asm('ASM_ROCKER_' + sn), 'V5_CABLE_ROCKER_' + sn, 'black', 'V5 smart cable')
        zb = s * (P['bogie_z0'] - 4.0)
        Rw = W['R' + sn]
        c = V.polyline([(Bp[0], Bp[1] + 22.0, zb), (Bp[0] - 30.0, Bp[1] + 6.0, zb), (Rw['x'] + 34.0, Rw['y'] + 30.0, zb), (Rw['x'] + 14.0, Rw['y'] + 22.0, zb)], R)
        V.part(A.asm('ASM_BOGIE_' + sn), 'V5_CABLE_BOGIE_' + sn, c, 'black', 'V5 smart cable')
    print('wiring done')
