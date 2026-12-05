# 85_cargo.py - ASM_CARGO: the 12.192 m x 3.0 m module at 1:8.16 (1494 x 367.6 mm), shown carried (axis at
# LIFT_DERIVED.axisCarried / K) for the tunnel and lift fit checks in 99_verify.py. Not exported to the sim.
import aegis_cad as A
import vex_lib as V

P = V.CFG
AXIS_CARRIED = 2.282 * 1000.0 / V.K


def run(_context: str):
    if not V.doc_ok():
        return
    asm = A.asm('ASM_CARGO')
    V.clear_asm_occurrences(asm)
    L, r = P['cg_L'] / 2.0, P['cg_D'] / 2.0
    y = AXIS_CARRIED
    hull = A.cylx(-L, L, y, 0.0, r)
    for k in range(-5, 6):
        A.union(hull, A.cylx(k * 130.0 - 4.0, k * 130.0 + 4.0, y, 0.0, r + 2.0))
    V.part(asm, 'CG_MODULE', hull, 'white', 'module dummy')
    pad = A.box(-P['pin_pitch'] / 2.0 - 40.0, P['pin_pitch'] / 2.0 + 40.0, y + r - 4.0, y + r + P['cg_pad_h'], -40.0, 40.0)
    for sx in (-1, 1):
        A.cut(pad, A.cyly(y + r, y + r + 40.0, sx * P['pin_pitch'] / 2.0, 0.0, P['pin_d'] / 2.0 + 0.5))
    V.part(asm, 'CG_SPINE_PAD', pad, 'grey', 'spine pad with pin sockets')
    print('cargo top', round(y + r + P['cg_pad_h'], 1), 'carriage underside', P['deck_y0'])
