# 25_wheels.py - ASM_WHEELS: 6 x real VEX 4" Anti-Static Traction Wheels (101.64 mm OD x 25.04 mm wide).
import aegis_cad as A
import vex_lib as V


def run(_context: str):
    if not V.doc_ok():
        return
    asm = A.asm('ASM_WHEELS')
    V.clear_asm_occurrences(asm)
    W = V.wheels()
    for k in ('FL', 'FR', 'ML', 'MR', 'RL', 'RR'):
        w = W[k]
        V.import_part(asm, '4 AS Traction, LS Shaft Insert.f3d', 'WHEEL_' + k, A.mat(w['x'], w['y'], w['z']))
    for o in asm.occurrences:
        bb = V.sim_bbox_visible(o)
        if bb:
            print(o.name, 'bbox:', [round(v, 1) for v in bb])
