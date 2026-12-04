# 85_cargo.py - ASM_CARGO40 & ASM_CARGO20: 1:21.77 belly-carry cargo modules matching the VEX lift plate.
import math
import aegis_cad as A
import vex_lib as V

P = V.CFG


def _plunger_dirs(sx):
    return ((0.0, 1.0), (0.0, -1.0), (float(sx), 0.0))


def _cut_plunger_holes(body, x, y, sx, sd, pad_L, pad_W):
    for dx, dz in _plunger_dirs(sx):
        ln = (pad_W / 2.0 + 1.0) if dx == 0.0 else (pad_L / 2.0 - abs(x) + 1.0)
        if dx == 0.0:
            A.cut(body, A.cylz(0.0, dz * ln, x, y, 2.0))
        else:
            A.cut(body, A.cylx(x, x + dx * ln, y, 0.0, 2.0))


def _add_plungers(c, x, y, sx, sd, pad_L, pad_W, tag):
    rb = 1.5
    for k, (dx, dz) in enumerate(_plunger_dirs(sx)):
        ln = (pad_W / 2.0 + 1.0) if dx == 0.0 else (pad_L / 2.0 - abs(x) + 1.0)
        r_ball = sd / 2.0 - 0.8 + rb
        r_body = r_ball + 1.6
        if dx == 0.0:
            body = A.cylz(dz * r_body, dz * (ln - 1.0), x, y, 1.9)
            A.union(body, A.sphere((x, y, dz * r_ball), rb))
        else:
            body = A.cylx(x + dx * r_body, x + dx * (ln - 1.0), y, 0.0, 1.9)
            A.union(body, A.sphere((x + dx * r_ball, y, 0.0), rb))
        A.add_body(c, 'PLUNGER_%s_%s%d' % (tag, 'F' if sx > 0 else 'A', k), body, 'steel', 'M4 spring plunger')


def run(_context: str):
    if not V.doc_ok():
        return
    pad_L, pad_W, pad_h = P['cg_pad_L'], P['cg_pad_W'], P['cg_pad_h']
    px = P['cg_sock_pitch'] / 2.0
    sd = P['cg_sock_d']
    y_pad1 = P['lf_low_y'] + P['lf_stroke']     # matches carriage plate underside (193.2 mm)

    # ---- 40-ft module (cylinder) ----
    asm40 = A.asm('ASM_CARGO40')
    V.clear_asm_occurrences(asm40)
    L, R = P['cg_L'], P['cg_D'] / 2.0
    ya = y_pad1 - pad_h - R
    y_saddle = ya + math.sqrt(R * R - (pad_W / 2.0) ** 2) - 1.0

    _, c = A.fresh_component(asm40, 'CG40_SHELL')
    shell = A.cylx(-L / 2, L / 2, ya, 0.0, R)
    A.union(shell, A.box(-pad_L / 2, pad_L / 2, y_saddle, y_pad1, -pad_W / 2, pad_W / 2))
    for sz in (-1, 1):
        zc = sz * 35.0
        yb = ya - math.sqrt(R * R - 35.0 ** 2) - 1.0
        A.union(shell, A.box(-L / 2 + 20, L / 2 - 20, ya - R - 4.0, yb + 4.0, zc - 6.0, zc + 6.0))
    for sx in (-1, 1):
        x = sx * px
        A.cut(shell, A.cyly(y_pad1 - 28.0, y_pad1 + 0.6, x, 0.0, sd / 2.0))
        A.cut(shell, A.cone((x, y_pad1 - 4.0, 0.0), sd / 2.0, (x, y_pad1 + 0.01, 0.0), sd / 2.0 + 3.5))
        _cut_plunger_holes(shell, x, y_pad1 - 5.0, sx, sd, pad_L, pad_W)
    V.add_pla_body(c, 'CG40_SHELL', shell, 'white', '40-ft cargo module 1:21.77')

    _, c = A.fresh_component(asm40, 'CG40_PLUNGERS')
    for sx in (1, -1):
        _add_plungers(c, sx * px, y_pad1 - 5.0, sx, sd, pad_L, pad_W, '40')

    # ---- 20-ft module (box, hidden by default so 40-ft displays cleanly) ----
    asm20 = A.asm('ASM_CARGO20')
    V.clear_asm_occurrences(asm20)
    s = P['cg_scale']
    L2, W2, H2 = 6096.0 / s, 2438.0 / s, 2591.0 / s
    y0 = 4.0 + P['lf_stroke']
    y1 = y0 + H2
    _, c = A.fresh_component(asm20, 'CG20_BOX')
    bx = A.rbox_y(-L2 / 2, L2 / 2, y0, y1, -W2 / 2, W2 / 2, 1.5)
    A.union(bx, A.box(-pad_L / 2, pad_L / 2, y1 - 1.0, y_pad1, -pad_W / 2, pad_W / 2))
    for sz in (-1, 1):
        A.union(bx, A.box(-L2 / 2 + 10, L2 / 2 - 10, y0 - 4.0, y0 + 1.0, sz * 35.0 - 6.0, sz * 35.0 + 6.0))
    for sx in (-1, 1):
        x = sx * px
        A.cut(bx, A.cyly(y_pad1 - 28.0, y_pad1 + 0.6, x, 0.0, sd / 2.0))
        A.cut(bx, A.cone((x, y_pad1 - 4.0, 0.0), sd / 2.0, (x, y_pad1 + 0.01, 0.0), sd / 2.0 + 3.5))
        _cut_plunger_holes(bx, x, y_pad1 - 5.0, sx, sd, pad_L, pad_W)
    V.add_pla_body(c, 'CG20_BOX', bx, 'orange', '20-ft ISO cargo module 1:21.77')

    _, c = A.fresh_component(asm20, 'CG20_PLUNGERS')
    for sx in (1, -1):
        _add_plungers(c, sx * px, y_pad1 - 5.0, sx, sd, pad_L, pad_W, '20')

    # Hide ASM_CARGO20 occurrence at root so both modules don't overlap in the viewport
    for o in A.root().occurrences:
        if o.component.name == 'ASM_CARGO20':
            o.isLightBulbOn = False
    print('cargo pad top y=%.1f (plate underside %.1f)' % (y_pad1, y_pad1))
