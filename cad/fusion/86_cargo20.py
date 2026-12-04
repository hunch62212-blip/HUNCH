# 86_cargo20.py - ASM_CARGO20 (v1.9 belly carry): the 20-ft box module at the SAME 1:cg_scale as the 40-ft cylinder.
# Same spine-pad interface (pad 240 x 64, 2 female sockets at +-cg_sock_pitch/2), so one carriage lifts both:
# a riser block lifts the pad top to the same height as the 40-ft pad (pad top = cg_D + 4 + cg_pad_h + stroke in carry pose).
# Shown in the CARRY pose, like 85_cargo40.py.  20 ft = 6.096 x 2.438 x 2.591 m -> /cg_scale.
import adsk.core, adsk.fusion
import aegis_cad as A


def plunger_dirs(sx):
    return ((0.0, 1.0), (0.0, -1.0), (float(sx), 0.0))      # (dx, dz): +z, -z and outward along x

def cut_plunger_holes(body, x, y, sx, sd, pad_L, pad_W):
    for dx, dz in plunger_dirs(sx):
        ln = (pad_W / 2.0 + 1.0) if dx == 0.0 else (pad_L / 2.0 - abs(x) + 1.0)
        if dx == 0.0:
            A.cut(body, A.cylz(0.0, dz * ln, x, y, 2.0))
        else:
            A.cut(body, A.cylx(x, x + dx * ln, y, 0.0, 2.0))

def add_plungers(c, x, y, sx, sd, pad_L, pad_W, tag):
    rb = 1.5
    for k, (dx, dz) in enumerate(plunger_dirs(sx)):
        ln = (pad_W / 2.0 + 1.0) if dx == 0.0 else (pad_L / 2.0 - abs(x) + 1.0)
        r_ball = sd / 2.0 - 0.8 + rb                               # ball protrudes 0.8 mm into the bore (= groove depth)
        r_body = r_ball + 1.6
        if dx == 0.0:
            body = A.cylz(dz * r_body, dz * (ln - 1.0), x, y, 1.9)
            A.union(body, A.sphere((x, y, dz * r_ball), rb))
        else:
            body = A.cylx(x + dx * r_body, x + dx * (ln - 1.0), y, 0.0, 1.9)
            A.union(body, A.sphere((x + dx * r_ball, y, 0.0), rb))
        A.add_body(c, 'PLUNGER_%s_%s%d' % (tag, 'F' if sx > 0 else 'A', k), body, 'steel', 'M4 spring plunger, hardened ball, ~15-20 N each [ASSUMED]; 3 per socket')

def run(_context: str):
    if not A.doc_ok():
        return
    P = A.P
    asm = A.asm('ASM_CARGO20')
    s = P('cg_scale')
    L, W, H = 6096.0 / s, 2438.0 / s, 2591.0 / s
    skid = 4.0
    y0 = skid + P('lf_stroke')                            # box floor in carry pose
    y1 = y0 + H
    pad_L, pad_W, pad_h = P('cg_pad_L'), P('cg_pad_W'), P('cg_pad_h')
    y_pad1 = P('cg_D') + 4.0 + pad_h + P('lf_stroke')     # same as the 40-ft pad top
    px = P('cg_sock_pitch') / 2.0
    sd = P('cg_sock_d')

    _, c = A.fresh_component(asm, 'CG20_BOX')
    box = A.rbox_y(-L / 2, L / 2, y0, y1, -W / 2, W / 2, 1.5)
    A.union(box, A.box(-pad_L / 2, pad_L / 2, y1 - 1.0, y_pad1, -pad_W / 2, pad_W / 2))             # riser + pad
    for sz in (-1, 1):                                                                              # skids
        A.union(box, A.box(-L / 2 + 10, L / 2 - 10, y0 - skid, y0 + 1.0, sz * 35.0 - 6.0, sz * 35.0 + 6.0))
    for sx in (-1, 1):
        x = sx * px
        A.cut(box, A.cyly(y_pad1 - 28.0, y_pad1 + 0.6, x, 0.0, sd / 2))
        A.cut(box, A.cone((x, y_pad1 - 4.0, 0.0), sd / 2, (x, y_pad1 + 0.01, 0.0), sd / 2 + 3.5))
        cut_plunger_holes(box, x, y_pad1 - 5.0, sx, sd, pad_L, pad_W)
    # corrugation: 2 mm ribs on the long sides
    n = 24
    for k in range(n):
        xr = -L / 2 + 8.0 + k * (L - 16.0) / (n - 1)
        for sz in (-1, 1):
            A.union(box, A.box(xr - 1.0, xr + 1.0, y0 + 4.0, y1 - 4.0, sz * W / 2, sz * (W / 2 + 1.0)))
    A.add_body(c, 'CG20_BOX', box, 'orange', '20-ft ISO-style box 1:%.1f, riser + pad + female sockets' % s)

    _, c = A.fresh_component(asm, 'CG20_CASTINGS')
    for sx in (-1, 1):
        for sz in (-1, 1):
            for yy, nm in ((y0, 'B'), (y1 - 5.0, 'T')):
                A.add_body(c, 'CORNER_%s%s%s' % ('F' if sx > 0 else 'A', 'S' if sz > 0 else 'P', nm),
                           A.box(sx * L / 2, sx * (L / 2 - 6.0), yy, yy + 5.0, sz * W / 2, sz * (W / 2 - 6.0)), 'darkgrey', 'corner casting')

    _, c = A.fresh_component(asm, 'CG20_PLUNGERS')
    for sx in (1, -1):
        add_plungers(c, sx * px, y_pad1 - 5.0, sx, sd, pad_L, pad_W, '20')
    print('20ft: %.0f x %.0f x %.0f mm, floor y %.1f, top %.1f, pad top %.1f' % (L, W, H, y0, y1, y_pad1))
