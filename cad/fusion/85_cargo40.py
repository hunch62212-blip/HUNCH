# 85_cargo40.py - ASM_CARGO40 (v1.9 belly carry): the 40-ft lunar cargo module, 1:cg_scale, shown in the CARRY pose
# (hanging from the lift carriage, axis at cg_D/2 + 4 mm + lf_stroke).  Lies on the ground with no legs: two anti-roll
# runners keep it from rolling and set the 4 mm ground clearance that lets the carriage descend onto the spine pad.
#   CG40_SHELL    cylinder with spine pad on top, 2 anti-roll runners, 2 female socket bores (lead-in cone, 8.4 mm bore, 3 plunger pockets each)
#   CG40_ENDS     gold berthing rings at both ends + 3 docking probes on the +X end face
#   CG40_HATCH    side hatch ring + plaque on the -Z side
#   CG40_PLUNGERS 3 M4 spring plungers per socket: their balls click into the male pin's V-groove (hold ~60 N, pop out above that)
import adsk.core, adsk.fusion
import aegis_cad as A
import math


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
    import math
    P = A.P
    asm = A.asm('ASM_CARGO40')
    L, R = P('cg_L'), P('cg_D') / 2.0
    ya = R + 4.0 + P('lf_stroke')                       # axis height in carry pose
    pad_L, pad_W, pad_h = P('cg_pad_L'), P('cg_pad_W'), P('cg_pad_h')
    px = P('cg_sock_pitch') / 2.0
    y_pad0, y_pad1 = ya + R - 0.0, ya + R + pad_h        # pad stands on the tangent line
    y_saddle = ya + math.sqrt(R * R - (pad_W / 2) ** 2) - 1.0
    sd = P('cg_sock_d')

    _, c = A.fresh_component(asm, 'CG40_SHELL')
    shell = A.cylx(-L / 2, L / 2, ya, 0.0, R)
    A.union(shell, A.box(-pad_L / 2, pad_L / 2, y_saddle, y_pad1, -pad_W / 2, pad_W / 2))
    for sz in (-1, 1):                                   # anti-roll runners
        zc = sz * 35.0
        yb = ya - math.sqrt(R * R - 35.0 ** 2) - 1.0     # inside the shell skin
        A.union(shell, A.box(-L / 2 + 20, L / 2 - 20, ya - R - 4.0, yb + 4.0, zc - 6.0, zc + 6.0))
    for sx in (-1, 1):                                   # female sockets
        x = sx * px
        A.cut(shell, A.cyly(y_pad1 - 28.0, y_pad1 + 0.6, x, 0.0, sd / 2))                 # bore
        A.cut(shell, A.cone((x, y_pad1 - 4.0, 0.0), sd / 2, (x, y_pad1 + 0.01, 0.0), sd / 2 + 3.5))   # lead-in cone
        cut_plunger_holes(shell, x, y_pad1 - 5.0, sx, sd, pad_L, pad_W)
    A.add_body(c, 'CG40_SHELL', shell, 'white', 'cylinder module 1:%.1f, pad + runners + female sockets' % P('cg_scale'))

    _, c = A.fresh_component(asm, 'CG40_PLUNGERS')
    for sx in (1, -1):
        add_plungers(c, sx * px, y_pad1 - 5.0, sx, sd, pad_L, pad_W, '40')

    _, c = A.fresh_component(asm, 'CG40_ENDS')
    for sx, nm in ((1, 'FWD'), (-1, 'AFT')):
        ring = A.cylx(sx * (L / 2 - 8.0), sx * (L / 2), ya, 0.0, R + 1.5)
        A.cut(ring, A.cylx(sx * (L / 2 - 9.0), sx * (L / 2 + 1.0), ya, 0.0, R - 9.0))
        A.add_body(c, 'BERTHING_RING_' + nm, ring, 'gold', 'end berthing ring')
    pr = A.cylx(L / 2, L / 2 + 8.0, ya, 0.0, R - 9.5)
    A.cut(pr, A.cylx(L / 2 - 1, L / 2 + 9.0, ya, 0.0, R - 12.0))
    A.add_body(c, 'HATCH_END_RING', pr, 'darkgrey', 'end hatch ring')
    for k in range(3):
        a = math.radians(90 + 120 * k)
        yy, zz = ya + (R - 20) * math.sin(a), (R - 20) * math.cos(a)
        A.add_body(c, 'DOCK_PROBE_%d' % k, A.cone((L / 2, yy, zz), 3.0, (L / 2 + 10.0, yy, zz), 1.2), 'gold', 'docking probe')

    _, c = A.fresh_component(asm, 'CG40_HATCH')
    hr = A.cylz(-R - 1.5, -R, -110.0, ya, 22.0)
    A.cut(hr, A.cylz(-R - 2.5, -R + 1.0, -110.0, ya, 19.0))
    A.add_body(c, 'SIDE_HATCH_RING', hr, 'gold', 'side hatch ring')
    A.add_body(c, 'SIDE_HATCH_PLAQUE', A.box(-150.0, -70.0, ya + 28.0, ya + 40.0, -R - 0.6, -R), 'darkgrey', 'LUNAR CARGO MODULE 40FT-LOGISTICS-01 plaque')

    print('axis y=%.1f, pad top y=%.1f (plate underside %.1f)' % (ya, y_pad1, P('lf_low_y') + P('lf_stroke')))
