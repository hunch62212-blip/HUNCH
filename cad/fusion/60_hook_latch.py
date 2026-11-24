# 60_hook_latch.py - link 3 of both arms: PRT_HOOK_x (trunnion hook, mouth up: 45 deg -r flank + approach ramp on the +r side,
# 30 deg lead-in cheeks, seat-switch pocket, MG90S latch cage + pocket on a low chin, gate stop pin), PRT_LATCH_GATE_x (inverted L:
# low pivot, bar 1 mm over the trunnion, opens down / CCW), BUY_LATCH_SERVO_x.  Frame: origin = wrist axis, +x along the forearm.  The V seat sits hook_off ahead of the wrist.
import math
import adsk.core, adsk.fusion
import aegis_cad as A

def run(_context: str):
    if not A.doc_ok():
        return
    P = A.P
    ar = A.arm_layers()
    g = A.hook_geom()
    ho, yA, rt = g['ho'], g['yA'], g['rt']
    tanc = g['tan_c']; th = g['throat']; yt = g['y_throat']
    mats, E, W = A.link_mats(A.arm_pose_q('stow'))
    px, py = g['pivot']
    by = g['bar_y']                                  # gate bar centre height (latch_gap over the trunnion)
    hook_d = ar['hook']; gate_d = ar['gate']
    c = P('clr_slip')
    bc = P('horn_bc') / 2.0
    ytop = 24.0
    for side, asm_name in ((1, 'ASM_ARM_R'), (-1, 'ASM_ARM_L')):
        s = side; tag = 'R' if s > 0 else 'L'
        asm = A.asm(asm_name)
        _, comp = A.fresh_component(asm, 'PRT_HOOK_' + tag, mats[2])
        z0, z1 = s * hook_d[0], s * hook_d[1]
        # plate: block + horn boss
        hk = A.rbox_z(-15, ho + 48, -24, ytop, z0, z1, 8.0)
        A.union(hk, A.rbox_z(ho + 30, px + 27, py - 12.0, py + 10.5, z0, z1, 6.0))   # FUSION2: chin under the low MG90S cage
        A.union(hk, A.cylz(z0, z1, 0, 0, 16.0))
        # V-seat + cheeks cut (convex pieces, CCW for poly_prism_z): V wedge, then the flared lead-in cheeks
        zc0, zc1 = min(z0, z1) - 1, max(z0, z1) + 1
        A.cut(hk, A.poly_prism_z([(ho, yA), (ho + th, yt), (ho - th, yt)], zc0, zc1))
        ych = ytop + 6
        A.cut(hk, A.poly_prism_z([(ho - th, yt), (ho + th, yt), (ho + th + (ych - yt) * tanc, ych), (ho - th - (ych - yt) * tanc, ych)], zc0, zc1))
        # FUSION2: the sim grasps along a straight joint-space line from preGrasp (preFwd 30 behind, preBelow 20 under the trunnion), so
        # the +r flank becomes an approach ramp of slope preBelow / preFwd (1.5 mm under the seated trunnion, about 2 mm under the
        # approach path) and the +r top is flat at top_pos (was 24: the preGrasp trunnion sat 10 mm inside it).  The -r top drops to
        # top_neg so the 30 mm releaseDrop clears it by 3.5 mm before the releaseSlide drags the trunnion across.
        m, cr = g['ramp_m'], g['ramp_c']
        dr = (cr + yA) / (1.0 + m)                       # ramp meets the -r flank h = -(r - ho) + yA at r = ho + dr
        r_e = ho + (g['top_pos'] + cr) / m              # ramp reaches top_pos
        A.cut(hk, A.poly_prism_z([(ho + dr, yA - dr), (r_e, g['top_pos']), (r_e, ych + 0.5), (ho, yA)], zc0, zc1))
        A.cut(hk, A.box(r_e - 0.5, px + 40.0, g['top_pos'], ych + 1.0, zc0, zc1))
        A.cut(hk, A.box(-40.0, ho - th - 4.0, g['top_neg'], ych + 1.0, zc0, zc1))
        # horn bolt circle + shaft hole
        A.cut(hk, A.cylz(min(z0, z1) - 1, max(z0, z1) + 1, 0, 0, 4.2))
        for k in range(int(P('horn_holes'))):
            a = math.pi / 2 * k
            A.cut(hk, A.cylz(min(z0, z1) - 1, max(z0, z1) + 1, bc * math.cos(a), bc * math.sin(a), P('bolt_m3_clr') / 2))
        # latch servo: shaft at the pivot, body toward +x, cap between cage walls, bulk in the housing
        sol, pocket, ledge, pts = A.servo_cradle('mic', px, py, ar['hsrv'][0], 1, s, 1, ar['hsrv'][1] + 8.0)
        sp = A.servo_spec('mic')
        A.union(hk, sol)
        A.cut(hk, pocket)
        xc = px + (sp['L'] - 2 * sp['off']) / 2.0
        for ysd in (-1, 1):                                   # cage walls from the plate to the housing
            A.union(hk, A.box(xc - sp['fl'] / 2 - 3, xc + sp['fl'] / 2 + 3, py + ysd * (sp['W'] / 2 + c) + (0 if ysd > 0 else -3), py + ysd * (sp['W'] / 2 + c) + (3 if ysd > 0 else 0), z1, s * ledge))
        A.cut(hk, A.cylz(min(z0, z1) - 1, max(z0, z1) + 1, px, py, 5.4))     # gate boss passes the plate
        # seat-switch pocket under the apex
        # FUSION2: stop pin 0.2 mm off the gate leg's +r face: the gate opens CCW (A.GATE_OPEN_DEG, bar down under the hook); a trunnion
        # pushing up on the closed bar turns it CW into this pin instead of back-driving the MG90S
        A.union(hk, A.cylz(z0 + s * 0.1, s * (gate_d[0] - 2.0), g['stop'][0], g['stop'][1], 2.5))
        A.cut(hk, A.box(ho - 6.5, ho + 6.5, yA - 15.0, yA - 8.5, z1 + s * 1.0, z1 - s * 4.0))
        A.cut(hk, A.insert_hole((ho, yA - 11.5, z1), (0, 0, -s), 'm25'))
        A.add_body(comp, 'HOOK_' + tag, hk, 'yellow', 'PETG 5 walls, 60% infill; print flat')
        # ---- gate (pivot frame, closed pose) ------------------------------------------------------------
        glen = (px - (ho - th - 4.0))
        _, comp = A.fresh_component(asm, 'PRT_LATCH_GATE_' + tag, mats[2])
        gt = P('gate_t')
        gz0, gz1 = s * gate_d[0], s * gate_d[1]
        gate = A.box(px - glen, px + 6, by - gt / 2, by + gt / 2, gz0, gz1)                 # bar over the trunnion
        A.union(gate, A.box(px - 6, px + 6, py, by + gt / 2, gz0, gz1))                     # FUSION2: leg down to the low pivot
        A.union(gate, A.cylz(gz0, gz1, px, py, 8.0))
        A.union(gate, A.cylz(s * gate_d[1], s * (hook_d[1] + 0.1), px, py, 5.0))           # boss through the plate
        # FUSION2: spline socket for the MG90S output (the stylised 6 mm stub, 4 mm deep; print it 4.7 mm with the 25T profile
        # or glue in a trimmed horn) + M2 horn-screw clearance and a head counterbore on the inner face (was an M3 hole the stub hit)
        hs0 = ar['hsrv'][0]
        A.cut(gate, A.cylz(s * (hs0 - 4.3), s * (hook_d[1] + 0.2), px, py, 3.0))
        A.cut(gate, A.cylz(gz0 - s * 1.0, s * (hs0 - 4.0), px, py, 1.1))
        A.cut(gate, A.cylz(gz0 - s * 1.0, gz0 + s * 1.4, px, py, 2.1))
        A.union(gate, A.cylz(gz0, gz1, px - glen, by, gt / 2))
        A.add_body(comp, 'LATCH_GATE_' + tag, gate, 'red', 'PETG; over-centre stop on the hook')
        _, comp = A.fresh_component(asm, 'BUY_LATCH_SERVO_' + tag, mats[2])
        sv, _i = A.servo_model('mic', px, py, ar['hsrv'][0], 1, s, 1)
        A.add_body(comp, 'SERVO_LATCH_' + tag, sv, 'buy', 'MG90S [VERIFY]')
        for nm in ('PRT_HOOK_', 'PRT_LATCH_GATE_'):
            A.report(A.find_occ(asm, nm + tag).component)
