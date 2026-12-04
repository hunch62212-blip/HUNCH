# 30_rocker_bogie.py - ASM_SUSPENSION: 100% 3D-printed PLA Rocker-Bogie + 608-2RS bearings + top differential crossbar.
# Every PLA link piece is sized/split to fit a 250x250 mm printer bed and uses M4 bolts + heat-set inserts at joints.
import math
import aegis_cad as A
import vex_lib as V

P = V.CFG


def _ang(a, b):
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))


def _lerp(a, b, dist):
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    t = dist / L
    return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)


def _pod_holes(body, wheel_xy, to_piv_xy, z0, z1, s):
    d = A.dir_xy(_ang(wheel_xy, to_piv_xy))
    for dist in (32.0, 64.0):
        q = (wheel_xy[0] + d[0] * dist, wheel_xy[1] + d[1] * dist)
        A.cut(body, A.hole((q[0], q[1], s * z0), (0, 0, s), P['bolt_m4_clr'], z1 - z0 + 1.0, over=1.0))


def _lap_joint(hub_body, arm_body, p_split, dir_deg, w, z0, z1, s, lap=30.0):
    """Bolted stepped lap joint between two PLA link segments (M4 screws + heat-set inserts)."""
    d = A.dir_xy(dir_deg)
    z_mid = (z0 + z1) / 2.0
    p_a = (p_split[0] - d[0] * (lap / 2.0), p_split[1] - d[1] * (lap / 2.0))
    p_b = (p_split[0] + d[0] * (lap / 2.0), p_split[1] + d[1] * (lap / 2.0))
    # Cut upper half of hub and lower half of arm along Z so total thickness stays constant
    A.cut(hub_body, A.bar_xy(p_a, (p_b[0] + d[0] * 12.0, p_b[1] + d[1] * 12.0), w + 2.0, s * z_mid, s * (z1 + 1.0)))
    A.cut(arm_body, A.bar_xy((p_a[0] - d[0] * 12.0, p_a[1] - d[1] * 12.0), p_b, w + 2.0, s * (z0 - 1.0), s * z_mid))
    # Two M4 bolts along Z
    for off in (-9.0, 9.0):
        q = (p_split[0] + d[0] * off, p_split[1] + d[1] * off)
        A.cut(hub_body, A.hole((q[0], q[1], s * z0), (0, 0, s), P['bolt_m4_clr'], z_mid - z0 + 1.0, over=1.0))
        A.cut(arm_body, V.insert_hole((q[0], q[1], s * z1), (0, 0, -s), 'm4'))


def run(_context: str):
    if not V.doc_ok():
        return
    asm = A.asm('ASM_SUSPENSION')
    V.clear_asm_occurrences(asm)

    r = P['wh_r']
    F = (P['wb_x'], r)
    M = (0.0, r)
    R = (-P['wb_x'], r)
    Pv = (P['rb_P_x'], P['rb_P_y'])
    Bv = (P['rb_B_x'], P['rb_B_y'])

    lt, lh = P['rb_link_t'], P['rb_link_h']
    zb0, zb1 = P['rb_bogie_z'] - lt / 2.0, P['rb_bogie_z'] + lt / 2.0     # 147 .. 158
    zr0, zr1 = P['rb_rocker_z'] - lt / 2.0, P['rb_rocker_z'] + lt / 2.0   # 162 .. 173
    drop_z1 = P['rail_outer_z'] + 13.65                                     # 147.0 (outer face of pivot drop)
    brg_w, brg_od, brg_id = P['brg_w'], P['brg_od'], P['brg_id']

    for s, sn in ((1, 'STBD'), (-1, 'PORT')):
        tg = 'R' if s > 0 else 'L'

        # ---- 1. PLA Bogie (split into hub + M arm + R arm so every print < 150 mm) ----
        ang_bm = _ang(Bv, M)
        ang_br = _ang(Bv, R)
        split_m = _lerp(Bv, M, 50.0)
        split_r = _lerp(Bv, R, 50.0)
        hub_end_m = _lerp(Bv, M, 65.0)
        hub_end_r = _lerp(Bv, R, 65.0)
        arm_start_m = _lerp(Bv, M, 35.0)
        arm_start_r = _lerp(Bv, R, 35.0)

        bhub = A.bar_xy(Bv, hub_end_m, lh, s * zb0, s * zb1)
        A.union(bhub, A.bar_xy(Bv, hub_end_r, lh, s * zb0, s * zb1))
        # Bogie pivot boss holding 2 x 608 bearings (145.0 .. 160.5, spacer flush to rocker at 162.0)
        A.union(bhub, A.cylz(s * 145.0, s * 160.5, Bv[0], Bv[1], 17.5))
        A.union(bhub, A.cylz(s * 160.5, s * zr0, Bv[0], Bv[1], 7.0))

        b_arm_m = A.bar_xy(arm_start_m, M, lh, s * zb0, s * zb1)
        b_arm_r = A.bar_xy(arm_start_r, R, lh, s * zb0, s * zb1)
        _lap_joint(bhub, b_arm_m, split_m, ang_bm, lh, zb0, zb1, s)
        _lap_joint(bhub, b_arm_r, split_r, ang_br, lh, zb0, zb1, s)

        V.bearing_seat_cut(bhub, (Bv[0], Bv[1], s * 145.0), (0, 0, s), depth=brg_w, thru_dia=brg_id + 2.0, thru_depth=20.0)
        V.bearing_seat_cut(bhub, (Bv[0], Bv[1], s * 160.5), (0, 0, -s), depth=brg_w, thru_dia=brg_id + 2.0, thru_depth=20.0)
        _pod_holes(b_arm_m, M, Bv, zb0, zb1, s)
        _pod_holes(b_arm_r, R, Bv, zb0, zb1, s)

        _, c = A.fresh_component(asm, 'PRT_BOGIE_HUB_' + tg)
        V.add_pla_body(c, 'BOGIE_HUB_' + sn, bhub, 'orange', 'PLA 6 walls; bogie pivot hub')
        _, c = A.fresh_component(asm, 'PRT_BOGIE_ARM_M_' + tg)
        V.add_pla_body(c, 'BOGIE_ARM_M_' + sn, b_arm_m, 'orange', 'PLA 6 walls; bogie middle arm')
        _, c = A.fresh_component(asm, 'PRT_BOGIE_ARM_R_' + tg)
        V.add_pla_body(c, 'BOGIE_ARM_R_' + sn, b_arm_r, 'orange', 'PLA 6 walls; bogie rear arm')

        # ---- 2. PLA Rocker (split into hub B..P..stub + front arm -> F so every print < 220 mm) ----
        ang_pf = _ang(Pv, F)
        split_f = _lerp(Pv, F, 95.0)
        rhub_end_f = _lerp(Pv, F, 110.0)
        rarm_start_f = _lerp(Pv, F, 80.0)

        rhub = A.bar_xy(Pv, rhub_end_f, lh + 2.0, s * zr0, s * zr1)
        A.union(rhub, A.bar_xy(Pv, Bv, lh + 2.0, s * zr0, s * zr1))
        # Inboard spacer at P from pivot_drop (149.0) to rocker (165.0)
        A.union(rhub, A.cylz(s * drop_z1, s * zr0, Pv[0], Pv[1], 8.0))
        # Differential tie-rod ear above P at x = -12.7, y = 200
        A.union(rhub, A.bar_xy(Pv, (-V.PITCH, 200.0), 16.0, s * zr0, s * zr1))
        A.cut(rhub, A.hole((-V.PITCH, 200.0, s * zr0), (0, 0, s), P['bolt_m4_clr'], lt + 1.0, over=1.0))

        r_arm_f = A.bar_xy(rarm_start_f, F, lh, s * zr0, s * zr1)
        _lap_joint(rhub, r_arm_f, split_f, ang_pf, lh, zr0, zr1, s)

        A.cut(rhub, A.hole((Pv[0], Pv[1], s * drop_z1), (0, 0, s), P['brg_id'], zr1 - drop_z1 + 1.0, over=1.0))
        A.cut(rhub, A.hole((Bv[0], Bv[1], s * zr0), (0, 0, s), P['brg_id'], lt + 1.0, over=1.0))
        _pod_holes(r_arm_f, F, Pv, zr0, zr1, s)

        _, c = A.fresh_component(asm, 'PRT_ROCKER_HUB_' + tg)
        V.add_pla_body(c, 'ROCKER_HUB_' + sn, rhub, 'blue', 'PLA 6 walls; rocker pivot hub + aft arm')
        _, c = A.fresh_component(asm, 'PRT_ROCKER_FWD_' + tg)
        V.add_pla_body(c, 'ROCKER_FWD_' + sn, r_arm_f, 'blue', 'PLA 6 walls; rocker front arm')

        # ---- 3. 608-2RS Bearings & 8 mm Pivot Pins ----
        _, c = A.fresh_component(asm, 'BUY_608_' + tg)
        for nm, zc in (('P_IN', P['rail_outer_z']), ('P_OUT', drop_z1 - brg_w)):
            A.add_body(c, nm, A.tube_z(s * zc, s * (zc + brg_w), Pv[0], Pv[1], brg_od / 2.0, brg_id / 2.0), 'black', '608-2RS')
        for nm, zc in (('B_IN', 145.0), ('B_OUT', 160.5 - brg_w)):
            A.add_body(c, nm, A.tube_z(s * zc, s * (zc + brg_w), Bv[0], Bv[1], brg_od / 2.0, brg_id / 2.0), 'black', '608-2RS')

        _, c = A.fresh_component(asm, 'BUY_PIVOT_SHAFTS_' + tg)
        A.add_body(c, 'ROCKER_PIN_' + sn, A.cylz(s * (P['rail_outer_z'] - 2.0), s * (zr1 + 3.0), Pv[0], Pv[1], brg_id / 2.0), 'steel', 'M8 x 50 bolt')
        A.add_body(c, 'BOGIE_PIN_' + sn, A.cylz(s * 145.0, s * (zr1 + 3.0), Bv[0], Bv[1], brg_id / 2.0), 'steel', 'M8 x 40 bolt')

    # ---- 4. Top PLA Differential Linkage (bridges cleanly above belly lift at x = -12.7 mm) ----
    dx = -V.PITCH
    arch_y = 282.0
    # Left & Right bridge posts (bolted onto side rails at x = -12.7, |z| = 127.0) + top bar (split-friendly)
    for s, sn in ((1, 'STBD'), (-1, 'PORT')):
        tg = 'R' if s > 0 else 'L'
        _, c = A.fresh_component(asm, 'PRT_DIFF_POST_' + tg)
        post = A.rbox_z(dx - 10.0, dx + 10.0, P['rail_y1'], arch_y, s * 115.0, s * 133.35, 3.0)
        A.cut(post, A.hole((dx, P['rail_y1'], s * P['rail_hole_z']), (0, 1, 0), P['bolt_832_clr'], 12.0))
        A.cut(post, V.insert_hole((dx, arch_y, s * 124.0), (0, -1, 0), 'm4'))
        V.add_pla_body(c, 'DIFF_POST_' + sn, post, 'petg', 'PLA 5 walls; differential bridge post')

    _, c = A.fresh_component(asm, 'PRT_DIFF_BRIDGE')
    br = A.rbox_y(dx - 12.0, dx + 12.0, arch_y, arch_y + 10.0, -133.35, 133.35, 3.0)
    # Wait: 266.7 mm > 250 mm bed -> make bridge span z = -132 .. +132? Trim tips flush at +-124 with post overlaps = 248 mm!
    br = A.rbox_y(dx - 12.0, dx + 12.0, arch_y, arch_y + 10.0, -124.0, 124.0, 3.0)
    A.union(br, A.cylx(dx - 14.0, dx + 14.0, arch_y + 5.0, 0.0, 14.0))
    for s in (-1, 1):
        A.cut(br, A.hole((dx, arch_y + 10.0, s * 119.0), (0, -1, 0), P['bolt_m4_clr'], 11.0))
    V.bearing_seat_cut(br, (dx, arch_y + 5.0, 0.0), (1, 0, 0), depth=brg_w, thru_dia=brg_id + 2.0, thru_depth=30.0)
    V.add_pla_body(c, 'DIFF_BRIDGE', br, 'petg', 'PLA 5 walls; 248 mm bridge clear of lift belt')

    # Pivoting Differential Equalizer Bar (spins about X at (dx, arch_y + 5, 0)) + 2 Pushrods down to Rockers
    _, c = A.fresh_component(asm, 'PRT_DIFF_BAR')
    hub = A.cylx(dx - 24.0, dx - 12.0, arch_y + 5.0, 0.0, 12.0)
    A.union(hub, A.box(dx - 24.0, dx - 14.0, arch_y - 3.0, arch_y + 13.0, -45.0, 45.0))
    for sz in (-32.0, 32.0):
        A.cut(hub, V.insert_hole((dx - 24.0, arch_y + 5.0, sz), (1, 0, 0), 'm3'))
    V.add_pla_body(c, 'DIFF_BAR_HUB', hub, 'yellow', 'PLA 5 walls')
    for s, sn in ((1, 'STBD'), (-1, 'PORT')):
        arm = A.rbox_z(dx - 32.0, dx - 24.0, arch_y - 3.0, arch_y + 13.0, s * 20.0, s * 160.0, 3.0)
        A.cut(arm, A.hole((dx - 32.0, arch_y + 5.0, s * 32.0), (1, 0, 0), P['bolt_m3_clr'], 9.0))
        A.cut(arm, A.hole((dx - 32.0, arch_y + 5.0, s * 153.0), (1, 0, 0), P['bolt_m4_clr'], 9.0))
        V.add_pla_body(c, 'DIFF_BAR_ARM_' + sn, arm, 'yellow', 'PLA 5 walls')

    for s, sn in ((1, 'STBD'), (-1, 'PORT')):
        _, c = A.fresh_component(asm, 'PRT_DIFF_ROD_' + ('R' if s > 0 else 'L'))
        rod = A.bar_xy((dx, 200.0), (dx, arch_y + 5.0), 12.0, s * 149.0, s * 157.0)
        A.union(rod, A.box(dx - 24.0, dx + 6.0, arch_y - 2.0, arch_y + 12.0, s * 149.0, s * 157.0))
        A.union(rod, A.cylz(s * 157.0, s * zr0, dx, 200.0, 6.0))
        A.cut(rod, A.hole((dx, 200.0, s * 149.0), (0, 0, s), P['bolt_m4_clr'], zr0 - 149.0 + 1.0))
        A.cut(rod, V.insert_hole((dx - 24.0, arch_y + 5.0, s * 153.0), (1, 0, 0), 'm4'))
        V.add_pla_body(c, 'DIFF_ROD_' + sn, rod, 'yellow', 'PLA 5 walls; differential tie rod')

    for o in asm.occurrences:
        bb = V.sim_bbox_visible(o)
        if bb:
            d = sorted((bb[1] - bb[0], bb[3] - bb[2], bb[5] - bb[4]), reverse=True)
            print(o.name, 'dims:', [round(v, 1) for v in d])
