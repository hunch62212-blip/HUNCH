# 55_lift.py - ASM_LIFT: Belly cargo lift driven by a real VEX V5 11W Smart Motor + GT2 belt + 4 x T8x2 lead screws.
import aegis_cad as A
import vex_lib as V

P = V.CFG


def run(_context: str):
    if not V.doc_ok():
        return
    asm = A.asm('ASM_LIFT')
    V.clear_asm_occurrences(asm)

    cx, cz = P['lf_col_x'], P['lf_col_z']   # 50.8, 76.2 (exact 12.7 mm VEX pitch holes!)
    pt, PL, PW = P['lf_plate_t'], P['lf_plate_L'], P['lf_plate_W']
    y_lo = P['lf_low_y']
    y_up = y_lo + P['lf_stroke']              # 193.2 mm plate underside in CARRY pose
    deck_y = P['deck_y']                      # 242.59 mm (top of cross rails)
    sd = P['lf_screw_d']
    px = P['cg_sock_pitch'] / 2.0             # 100.0 mm
    stem_r = P['pn_stem_d'] / 2.0
    plen = P['pn_len']

    # ---- Carriage plate (300 x 170 x 5 mm, waist notch at x=-45..20 on -Z side to clear V5 Lift Motor) ----
    _, c = A.fresh_component(asm, 'BUY_LIFT_PLATE')
    plate = A.rbox_y(-PL / 2, PL / 2, y_up, y_up + pt, -PW / 2, PW / 2, 8.0)
    A.cut(plate, A.box(-45.0, 20.0, y_up - 1.0, y_up + pt + 1.0, -PW / 2 - 1.0, -76.0))
    for sx in (-1, 1):
        for sz in (-1, 1):
            A.cut(plate, A.hole((sx * cx, y_up + pt, sz * cz), (0, -1, 0), sd + 1.0, pt))
        A.cut(plate, A.hole((sx * px, y_up + pt, 0.0), (0, -1, 0), P['pn_stem_d'] + 0.2, pt))
    A.add_body(c, 'LIFT_PLATE', plate, 'alu', '5 mm 5052 aluminium, laser cut; 4 brass T8 nuts, 2 male pins')

    # ---- Male pins (2 x stainless 8 mm pins with V-groove for spring plungers) ----
    _, c = A.fresh_component(asm, 'BUY_MALE_PIN')
    for sx, nm in ((1, 'FWD'), (-1, 'AFT')):
        x = sx * px
        y_tip = y_up - plen
        y_g = y_up - 5.0
        pin = A.cone((x, y_tip, 0.0), 1.5, (x, y_tip + 3.0, 0.0), stem_r)
        A.union(pin, A.cyly(y_tip + 3.0, y_g - 0.8, x, 0.0, stem_r))
        A.union(pin, A.cone((x, y_g - 0.8, 0.0), stem_r, (x, y_g, 0.0), stem_r - 0.8))
        A.union(pin, A.cone((x, y_g, 0.0), stem_r - 0.8, (x, y_g + 0.8, 0.0), stem_r))
        A.union(pin, A.cyly(y_g + 0.8, y_up + pt + 6.0, x, 0.0, stem_r))
        A.add_body(c, 'MALE_PIN_' + nm, pin, 'steel', '316 stainless 8 mm pin with 45 deg V-groove')

    # ---- 4 x T8x2 Lead screws, nuts, flanged bearings, GT2 20T pulleys ----
    belt_y0 = deck_y + 10.0                   # 252.6 mm
    rod_top = belt_y0 + 12.0
    _, c = A.fresh_component(asm, 'BUY_LEAD_SCREW')
    _, cn = A.fresh_component(asm, 'BUY_LIFT_NUT_BEARING')
    _, cp = A.fresh_component(asm, 'BUY_LIFT_PULLEY')
    for sx in (-1, 1):
        for sz in (-1, 1):
            x, z = sx * cx, sz * cz
            nm = ('F' if sx > 0 else 'A') + ('S' if sz > 0 else 'P')
            A.add_body(c, 'SCREW_' + nm, A.cyly(y_lo, rod_top, x, z, sd / 2.0), 'steel', 'T8 x 2 single-start lead screw')
            nut = A.cyly(y_up + pt, y_up + pt + 8.0, x, z, 11.0)
            A.cut(nut, A.cyly(y_up + pt - 1, y_up + pt + 9.0, x, z, sd / 2.0 + 0.1))
            A.add_body(cn, 'NUT_' + nm, nut, 'gold', 'brass flange nut T8x2')
            brg = A.cyly(deck_y, deck_y + 8.0, x, z, 11.0)
            A.cut(brg, A.cyly(deck_y - 1, deck_y + 9.0, x, z, sd / 2.0 + 0.1))
            A.add_body(cn, 'BEARING_' + nm, brg, 'darkgrey', 'flanged bearing 8x22 bolted to VEX cross rail')
            pul = A.cyly(belt_y0 - 1.0, belt_y0 + 7.0, x, z, 10.0)
            A.cut(pul, A.cyly(belt_y0 - 2, belt_y0 + 8.0, x, z, sd / 2.0 + 0.1))
            A.add_body(cp, 'PULLEY_' + nm, pul, 'alu', 'GT2 20T pulley')

    # ---- Closed GT2 Belt + VEX V5 11W Lift Motor + PLA Side-Rail Bracket ----
    _, cb = A.fresh_component(asm, 'BUY_LIFT_BELT')
    bt, bh = 1.5, 6.0
    xo, zo = cx + 11.6, cz + 11.6             # 62.4, 87.8
    belt = A.box(-xo, xo, belt_y0, belt_y0 + bh, zo - bt, zo)
    A.union(belt, A.box(-xo, xo, belt_y0, belt_y0 + bh, -zo, -zo + bt),
            A.box(xo - bt, xo, belt_y0, belt_y0 + bh, -zo, zo), A.box(-xo, -xo + bt, belt_y0, belt_y0 + bh, -zo, zo))
    A.add_body(cb, 'GT2_BELT', belt, 'rubber', 'GT2 6 mm closed loop belt')

    # V5 Lift Motor upright on Port side: shaft at (x = 0.0, z = -96.0) -> pulley engages -Z belt face (-87.8)!
    # Local motor shaft in SIM identity is at (12.7, 44.2, 0.0); motor center x = -12.7, z = -96.0, output face y = deck_y (242.6)
    sh_x, sh_z = 0.0, -96.0
    V.import_part(asm, 'V5 Motor Simple (11W).f3d', 'V5_LIFT_MOTOR',
                  A.mat(sh_x - 12.7, deck_y - 44.2, sh_z))
    V.import_part(asm, '1.500 LS Shaft.f3d', 'LIFT_MOTOR_SHAFT',
                  A.mat(sh_x, deck_y - 12.0, sh_z, rots=[('z', 90.0)]))
    _, c = A.fresh_component(asm, 'BUY_LIFT_DRIVE_PULLEY')
    dp = A.cyly(belt_y0 - 1.0, belt_y0 + 7.0, sh_x, sh_z, 8.2)
    A.add_body(c, 'DRIVE_PULLEY_20T', dp, 'alu', 'GT2 20T pulley on 1/8" VEX motor shaft')

    # PLA bridge bracket bolted to CROSS_LIFT_F (x=50.8) & CROSS_LIFT_R (x=-50.8) at z=-113..-78
    # Keeps strictly clear of PRT_DIFF_POST_L (z<=-115) and PRT_PIVOT_DROP_L (z<=-133.35) and bearing seats (z=-76.2+-11)
    _, cm = A.fresh_component(asm, 'PRT_LIFT_MOTOR_MNT')
    mnt = A.rbox_y(-68.0, 68.0, deck_y, deck_y + 6.0, -113.5, -88.5, 4.0)
    A.union(mnt, A.rbox_y(-36.0, 18.0, deck_y, deck_y + 6.0, -113.5, -78.0, 4.0))
    A.cut(mnt, A.cyly(deck_y - 1.0, deck_y + 7.0, sh_x, sh_z, 4.5))      # motor shaft clearance
    for hx in (-12.7, -25.4):
        A.cut(mnt, A.hole((hx, deck_y + 6.0, sh_z), (0, -1, 0), P['bolt_832_clr'], 7.0))
    for rx in (-63.5, -50.8, 50.8, 63.5):
        A.cut(mnt, A.hole((rx, deck_y + 6.0, -8 * V.PITCH), (0, -1, 0), P['bolt_832_clr'], 7.0))
    V.add_pla_body(cm, 'LIFT_MOTOR_MNT', mnt, 'petg', 'PLA/PETG 5 walls; V5 lift motor bridge on lift cross rails')

    for o in asm.occurrences:
        bb = V.sim_bbox_visible(o)
        if bb:
            print(o.name, 'bbox:', [round(v, 1) for v in bb])
