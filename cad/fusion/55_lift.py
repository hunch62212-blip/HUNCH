# 55_lift.py - ASM_LIFT (v1.9 belly carry): the lift carriage that raises the 40-ft module into the cargo tunnel.
# Drawn in the CARRY pose (plate at lf_low_y + lf_stroke, module hanging from it); the lowered pose is the plate at lf_low_y.
#   BUY_LIFT_PLATE    5 mm aluminium carriage plate (lf_plate_L x lf_plate_W), 4 screw-nut seats, 2 male-pin holes.
#   BUY_MALE_PIN      2 stainless male pins at x = +-cg_sock_pitch/2 on the centre line: 8 mm stem
#                     (tapered lead-in tip, one 45 deg V-groove the socket's 3 spring-plunger balls click into), the carriage plate itself seats on the pad top.
#   BUY_LEAD_SCREW    4 x T8 x 2 mm single-start screws (self-locking: a power loss cannot drop the module) at (+-lf_col_x, +-lf_col_z),
#                     through the deck; brass flange nuts on the plate, flange bearings and GT2 pulleys on the deck top.
#   BUY_LIFT_DRIVE    one N20 gearmotor with encoder (vertical, shaft up) and a closed GT2 belt joining the 4 pulleys, so the
#                     4 corners always move together (no racking).
import adsk.core, adsk.fusion
import aegis_cad as A

def run(_context: str):
    if not A.doc_ok():
        return
    P = A.P
    asm = A.asm('ASM_LIFT')
    cx, cz = P('lf_col_x'), P('lf_col_z')
    pt, PL, PW = P('lf_plate_t'), P('lf_plate_L'), P('lf_plate_W')
    y_lo = P('lf_low_y')
    y_up = y_lo + P('lf_stroke')                          # plate underside, carry pose
    deck_top = P('ch_deckY')
    sd = P('lf_screw_d')
    px = P('cg_sock_pitch') / 2.0
    stem_r, head_r, head_h, plen = P('pn_stem_d') / 2.0, P('pn_head_d') / 2.0, P('pn_head_h'), P('pn_len')

    # ---- carriage plate -------------------------------------------------------------------------------
    _, c = A.fresh_component(asm, 'BUY_LIFT_PLATE')
    plate = A.rbox_y(-PL / 2, PL / 2, y_up, y_up + pt, -PW / 2, PW / 2, 8.0)
    for sx in (-1, 1):
        for sz in (-1, 1):
            A.cut(plate, A.hole((sx * cx, y_up + pt, sz * cz), (0, -1, 0), sd + 1.0, pt))      # screw passes through the nut seat
        A.cut(plate, A.hole((sx * px, y_up + pt, 0.0), (0, -1, 0), P('pn_stem_d') + 0.2, pt))  # male pin
    A.add_body(c, 'LIFT_PLATE', plate, 'alu', '5 mm 5052 aluminium, laser cut; 4 brass nuts, 2 male pins')

    # ---- male pins (2): plain 8 mm stainless pin, lead-in tip, V-groove for the socket's 3 spring-plunger balls --------
    _, c = A.fresh_component(asm, 'BUY_MALE_PIN')
    for sx, nm in ((1, 'FWD'), (-1, 'AFT')):
        x = sx * px
        y_tip = y_up - plen
        y_g = y_up - 5.0                                                                  # groove centre = plunger height (pad top - 5)
        pin = A.cone((x, y_tip, 0.0), 1.5, (x, y_tip + 3.0, 0.0), stem_r)                 # lead-in tip
        A.union(pin, A.cyly(y_tip + 3.0, y_g - 0.8, x, 0.0, stem_r))
        A.union(pin, A.cone((x, y_g - 0.8, 0.0), stem_r, (x, y_g, 0.0), stem_r - 0.8))    # V-groove lower flank (45 deg)
        A.union(pin, A.cone((x, y_g, 0.0), stem_r - 0.8, (x, y_g + 0.8, 0.0), stem_r))    # upper flank
        A.union(pin, A.cyly(y_g + 0.8, y_up + pt + 6.0, x, 0.0, stem_r))                  # stem, through the plate
        A.add_body(c, 'MALE_PIN_' + nm, pin, 'steel', '316 stainless, turned: 8 mm, 45 deg V-groove 0.8 mm deep, M8 nut + thread lock on the plate')

    # ---- lead screws, nuts, bearings, pulleys -------------------------------------------------------------
    belt_y0 = deck_top + 41.0
    rod_top = belt_y0 + 12.0
    _, c = A.fresh_component(asm, 'BUY_LEAD_SCREW')
    _, cn = A.fresh_component(asm, 'BUY_LIFT_NUT_BEARING')
    _, cp = A.fresh_component(asm, 'BUY_LIFT_PULLEY')
    for sx in (-1, 1):
        for sz in (-1, 1):
            x, z = sx * cx, sz * cz
            nm = ('F' if sx > 0 else 'A') + ('S' if sz > 0 else 'P')
            A.add_body(c, 'SCREW_' + nm, A.cyly(y_lo, rod_top, x, z, sd / 2), 'steel', 'T8 x 2 mm single-start, rolled, %.0f mm' % (rod_top - y_lo))
            nut = A.cyly(y_up + pt, y_up + pt + 8.0, x, z, 11.0)
            A.cut(nut, A.cyly(y_up + pt - 1, y_up + pt + 9.0, x, z, sd / 2 + 0.1))
            A.add_body(cn, 'NUT_' + nm, nut, 'gold', 'brass flange nut T8 x 2')
            brg = A.cyly(deck_top, deck_top + 8.0, x, z, 11.0)
            A.cut(brg, A.cyly(deck_top - 1, deck_top + 9.0, x, z, sd / 2 + 0.1))
            A.add_body(cn, 'BEARING_' + nm, brg, 'darkgrey', 'flanged ball bearing 8 x 22 on the deck top, 3 x M3')
            pul = A.cyly(belt_y0 - 1.0, belt_y0 + 7.0, x, z, 10.0)
            A.cut(pul, A.cyly(belt_y0 - 2, belt_y0 + 8.0, x, z, sd / 2 + 0.1))
            A.add_body(cp, 'PULLEY_' + nm, pul, 'alu', 'GT2 20-tooth pulley, 6 mm belt, grub screw on the screw')

    # ---- drive: closed GT2 belt + N20 gearmotor -------------------------------------------------------------
    _, c = A.fresh_component(asm, 'BUY_LIFT_DRIVE')
    bt, bh = 1.5, 6.0
    xo, zo = cx + 11.6, cz + 11.6                         # belt rides on the outside of the 10 mm pulleys
    belt = A.box(-xo, xo, belt_y0, belt_y0 + bh, zo - bt, zo)
    A.union(belt, A.box(-xo, xo, belt_y0, belt_y0 + bh, -zo, -zo + bt),
            A.box(xo - bt, xo, belt_y0, belt_y0 + bh, -zo, zo), A.box(-xo, -xo + bt, belt_y0, belt_y0 + bh, -zo, zo))
    A.add_body(c, 'GT2_BELT', belt, 'rubber', 'GT2 6 mm closed loop, about %.0f mm' % (2 * (2 * xo + 2 * zo)))
    mz = -(zo + 14.0)                                       # motor beside the aft-port... the -z belt run
    mot = A.box(-6.0, 6.0, deck_top, deck_top + 25.0, mz - 5.0, mz + 5.0)
    A.union(mot, A.cyly(deck_top + 25.0, deck_top + 25.0 + 9.0, 0.0, mz, 3.0))
    A.add_body(c, 'N20_MOTOR', mot, 'darkgrey', 'N20 gearmotor with encoder, 12 x 10 x 25 mm, shaft up, pulley on shaft')
    for cc in asm.occurrences:
        print(cc.component.name, [b.name for b in cc.component.bRepBodies][:8])
    print('plate lifted underside y=%.1f, lowered %.1f, stroke %.1f' % (y_up, y_lo, P('lf_stroke')))
