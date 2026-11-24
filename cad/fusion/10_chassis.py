# 10_chassis.py - ASM_CHASSIS (FUSION2, AEGIS_FINAL_v2).  All sizes from User Parameters (sim layout x print_s); re-run to rebuild.
#   BUY_EXT_2020      front + rear 2020 cross rails (ext_cross_L) and 4 short 2020 stubs (ext_rail_L) inside the tub walls.
#                     No long side rails and no mid cross rail: the deck is the sim body width (ch_deck_halfW), and the v1.8 mid
#                     rail went through the diff housing, both pivot blocks and the rocker hubs.
#   BUY_DECK          4 mm sheet, plan view = sim body (ch_halfLen x ch_deck_halfW) with ch_deck_r corners, two ear tabs under the
#                     arm towers, the electronics access hatch opening and every M3/M5 hole the deck carries.
#   PRT_DECK_HATCH    printed hatch over the electronics bay (countersunk M3 into rivet nuts in the deck sheet).
#   PRT_CORNER_BRKT   4 printed brackets under the cross rail / stub corners.
#   BUY_TUB           floor sheet ON the belly line (ch_tubY0 = underside, sim frame.tubY0) with the charging-receiver pocket,
#                     2 wall sheets (rocker shaft hole, joint-block bolts, tub-angle and stub screws, all countersunk outside).
#   PRT_TUB_ANGLE     6 printed angles tying the walls to the deck (M3 heat-set inserts).
#   PRT_CHG_RECEIVER  charging receiver (VA) housing stand-in: docs/CHARGING_DESIGN.md 6.1 (chg_* params), face 4 mm proud of the
#                     belly, two side tabs on nylon M3 screws outside the no-metal margin.
#   PRT_RADIATOR      4 louvred radiator panels (sim RADIATOR) on the tub wall outer faces, split around the rocker pivot block,
#                     louvre area >= rad_L x rad_h per side; the two front panels carry the sim ejecta skirt (FENDER.deflector).
import math
import adsk.core, adsk.fusion
import aegis_cad as A

def run(_context: str):
    if not A.doc_ok():
        return
    P = A.P
    asm = A.asm('ASM_CHASSIS')
    hl, hwd, dr = P('ch_halfLen'), P('ch_deck_halfW'), P('ch_deck_r')
    ext = P('ext_size'); h = ext / 2
    y1 = P('ch_rail_y1'); y0 = y1 - ext                  # rails: top = deck underside
    rz = P('ch_rail_z'); cxe = P('ch_cross_x')
    Lc = P('ext_cross_L') / 2
    deck_t = P('ch_deck_t'); deck_y = P('ch_deckY')
    tz, tl, tt, ty0 = P('ch_tubZ'), P('ch_tubL') / 2, P('ch_tub_t'), P('ch_tubY0')
    fl_top = ty0 + tt                                     # floor sheet top (belly underside = ty0)
    sx_in, sx_out = tl - 30.0, cxe - h                    # 2020 stub |x| span (30 mm inside the tub walls)
    m3, m5 = P('bolt_m3_clr'), P('bolt_m5_clr')
    ang_y = (y1 - 25.0, y1 - 10.0)                        # tub-angle wall screws (y)
    stub_x = (tl - 22.0, tl - 8.0)                        # stub-to-wall M5 countersunk screws (|x|)

    # ---- extrusions ------------------------------------------------------------------------------------
    _, c = A.fresh_component(asm, 'BUY_EXT_2020')
    for nm, x in (('CROSS_FRONT', cxe), ('CROSS_REAR', -cxe)):
        A.add_body(c, nm, A.ext_profile('z', x - h, x + h, y0, y1, -Lc, Lc), 'alu', '2020 V-slot %.0f mm' % (2 * Lc))
    for fx, fn in ((1, 'F'), (-1, 'R')):
        for s, sn in ((1, 'S'), (-1, 'P')):
            xa, xb = sorted((fx * sx_in, fx * sx_out))
            A.add_body(c, 'RAIL_%s%s' % (fn, sn), A.ext_profile('x', xa, xb, y0, y1, s * rz - h, s * rz + h), 'alu',
                       '2020 V-slot %.1f mm stub' % (xb - xa))

    # ---- deck ------------------------------------------------------------------------------------------
    _, c = A.fresh_component(asm, 'BUY_DECK')
    dy0 = deck_y - deck_t
    deck = A.rbox_y(-hl, hl, dy0, deck_y, -hwd, hwd, dr)
    ex0, ex1, ez = P('ch_ear_x0'), P('ch_ear_x1'), P('ch_ear_z')
    for s in (1, -1):                                     # ear tabs under the arm-tower bases
        A.union(deck, A.rbox_y(ex0, ex1, dy0, deck_y, s * (hwd - 20.0), s * ez, 10.0))
    hx0, hx1, hz = P('hatch_x0'), P('hatch_x1'), P('hatch_hz')
    A.cut(deck, A.rbox_y(hx0, hx1, dy0 - 1, deck_y + 1, -hz, hz, 8.0))
    n5 = n3 = 0
    for fx in (1, -1):                                    # into the cross-rail T-nuts (front pair at z +-9 = camera mast)
        for z in A.cross_m5_z(fx > 0):
            A.cut(deck, A.hole((fx * cxe, deck_y, z), (0, -1, 0), m5, deck_t)); n5 += 1
    for fx in (1, -1):                                    # into the stub T-nuts (front: 2 of the 3 also hold the OS1 plinths)
        for s in (1, -1):
            for xx in A.stub_m5_x(fx > 0):
                A.cut(deck, A.hole((fx * xx, deck_y, s * rz), (0, -1, 0), m5, deck_t)); n5 += 1
    pts = []
    for bx in A.tub_angle_x():
        for s in (1, -1):
            for dx in (-8, 8):
                pts.append((bx + dx, s * (tz - 15)))
    pts += A.deck_mount_pts() + A.sensor_mount_pts() + A.hatch_pts()
    for (x, z) in pts:
        A.cut(deck, A.hole((x, deck_y, z), (0, -1, 0), m3, deck_t)); n3 += 1
    for (x0, x1, z0, z1, r) in A.deck_pass_throughs():     # camera FFC slot, antenna pigtail
        A.cut(deck, A.rbox_y(x0, x1, dy0 - 1, deck_y + 1, z0, z1, r))
    A.add_body(c, 'BUY_DECK_SHEET', deck, 'alu', '4 mm 5052 aluminium (or 4 mm plywood) laser cut; %d M5 + %d M3 holes; '
               'M3 rivet nuts at the hatch screws' % (n5, n3))

    _, c = A.fresh_component(asm, 'PRT_DECK_HATCH')
    ht = 3.0
    hatch = A.rbox_y(hx0 - 10, hx1 + 10, deck_y, deck_y + ht, -hz - 10, hz + 10, 12.0)
    A.cut(hatch, A.rbox_y(hx0 + 10, hx1 - 10, deck_y + ht - 0.8, deck_y + ht + 1, -hz + 10, hz - 10, 6.0))   # 0.8 mm styling recess
    for (x, z) in A.hatch_pts():
        A.cut(hatch, A.cbore((x, deck_y + ht, z), (0, -1, 0), m3, ht, 6.4, 1.8))
    for k in range(6):                                    # cable/airflow slots at the aft edge
        zc = -hz + 25 + k * (2 * hz - 50) / 5.0
        A.cut(hatch, A.rbox_y(hx0 - 6, hx0 + 2, deck_y - 1, deck_y + ht + 1, zc - 7, zc + 7, 2.0))
    A.add_body(c, 'DECK_HATCH', hatch, 'asa', 'ASA 3 walls, print top face down; 4 x M3x8 countersunk')

    # ---- corner brackets (4) ------------------------------------------------------------------------------
    _, c = A.fresh_component(asm, 'PRT_CORNER_BRKT')
    bt, arm, bw = P('ch_brkt_t'), P('ch_brkt_arm'), P('ch_brkt_w')
    by0, by1 = y0 - bt, y0
    def bracket(name, cx, cz, sx, dz):
        b = A.box(cx, cx + sx * arm, by0, by1, cz - bw / 2, cz + bw / 2)                # arm under the stub
        A.union(b, A.box(cx - bw / 2, cx + bw / 2, by0, by1, cz, cz + dz * arm))      # arm under the cross rail
        for k in (12.0, 32.0):
            A.cut(b, A.hole((cx + sx * k, by0, cz), (0, 1, 0), m5, bt))
            A.cut(b, A.hole((cx, by0, cz + dz * k), (0, 1, 0), m5, bt))
        A.add_body(c, name, b, 'petg', 'PETG, 4 walls, flat')
    for sxe in (1, -1):
        for s in (1, -1):
            bracket('CORNER_%s%s' % ('F' if sxe > 0 else 'R', 'S' if s > 0 else 'P'), sxe * cxe, s * rz, -sxe, -s)

    # ---- tub ---------------------------------------------------------------------------------------------
    _, c = A.fresh_component(asm, 'BUY_TUB')
    cw, ct, cfy = P('chg_w'), P('chg_t'), P('chg_face_y')
    cl = 0.3
    floor = A.box(-tl, tl, ty0, fl_top, -(tz + tt), tz + tt)
    A.cut(floor, A.rbox_y(-cw / 2 - cl, cw / 2 + cl, ty0 - 1, fl_top + 1, -cw / 2 - cl, cw / 2 + cl, 6.0))   # receiver pocket
    for (x, z) in A.floor_bolts() + [(0.0, 75.0), (0.0, -75.0)]:
        A.cut(floor, A.hole((x, fl_top, z), (0, -1, 0), m3, tt))
    A.add_body(c, 'TUB_FLOOR', floor, 'alu', '4 mm sheet; receiver pocket %.1f mm square' % (cw + 2 * cl))
    px, py = P('rb_P_x'), P('rb_P_y')
    for nm, s in (('TUB_WALL_STBD', 1), ('TUB_WALL_PORT', -1)):
        w = A.box(-tl, tl, fl_top, y1, s * tz, s * (tz + tt))
        A.cut(w, A.hole((px, py, s * tz), (0, 0, s), 10.0, tt))                           # rocker shaft clearance
        for dx in (-14, 14):
            for dy in (-14, 14):
                A.cut(w, A.hole((px + dx, py + dy, s * tz), (0, 0, s), m3, tt))           # joint block bolts
        for bx in A.tub_angle_x():
            for yy in ang_y:
                A.cut(w, A.hole((bx, yy, s * tz), (0, 0, s), m3, tt))
        for fx in (1, -1):
            for xx in stub_x:
                A.cut(w, A.hole((fx * xx, y0 + h, s * tz), (0, 0, s), m5, tt))            # stub screws (countersunk outside)
        A.add_body(c, nm, w, 'alu', '4 mm sheet')

    # ---- tub angles (6) ------------------------------------------------------------------------------------
    _, c = A.fresh_component(asm, 'PRT_TUB_ANGLE')
    at = P('ch_angle_t')
    for bx in A.tub_angle_x():
        for s, sn in ((1, 'S'), (-1, 'P')):
            b = A.box(bx - 15, bx + 15, y1 - 40.0, y1, s * (tz - at), s * tz)              # plate against the wall
            A.union(b, A.box(bx - 15, bx + 15, y1 - at, y1, s * (tz - 30), s * tz))       # flange under the deck
            A.cut(b, A.box(bx - 16, bx + 16, y1 - 40.0 - 1, y1 - 40.0 + 6.0, s * (tz - at - 1), s * (tz - at + 3.0)))  # 45 deg-free foot relief
            for yy in ang_y:
                A.cut(b, A.insert_hole((bx, yy, s * tz), (0, 0, -s), 'm3'))
            for dx in (-8, 8):
                A.cut(b, A.insert_hole((bx + dx, y1, s * (tz - 15)), (0, -1, 0), 'm3'))
            A.add_body(c, 'TUB_ANGLE_%s_%d' % (sn, int(round(bx))), b, 'petg', 'PETG, 4 walls, flat')

    # ---- charging receiver -----------------------------------------------------------------------------------
    _, c = A.fresh_component(asm, 'PRT_CHG_RECEIVER')
    rx = A.rbox_y(-cw / 2, cw / 2, cfy, cfy + ct, -cw / 2, cw / 2, 6.0)
    for s in (1, -1):                                     # side tabs on the floor top, nylon M3 from below into inserts
        tab = A.rbox_y(-16.0, 16.0, fl_top, fl_top + 8.0, s * (cw / 2 - 6.0), s * 85.0, 6.0)
        A.cut(tab, A.insert_hole((0.0, fl_top, s * 75.0), (0, 1, 0), 'm3'))
        A.union(rx, tab)
    A.cut(rx, A.rbox_y(-cw / 2 + 8, cw / 2 - 8, cfy + 2.0, cfy + ct - 2.0, -cw / 2 + 8, cw / 2 - 8, 4.0))     # coil cavity
    A.cut(rx, A.cyly(cfy + ct - 2.5, cfy + ct + 1, 0.0, 0.0, 6.0))                                      # lead exit
    A.add_body(c, 'CHG_RECEIVER', rx, 'white', 'PETG; receiver (VA) stand-in %.0f x %.0f x %.1f mm, face %.1f mm proud of the '
               'belly; nylon M3 only within chg_nometal of the edge' % (cw, cw, ct, ty0 - cfy))

    # ---- radiators (sim RADIATOR + FENDER.deflector) ---------------------------------------------------------
    _, c = A.fresh_component(asm, 'PRT_RADIATOR')
    rt = 1.6                                              # bogie inner face is only ~2.8 mm off the wall
    xa, xb = P('jb_w') / 2 + 6.0, tl - 0.5
    ry0, ry1 = y1 - 68.7, y1 - 6.2
    area = 2 * (xb - xa) * (ry1 - ry0)
    need = P('rad_L') * P('rad_h')
    z_skirt = P('rb_rocker_z') - P('rb_link_t') / 2 - 2.0   # skirt outer edge: 2 mm inside the rocker beam
    for fx, fn in ((1, 'F'), (-1, 'A')):
        for s, sn in ((1, 'S'), (-1, 'P')):
            x0_, x1_ = sorted((fx * xa, fx * xb))
            zo = s * (tz + tt)
            pnl = A.box(x0_, x1_, ry0, ry1, zo, zo + s * rt)
            yk = ry0 + 6.0
            while yk + 3.0 < ry1 - 5.0:                   # louvre slots
                A.cut(pnl, A.rbox_z(x0_ + 7, x1_ - 7, yk, yk + 3.0, zo - s, zo + s * (rt + 1), 1.4))
                yk += 6.5
            for bx in A.tub_angle_x():
                if x0_ < bx < x1_:
                    for yy in ang_y:
                        A.cut(pnl, A.cbore((bx, yy, zo + s * rt), (0, 0, -s), m3, rt, 6.4, 0.0))
            for xx in stub_x:
                if x0_ < fx * xx < x1_:
                    A.cut(pnl, A.hole((fx * xx, y0 + h, zo + s * rt), (0, 0, -s), m5 + 0.5, rt))
            if fx > 0:                                    # ejecta skirt on the lower edge, 40 deg below horizontal
                ang = math.radians(P('defl_ang'))
                L = (abs(z_skirt) - (tz + tt + rt)) / math.cos(ang) + rt * math.tan(ang)
                sk = A.box(x0_ + 3, x1_ - 3, -rt, 0.0, 0.0, s * L)
                A.rot_about(sk, 'x', s * P('defl_ang'), (0, 0, 0))
                A.move(sk, 0.0, ry0 + rt, zo + s * rt * 0.5)
                A.union(pnl, sk)
                A.union(pnl, A.box(x0_ + 3, x1_ - 3, ry0, ry0 + 2 * rt, zo, zo + s * (rt + 1.0)))
            A.add_body(c, 'RADIATOR_%s%s' % (fn, sn), pnl, 'white', 'ASA 3 walls, flat on its back; held by the tub-angle '
                       'screws (louvre area %.0f mm2/side, sim %.0f)' % (area, need))
    if area < need:
        print('WARN radiator louvre area %.0f < sim %.0f mm2 per side' % (area, need))
    for cc in asm.occurrences:
        print(cc.component.name, [(b.name) for b in cc.component.bRepBodies][:12])
