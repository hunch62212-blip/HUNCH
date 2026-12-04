# 10_chassis.py - ASM_CHASSIS: 1:1 VEX Aluminum C-Channel open-belly frame + gussets + PLA rocker pivot drop mounts.
# Side rails: 35-hole + 10-hole 2x C-Channel (45 holes = 571.5 mm) joined by C-Channel Coupler Gussets.
# Cross rails: 6 x 21-hole 2x C-Channel (266.7 mm) sitting flush on top of the side rails on exact 12.7 mm (0.5 in) pitch.
import aegis_cad as A
import vex_lib as V

P = V.CFG
PITCH = V.PITCH


def run(_context: str):
    if not V.doc_ok():
        return
    asm = A.asm('ASM_CHASSIS')
    V.clear_asm_occurrences(asm)

    rz_outer = P['rail_outer_z']       # 133.35 mm
    tz_web = rz_outer - 7.64           # 125.71 mm (C-chan web face is at Z_local = -7.64)
    y_bot_hole = P['rail_y0'] + 6.35   # 209.55 mm
    y_cross = P['rail_y1'] + 7.64      # 236.24 mm (cross-rail web bottom sits flush at rail_y1 = 228.6)

    # ---- Side rails (2 x 45-hole assemblies: 35-hole + 10-hole + coupler gusset) ----
    # Starboard (+Z): 35-hole starts at hole -22 (-279.4 mm) -> ends at +158.75 mm; 10-hole starts at +13 (+165.1 mm) -> ends +285.75 mm
    V.import_part(asm, '35 - 2x C-Chan.f3d', 'RAIL_STBD_MAIN',
                  A.mat(-22 * PITCH, y_bot_hole, tz_web, rots=[('z', 90), ('y', -90)]))
    V.import_part(asm, '10 - 2x C-Chan.f3d', 'RAIL_STBD_FWD',
                  A.mat(13 * PITCH, y_bot_hole, tz_web, rots=[('z', 90), ('y', -90)]))
    # Coupler local X spans [-44.45, +6.35]; center at seam (+158.75) means tx = +158.75 + 19.05 = +177.8 (14*PITCH)
    V.import_part(asm, 'C-Channel Coupler Gusset.f3d', 'COUPLER_STBD',
                  A.mat(14 * PITCH, y_bot_hole + 6.35, tz_web, rots=[('x', 90)]))

    # Port (-Z): symmetric via ry=+90 (length runs along -X)
    V.import_part(asm, '35 - 2x C-Chan.f3d', 'RAIL_PORT_MAIN',
                  A.mat(22 * PITCH, y_bot_hole, -tz_web, rots=[('z', 90), ('y', 90)]))
    V.import_part(asm, '10 - 2x C-Chan.f3d', 'RAIL_PORT_AFT',
                  A.mat(-13 * PITCH, y_bot_hole, -tz_web, rots=[('z', 90), ('y', 90)]))
    V.import_part(asm, 'C-Channel Coupler Gusset.f3d', 'COUPLER_PORT',
                  A.mat(-14 * PITCH, y_bot_hole + 6.35, -tz_web, rots=[('x', 90), ('z', 180)]))

    # ---- Top Cross Rails (6 x 21-hole 2x C-Chan, spanning z = -133.35 .. +133.35, holes at z = +-127.0) ----
    cross_xs = [
        ('CROSS_FRONT', 21 * PITCH),    # +266.7, +279.4 (front edge flush +285.75)
        ('CROSS_F_BAY', 9 * PITCH),     # +114.3, +127.0
        ('CROSS_LIFT_F', 4 * PITCH),    # +50.8, +63.5
        ('CROSS_LIFT_R', -5 * PITCH),   # -63.5, -50.8
        ('CROSS_R_BAY', -10 * PITCH),   # -127.0, -114.3
        ('CROSS_REAR', -22 * PITCH),    # -279.4, -266.7 (rear edge flush -285.75)
    ]
    for nm, x0 in cross_xs:
        V.import_part(asm, '21 - 2x C-Chan.f3d', nm, A.mat(x0, y_cross, P['rail_hole_z']))

    # ---- Corner Gussets (4 x 90-Degree Gusset Plate at outer top corners, tucked flush inside +-285.75 x +-133.35) ----
    # Note: 90-Degree Gusset Plate local legs extend toward -X (69 mm) and +Z (36 mm).
    # Rotate about Y so both legs point strictly INWARD at every corner.
    gusset_specs = [
        ('FS',  22 * PITCH,  P['rail_hole_z'], -90.0),
        ('FP',  22 * PITCH, -P['rail_hole_z'],   0.0),
        ('RS', -22 * PITCH,  P['rail_hole_z'], 180.0),
        ('RP', -22 * PITCH, -P['rail_hole_z'],  90.0),
    ]
    for tag, gx, gz, ry in gusset_specs:
        V.import_part(asm, '90-Degree Gusset Plate.f3d', 'GUSSET_' + tag,
                      A.mat(gx, P['deck_y'] + 1.6, gz, rots=[('y', ry)]))

    # ---- PLA Rocker Pivot Drop Brackets (bolt onto side rails at x = -12.7, 0, +12.7) ----
    Px, Py = P['rb_P_x'], P['rb_P_y']
    brg_w, brg_od = P['brg_w'], P['brg_od']
    drop_z1 = rz_outer + 13.65     # 147.0 mm (holds 608 bearings clear of bogie 147.0)
    for s, sn in ((1, 'STBD'), (-1, 'PORT')):
        tg = 'R' if s > 0 else 'L'
        _, c = A.fresh_component(asm, 'PRT_PIVOT_DROP_' + tg)
        # Mounting plate bolted flat against side C-channel outer web (y = 203.2 .. 228.6)
        b = A.rbox_z(-22.0, 22.0, P['rail_y0'], P['rail_y1'], s * rz_outer, s * (rz_outer + 7.0), 4.0)
        # Vertical arm dropping down to Rocker Pivot P = (0, 177.8) (top stays <= rail_y1 228.6)
        A.union(b, A.bar_xy((Px, Py), (Px, P['rail_y1'] - 17.0), 34.0, s * rz_outer, s * (rz_outer + 7.0)))
        # Bearing boss at P (spanning 133.35 .. 149.0)
        A.union(b, A.cylz(s * rz_outer, s * drop_z1, Px, Py, 17.5))
        # #8-32 clearance holes aligned to VEX 12.7 mm grid on side C-channel
        for dx in (-PITCH, 0.0, PITCH):
            for yy in (P['rail_y0'] + 6.35, P['rail_y0'] + 19.05):
                A.cut(b, A.hole((dx, yy, s * (rz_outer + 7.5)), (0, 0, -s), P['bolt_832_clr'], 9.0))
        # Press seats for 2 x 608-2RS bearings (inboard and outboard of boss)
        V.bearing_seat_cut(b, (Px, Py, s * rz_outer), (0, 0, s), depth=brg_w, thru_dia=P['brg_id'] + 2.0, thru_depth=20.0)
        V.bearing_seat_cut(b, (Px, Py, s * drop_z1), (0, 0, -s), depth=brg_w, thru_dia=P['brg_id'] + 2.0, thru_depth=20.0)
        V.add_pla_body(c, 'PIVOT_DROP_' + sn, b, 'petg', 'PLA 6 walls; rocker pivot housing bolted to VEX side rail')

    for o in asm.occurrences:
        bb = V.sim_bbox_visible(o)
        if bb:
            print(o.name, 'bbox:', [round(v, 1) for v in bb])
