# 40_electronics.py - ASM_POWER: 1:1 IRL Electronics & Power layout (no extra boards, no LiDAR drivers).
# Rear Bay (on VEX cross rails): VEX V5 Brain + Mounting Flanges, VEX V5 Battery + Clips.
# Front Bay (on PLA tray bolted to VEX cross rails): VEX EXP Brain + EXP Battery, Raspberry Pi 4, Pi USB-C Power Bank.
import aegis_cad as A
import vex_lib as V

P = V.CFG


def run(_context: str):
    if not V.doc_ok():
        return
    asm = A.asm('ASM_POWER')
    V.clear_asm_occurrences(asm)
    dy = P['deck_y']      # 242.59 mm (top of cross-rail flanges)

    # ================= REAR BAY: V5 Brain + V5 Battery ==============================================
    # V5 Brain Simple.f3d: local X=[-137.58, 2.47] (140 mm), Y=[0.16, 100.03] (100 mm), Z=[-1.39, 30.17] (screen +Z)
    # PLA rear mount plate bolted to CROSS_REAR & CROSS_R_BAY so Brain and Battery have flat bolted support (164 x 236 x 4 mm)
    pt = 4.0
    _, cr = A.fresh_component(asm, 'PRT_REAR_ELEC_DECK')
    rtray = A.rbox_y(-280.0, -112.0, dy, dy + pt, -120.0, 118.0, 6.0)
    for hx in (-266.7, -127.0):
        for hz in (-101.6, -50.8, 50.8, 101.6):
            A.cut(rtray, A.hole((hx, dy + pt, hz), (0, -1, 0), P['bolt_832_clr'], pt + 1.0))
    V.add_pla_body(cr, 'REAR_ELEC_DECK', rtray, 'petg', 'PLA 4 walls; rear mounting plate for V5 Brain and V5 Battery')

    # V5 Brain sits flat on PRT_REAR_ELEC_DECK (y_top = dy + pt = 246.59)
    V.import_part(asm, 'V5 Brain Simple.f3d', 'V5_BRAIN', A.mat(-127.5, dy + pt + 1.4, -15.0))
    # V5 Brain Mounting Flanges Short oriented horizontally (50.2 mm along Z, base resting flat on y = dy + pt)
    V.import_part(asm, 'V5 Brain Mounting Flange Short.f3d', 'V5_BRAIN_FLANGE_F',
                  A.mat(-125.0, dy + pt + 2.3, -65.0, rots=[('x', 90.0)]))
    V.import_part(asm, 'V5 Brain Mounting Flange Short.f3d', 'V5_BRAIN_FLANGE_R',
                  A.mat(-265.0, dy + pt + 2.3, -65.0, rots=[('x', 90.0), ('y', 180.0)]))

    # V5 Battery Simple.f3d resting flat on PRT_REAR_ELEC_DECK at z = +68, held by 2 x V5 Battery Clips
    V.import_part(asm, 'V5 Battery Simple.f3d', 'V5_BATTERY',
                  A.mat(-196.0, dy + pt + 23.3, 68.0, rots=[('x', -90.0)]))
    for nm, cx in (('V5_BAT_CLIP_R', -235.0), ('V5_BAT_CLIP_F', -157.0)):
        V.import_part(asm, 'V5 Battery Clip.f3d', nm,
                      A.mat(cx, dy + pt + 6.2, 68.0, rots=[('y', 90.0)]))

    # ================= FRONT BAY: PLA Deck Tray -> EXP Brain + Raspberry Pi 4 + Pi Power Bank =======
    # Tray spans x = +112 .. +274 (162 mm), z = -122 .. +122 (244 mm) -> fits 250x250 mm printer bed flat!
    pt = 4.0
    _, c = A.fresh_component(asm, 'PRT_FRONT_ELEC_DECK')
    tray = A.rbox_y(112.0, 274.0, dy, dy + pt, -122.0, 122.0, 6.0)
    # Center front notch so PRT_SINGLE_CAM_MOUNT bolts directly onto CROSS_FRONT without overlapping tray
    A.cut(tray, A.box(256.0, 276.0, dy - 1.0, dy + pt + 1.0, -24.0, 24.0))
    # Mounting holes to CROSS_F_BAY (x=114.3, 127.0) and CROSS_FRONT (x=266.7)
    for hx in (127.0, 266.7):
        for hz in (-101.6, -50.8, 50.8, 101.6):
            A.cut(tray, A.hole((hx, dy + pt, hz), (0, -1, 0), P['bolt_832_clr'], pt + 1.0))
    # Pi 4 M2.5 standoffs (58 x 49 mm hole pattern; Pi sits at x = 122..207, z = -18..+38)
    pi_x0, pi_z0 = 122.0, -18.0
    bo = 3.5
    for dx in (bo, bo + 58.0):
        for dz in (bo, bo + 49.0):
            A.union(tray, A.cyly(dy + pt, dy + pt + 6.0, pi_x0 + dx, pi_z0 + dz, 3.8))
            A.cut(tray, V.insert_hole((pi_x0 + dx, dy + pt + 6.0, pi_z0 + dz), (0, -1, 0), 'm25'))
    # Pi USB-C Power Bank cradle (100 x 65 x 24 mm at x = 122..222, z = +50..+115)
    pb_x0, pb_x1, pb_z0, pb_z1 = 122.0, 222.0, 50.0, 115.0
    rim = A.rbox_y(pb_x0 - 3.0, pb_x1 + 3.0, dy + pt, dy + pt + 16.0, pb_z0 - 3.0, pb_z1 + 3.0, 3.0)
    A.cut(rim, A.box(pb_x0 - 0.3, pb_x1 + 0.3, dy + pt - 1.0, dy + pt + 18.0, pb_z0 - 0.3, pb_z1 + 0.3))
    A.union(tray, rim)
    V.add_pla_body(c, 'FRONT_ELEC_DECK', tray, 'petg', 'PLA 4 walls; mounts EXP Brain, Pi 4, and Pi Power Bank')

    # Small VEX EXP Brain + EXP Battery (Port side: x = 122..224, z = -112..-36)
    _, ce = A.fresh_component(asm, 'BUY_EXP_BRAIN')
    eb = A.rbox_y(122.0, 224.0, dy + pt, dy + pt + 28.0, -112.0, -36.0, 4.0)
    # 1.7" color screen inset on top
    scr = A.box(144.0, 188.0, dy + pt + 28.0, dy + pt + 29.0, -90.0, -58.0)
    A.add_body(ce, 'EXP_BRAIN_BODY', eb, 'black', 'VEX EXP Robot Brain (10 Smart Ports + 8 3-wire + internal EXP battery)')
    A.add_body(ce, 'EXP_BRAIN_SCREEN', scr, 'blue', '1.7 in color screen')

    # Raspberry Pi 4 Model B (85 x 56 x 17 mm on 6 mm standoffs)
    _, cp = A.fresh_component(asm, 'BUY_RASPBERRY_PI4')
    pi_y0 = dy + pt + 6.0
    pi_pcb = A.box(pi_x0, pi_x0 + 85.0, pi_y0, pi_y0 + 1.6, pi_z0, pi_z0 + 56.0)
    A.union(pi_pcb, A.box(pi_x0 + 64.0, pi_x0 + 86.0, pi_y0 + 1.6, pi_y0 + 16.5, pi_z0 + 3.0, pi_z0 + 53.0))  # USB/Eth stack
    A.union(pi_pcb, A.box(pi_x0 + 10.0, pi_x0 + 62.0, pi_y0 + 1.6, pi_y0 + 11.0, pi_z0 + 49.0, pi_z0 + 55.0)) # GPIO header
    A.add_body(cp, 'RASPBERRY_PI4', pi_pcb, 'pcb', 'Raspberry Pi 4 Model B (USB to V5 & EXP Brains, CSI to camera)')

    # Pi USB-C Power Bank (100 x 65 x 24 mm)
    _, cpb = A.fresh_component(asm, 'BUY_PI_POWERBANK')
    pb = A.rbox_y(pb_x0, pb_x1, dy + pt, dy + pt + 24.0, pb_z0, pb_z1, 4.0)
    A.add_body(cpb, 'PI_POWERBANK', pb, 'darkgrey', 'USB-C 5V 3A 10000mAh power bank for Pi 4')

    for o in asm.occurrences:
        bb = V.sim_bbox_visible(o)
        if bb:
            print(o.name, 'bbox:', [round(v, 1) for v in bb])
