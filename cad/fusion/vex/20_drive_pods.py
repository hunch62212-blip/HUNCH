# 20_drive_pods.py - ASM_DRIVE: 4 x VEX V5 11W Smart Motors (100 RPM) + PLA Motor Pods + 2 x PLA Idler Pods,
# plus VEX Bearing Flats, 1/8" LS Shafts, Nylon Spacers, and Clamping Shaft Collars.
import math
import adsk.core
import aegis_cad as A
import vex_lib as V

P = V.CFG


def _place_v5_motor(asm, name, w, z_face_abs=250.0):
    """Place V5 Motor Simple (11W).f3d with output shaft aligned to wheel center (w['x'], w['y'])
    and motor output face at |z| = z_face_abs pointing outboard, body extending along arm toward pivot."""
    s = w['side']
    if s > 0:
        # rx=+90 turns +Y_sim (shaft face) -> +Z_sim; rz = arm_ang + 180 puts motor body along +arm_ang toward pivot
        rots = [('x', 90.0), ('z', w['arm_ang'] + 180.0)]
    else:
        # rx=-90 turns +Y_sim (shaft face) -> -Z_sim; rz = 180 - arm_ang puts motor body along arm toward pivot
        rots = [('x', -90.0), ('z', -w['arm_ang'])]
    m_rot = A.mat(0.0, 0.0, 0.0, rots=rots)
    # In local SIM coords (identity), motor shaft face center is (x=12.7, y=44.2, z=0.0)
    sh_pt = A.V(12.7, 44.2, 0.0)
    sh_pt.transformBy(m_rot)
    tx = w['x'] - sh_pt.x * 10.0
    ty = w['y'] - (-sh_pt.y * 10.0)
    # Wait: V() maps SIM (x,y,z) -> Fusion (x,-z,y), so SIM from Fusion (fx,fy,fz) is (fx, fz, -fy)
    tx = w['x'] - sh_pt.x * 10.0
    ty = w['y'] - sh_pt.z * 10.0
    tz = s * z_face_abs - (-sh_pt.y * 10.0)
    return V.import_part(asm, 'V5 Motor Simple (11W).f3d', name, A.mat(tx, ty, tz, rots=rots))


def _place_pod_vex_hardware(asm, k, w, z_brg_face=256.0, shaft_len_in=3.0):
    """Place Bearing Flat, Nylon Spacer, LS Shaft, and LS Clamping Collar at wheel w."""
    s = w['side']
    tz = P['tr_z']
    # Bearing Flat.f3d: local X=[0, 6.36] (mounting face X=0), Z=[-17.8, 17.8] (3 holes along Z).
    # In SIM identity: X_sim=[0,6.36], Y_sim=[-17.8,17.8], Z_sim=[-5.09,5.09].
    # Rotate ry=-90 (starboard) or ry=+90 (port) -> X_sim -> +Z_sim (or -Z_sim), Y_sim stays vertical along arm?
    # Rotate rz = arm_ang (starboard) or 180-arm_ang (port) to align mounting tabs along the arm.
    if s > 0:
        brg_rots = [('y', -90.0), ('z', w['arm_ang'] + 90.0)]
    else:
        brg_rots = [('y', 90.0), ('z', -w['arm_ang'] + 90.0)]
    V.import_part(asm, 'Bearing Flat.f3d', 'BRG_FLAT_' + k, A.mat(w['x'], w['y'], s * z_brg_face, rots=brg_rots))

    # 0.375 OD Spacer, 0.250 (Nylon).f3d sits between Bearing Flat (262.35) and wheel inner face (269.48)
    # Place nylon spacer + LS shaft + clamping collar along Z
    sh_file = '3.000 LS Shaft.f3d' if shaft_len_in >= 3.0 else '2.500 LS Shaft.f3d'
    z_sh_start = 223.0 if shaft_len_in >= 3.0 else 237.0
    sh_rots = [('y', -90.0 if s > 0 else 90.0)]
    V.import_part(asm, sh_file, 'SHAFT_' + k, A.mat(w['x'], w['y'], s * z_sh_start, rots=sh_rots))

    # Nylon 0.250" spacer between Bearing Flat (258.1) and Wheel inner face (264.48)
    # 0.375 OD Spacer, 0.250 (Nylon).f3d: check axis along Z or Y -> orient shaft-aligned at |z| = 261.2
    V.import_part(asm, '0.375 OD Spacer, 0.250 (Nylon).f3d', 'SPACER_' + k,
                  A.mat(w['x'], w['y'], s * 258.1, rots=sh_rots))

    # LS Clamping Shaft Collar outboard of wheel (wheel outer face at 289.52)
    # Place collar center flush outside wheel outer face so clamping body sits at 289.6 .. 298.0
    col_rots = [('y', -90.0 if s > 0 else 90.0)]
    V.import_part(asm, 'LS Clamping Shaft Collar (Assembled).f3d', 'COLLAR_' + k, A.mat(w['x'], w['y'], s * 296.0, rots=col_rots))


def _build_motor_pod(asm, w, link_outer_z):
    """Build custom PLA/PETG motor pod in pod-local frame (origin=wheel center, +z outboard, +x along arm)."""
    tz = P['tr_z']                          # 277.0
    zl = link_outer_z - tz                  # -104.0 (rocker) or -119.0 (bogie)
    z_face = 245.0 - tz                     # -32.0 (motor output face)
    z_plt1 = 251.0 - tz                     # -26.0 (pod face plate outboard face)
    # Orient bridge arm strictly UPWARD in world SIM space with >= 2.5 mm air gap over motor housing (16.5 mm half-height)
    up_y = 25.0 if (w['side'] * math.cos(math.radians(w['arm_ang']))) > 0 else -25.0
    # Pod face plate covers shaft (0,0) and #8-32 holes at (12.7, 0) & (25.4, 0) plus Bearing Flat tab at (-12.7, 0)
    b = A.bar_xy((-18.0, 0.0), (42.0, 0.0), 34.0, z_face, z_plt1)
    # Upper structural bridge arm (12 mm tall -> spans 19..31 mm, 2.5 mm clear of motor) from face plate back to link face
    A.union(b, A.bar_xy((12.0, up_y), (66.0, up_y), 12.0, zl, z_plt1))
    # Rear flange at link_outer_z dropping down to meet the link arm's 2 x M4 bolt holes at (32, 0) and (64, 0)
    A.union(b, A.bar_xy((24.0, 0.0), (68.0, 0.0), 22.0, zl, zl + 10.0))
    A.union(b, A.bar_xy((28.0, 0.0), (28.0, up_y), 16.0, zl, zl + 10.0))
    A.union(b, A.bar_xy((64.0, 0.0), (64.0, up_y), 16.0, zl, zl + 10.0))
    # Shaft pass-through hole + Bearing Flat / Motor #8-32 holes
    A.cut(b, A.cylz(z_face - 1.0, z_plt1 + 1.0, 0.0, 0.0, 4.5))
    for hx in (-12.7, 12.7, 25.4):
        A.cut(b, A.hole((hx, 0.0, z_plt1), (0, 0, -1), P['bolt_832_clr'], 7.0))
    # Two M4 heat-set inserts at (32, 0) and (64, 0) facing the Rocker/Bogie link
    for mx in (32.0, 64.0):
        A.cut(b, V.insert_hole((mx, 0.0, zl), (0, 0, 1), 'm4'))
    return b


def _build_idler_pod(asm, w, link_outer_z):
    """Build custom PLA passive idler pod in pod-local frame."""
    tz = P['tr_z']
    zl = link_outer_z - tz                  # -119.0 (bogie outer face 158.0)
    z_plt1 = 251.0 - tz                     # -26.0 (Bearing Flat face)
    z_plt0 = z_plt1 - 8.0                   # -34.0
    b = A.bar_xy((-16.0, 0.0), (16.0, 0.0), 22.0, z_plt0, z_plt1)
    A.union(b, A.bar_xy((8.0, 0.0), (66.0, 0.0), 20.0, zl, zl + 10.0))
    A.union(b, A.bar_xy((0.0, 0.0), (14.0, 0.0), 18.0, zl, z_plt1))
    A.cut(b, A.cylz(zl - 1.0, z_plt1 + 1.0, 0.0, 0.0, 4.5))
    for hx in (-12.7, 12.7):
        A.cut(b, A.hole((hx, 0.0, z_plt1), (0, 0, -1), P['bolt_832_clr'], 9.0))
    for mx in (32.0, 64.0):
        A.cut(b, V.insert_hole((mx, 0.0, zl), (0, 0, 1), 'm4'))
    return b


def run(_context: str):
    if not V.doc_ok():
        return
    asm = A.asm('ASM_DRIVE')
    V.clear_asm_occurrences(asm)
    W = V.wheels()

    rocker_outer = P['rb_rocker_z'] + P['rb_link_t'] / 2.0  # 176.0
    bogie_outer = P['rb_bogie_z'] + P['rb_link_t'] / 2.0    # 160.0

    # Place 4 x V5 Smart Motors + PLA Motor Pods
    for k in ('FL', 'FR', 'RL', 'RR'):
        w = W[k]
        link_z = rocker_outer if k.startswith('F') else bogie_outer
        _place_v5_motor(asm, 'V5_MOTOR_' + k, w, z_face_abs=245.0)
        occ, c = A.fresh_component(asm, 'PRT_V5_POD_' + k, V.pod_mat(w))
        V.add_pla_body(c, 'V5_POD_' + k, _build_motor_pod(asm, w, link_z), 'petg',
                       'PETG/ASA recommended (near V5 motor); 5 walls')
        _place_pod_vex_hardware(asm, k, w, z_brg_face=251.0, shaft_len_in=3.0)

    # Place 2 x PLA Idler Pods + Bearing Flats + LS Shafts
    for k in ('ML', 'MR'):
        w = W[k]
        occ, c = A.fresh_component(asm, 'PRT_IDLER_POD_' + k, V.pod_mat(w))
        V.add_pla_body(c, 'IDLER_POD_' + k, _build_idler_pod(asm, w, bogie_outer), 'orange', 'PLA 5 walls')
        _place_pod_vex_hardware(asm, k, w, z_brg_face=251.0, shaft_len_in=2.5)

    for o in asm.occurrences:
        bb = V.sim_bbox_visible(o)
        if bb:
            print(o.name, 'bbox:', [round(v, 1) for v in bb])
