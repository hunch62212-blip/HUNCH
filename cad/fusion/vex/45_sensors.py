# 45_sensors.py - ASM_SENSORS: 1 Pi camera (front) + 3 VEX V5 Distance Sensors (Left, Right, Rear).
# No LiDAR, no OS1 dummies, no antenna fin, no extra sensors.
import math
import aegis_cad as A
import vex_lib as V

P = V.CFG


def run(_context: str):
    if not V.doc_ok():
        return
    asm = A.asm('ASM_SENSORS')
    V.clear_asm_occurrences(asm)

    # ---- 3 x VEX V5 Distance Sensors (Front, Left, Right) with 6 mm PLA standoffs for rear Smart Port clearance ----
    # V5 Distance Sensor.f3d in SIM identity: mounting flange near z=0, sensor lens faces -Z, rear port sticks 4.6 mm behind flange.
    sp_t = 6.0
    _, cs = A.fresh_component(asm, 'PRT_DIST_SPACERS')
    # 1. Left (-Z) spacer & sensor on Port side rail (z = -133.35)
    spL = A.rbox_z(10 * V.PITCH - 25.0, 10 * V.PITCH + 25.0, P['rail_y0'] + 2.0, P['rail_y1'] - 2.0, -P['rail_outer_z'] - sp_t, -P['rail_outer_z'], 3.0)
    A.cut(spL, A.box(10 * V.PITCH - 12.0, 10 * V.PITCH + 12.0, P['rail_y0'] + 4.0, P['rail_y1'] - 4.0, -P['rail_outer_z'] - sp_t - 1.0, -P['rail_outer_z'] + 1.0))
    V.add_pla_body(cs, 'DIST_SPACER_L', spL, 'petg', 'PLA 6 mm spacer for Smart Port clearance')
    V.import_part(asm, 'V5 Distance Sensor.f3d', 'V5_DIST_LEFT',
                  A.mat(10 * V.PITCH, P['rail_y0'] + 12.7, -P['rail_outer_z'] - sp_t))

    # 2. Right (+Z) spacer & sensor on Starboard side rail (z = +133.35)
    spR = A.rbox_z(10 * V.PITCH - 25.0, 10 * V.PITCH + 25.0, P['rail_y0'] + 2.0, P['rail_y1'] - 2.0, P['rail_outer_z'], P['rail_outer_z'] + sp_t, 3.0)
    A.cut(spR, A.box(10 * V.PITCH - 12.0, 10 * V.PITCH + 12.0, P['rail_y0'] + 4.0, P['rail_y1'] - 4.0, P['rail_outer_z'] - 1.0, P['rail_outer_z'] + sp_t + 1.0))
    V.add_pla_body(cs, 'DIST_SPACER_R', spR, 'petg', 'PLA 6 mm spacer for Smart Port clearance')
    V.import_part(asm, 'V5 Distance Sensor.f3d', 'V5_DIST_RIGHT',
                  A.mat(10 * V.PITCH, P['rail_y0'] + 12.7, P['rail_outer_z'] + sp_t, rots=[('y', 180.0)]))

    # 3. Rear (-X) spacer & sensor on Rear Cross Rail (x = -285.75). The front is covered by the camera, so the
    #    three range sensors watch the sides and the rear (backing up to the container and the dock).
    spB = A.rbox_x(-22.5 * V.PITCH - sp_t, -22.5 * V.PITCH, P['rail_y1'] + 0.5, P['deck_y'] - 0.5, -25.0, 25.0, 3.0)
    A.cut(spB, A.box(-22.5 * V.PITCH - sp_t - 1.0, -22.5 * V.PITCH + 1.0, P['rail_y1'] + 3.0, P['deck_y'] - 3.0, -12.0, 12.0))
    V.add_pla_body(cs, 'DIST_SPACER_B', spB, 'petg', 'PLA 6 mm spacer for Smart Port clearance')
    V.import_part(asm, 'V5 Distance Sensor.f3d', 'V5_DIST_REAR',
                  A.mat(-22.5 * V.PITCH - sp_t, P['rail_y1'] + 7.0, 0.0, rots=[('y', 90.0)]))

    # ---- 1 x Single Pi Camera (OV5647) in 3D-printed PLA mount on Front Cross Rail ----
    # Sits centered at x = +273.0, z = 0, lens center y = 272.0, pitched -12 deg downward (clear above Front Distance Sensor)
    cam_x, cam_y, pitch = 273.0, 272.0, -12.0
    dy = P['deck_y']

    def pr(b):
        return A.rot_about(b, 'z', pitch, (cam_x, cam_y, 0.0))

    # PLA Single-Camera Housing + Base Mast bolted to CROSS_FRONT (x = 266.7, 279.4, z = +-12.7)
    _, cm = A.fresh_component(asm, 'PRT_SINGLE_CAM_MOUNT')
    # Base flange on CROSS_FRONT top (y = 242.59 .. 247.59)
    pod = A.rbox_y(258.0, 285.0, dy, dy + 5.0, -22.0, 22.0, 4.0)
    # Column rising to camera pod
    A.union(pod, A.rbox_y(264.0, 278.0, dy + 4.0, cam_y - 10.0, -14.0, 14.0, 3.0))
    # Tilted camera enclosure (32 x 32 x 16 mm) around single OV5647 board (25 x 24 mm)
    box_cam = A.rbox_x(cam_x - 12.0, cam_x + 4.0, cam_y - 16.0, cam_y + 16.0, -16.5, 16.5, 3.0)
    A.cut(box_cam, A.box(cam_x - 13.0, cam_x + 1.5, cam_y - 12.8, cam_y + 12.8, -13.0, 13.0))  # open rear pocket
    A.cut(box_cam, A.cylx(cam_x + 1.0, cam_x + 5.0, cam_y, 0.0, 4.6))                          # single lens hole
    pr(box_cam)
    A.union(pod, box_cam)
    # Two #8-32 clearance holes to bolt onto CROSS_FRONT top flanges at z = +-12.7
    for sz in (-V.PITCH, V.PITCH):
        A.cut(pod, A.hole((266.7, dy + 5.0, sz), (0, -1, 0), P['bolt_832_clr'], 6.0))
    V.add_pla_body(cm, 'SINGLE_CAM_MOUNT', pod, 'asa', 'PLA 4 walls; single-camera mount on front cross rail')

    # Single OV5647 Camera Board (25 x 24 x 9 mm)
    _, cc = A.fresh_component(asm, 'BUY_CAM_SINGLE')
    pcb = A.box(cam_x - 6.0, cam_x - 4.4, cam_y - 12.0, cam_y + 12.0, -12.5, 12.5)
    A.union(pcb, A.box(cam_x - 4.4, cam_x - 1.4, cam_y - 4.25, cam_y + 4.25, -4.25, 4.25))
    A.union(pcb, A.cylx(cam_x - 1.4, cam_x + 3.0, cam_y, 0.0, 3.5))
    pr(pcb)
    A.add_body(cc, 'CAM_OV5647_SINGLE', pcb, 'pcb', 'Single OV5647 Pi camera module')

    for o in asm.occurrences:
        bb = V.sim_bbox_visible(o)
        if bb:
            print(o.name, 'bbox:', [round(v, 1) for v in bb])
