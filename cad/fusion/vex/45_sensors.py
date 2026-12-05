# 45_sensors.py - ASM_SENSORS: the one camera (Pi HQ camera on a VEX mast with a printed pan head) and the three
# V5 Distance Sensors (left, right, rear), plus the two LED headlights under the front deck edge.
import aegis_cad as A
import vex_lib as V

P = V.CFG


def run(_context: str):
    if not V.doc_ok():
        return
    asm = A.asm('ASM_SENSORS')
    V.clear_asm_occurrences(asm)
    yt = P['deck_y1']
    X, Z = P['deck_x'], P['deck_z']
    # ---- camera mast: 12-hole channel standing on the front deck ----
    mx = 262.0
    V.channel(asm, 'CAM_MAST', 12, (0, 1, 0), (-1, 0, 0), (('c', mx), ('lo', yt), ('c', 0.0)))
    foot = A.rbox_y(mx - 30.0, mx + 22.0, yt, yt + 5.0, -30.0, 30.0, 6.0)
    V.part(asm, 'PRT_MAST_FOOT', foot, 'orange', 'PLA foot', printed=True)
    ym = yt + 152.4
    pan = A.cyly(ym, ym + 14.0, mx, 0.0, 26.0)
    A.union(pan, A.rbox_z(mx - 14.0, mx + 14.0, ym + 10.0, ym + 52.0, -30.0, -22.0, 5.0))
    A.union(pan, A.rbox_z(mx - 14.0, mx + 14.0, ym + 10.0, ym + 52.0, 22.0, 30.0, 5.0))
    V.part(asm, 'PRT_PAN_HEAD', pan, 'orange', 'PLA pan/tilt yoke', printed=True)
    cam = A.rbox_x(mx - 22.0, mx + 20.0, ym + 22.0, ym + 58.0, -21.0, 21.0, 5.0)
    V.part(asm, 'PRT_CAM_HOUSING', cam, 'white', 'PLA camera housing', printed=True)
    lens = A.cylx(mx + 20.0, mx + 44.0, ym + 40.0, 0.0, 14.0)
    A.cut(lens, A.cylx(mx + 40.0, mx + 46.0, ym + 40.0, 0.0, 10.5))
    V.part(asm, 'CAM_LENS_BARREL', lens, 'black', '6 mm CS lens')
    V.part(asm, 'CAM_LENS_GLASS', A.cylx(mx + 39.0, mx + 41.0, ym + 40.0, 0.0, 10.5), 'blue', 'lens glass')
    V.part(asm, 'CAM_LED', A.sphere((mx + 21.0, ym + 52.0, 15.0), 2.0), 'green', 'status LED')
    # ---- V5 Distance Sensors: left, right on the side rails ahead of the A-frames, rear on the aft end rail ----
    V.place_box(asm, 'V5 Distance Sensor.f3d', 'V5_DIST_LEFT', [], (('c', 235.0), ('c', 525.0), ('hi', -Z)))
    V.place_box(asm, 'V5 Distance Sensor.f3d', 'V5_DIST_RIGHT', [('y', 180.0)], (('c', 235.0), ('c', 525.0), ('lo', Z)))
    V.place_box(asm, 'V5 Distance Sensor.f3d', 'V5_DIST_REAR', [('y', 90.0)], (('hi', -X), ('c', 525.0), ('c', 0.0)))
    # ---- headlights: printed housings with emissive lens, under the front deck edge ----
    for sz in (-1, 1):
        z = sz * 150.0
        h = A.rbox_x(X - 30.0, X + 4.0, 470.0, 498.0, z - 26.0, z + 26.0, 6.0)
        A.cut(h, A.cylx(X - 2.0, X + 6.0, 484.0, z, 11.0))
        A.union(h, A.box(X - 30.0, X - 10.0, 490.0, 500.0, z - 10.0, z + 10.0))
        V.part(asm, 'PRT_HEADLIGHT_%d' % sz, h, 'black', 'PLA housing', printed=True)
        V.part(asm, 'HEADLIGHT_LENS_%d' % sz, A.cylx(X - 3.0, X + 1.0, 484.0, z, 11.0), 'white', 'LED lens')
    print('ASM_SENSORS', [round(v, 1) for v in V.sim_bbox_visible(A.find_occ(A.root(), 'ASM_SENSORS'))])
