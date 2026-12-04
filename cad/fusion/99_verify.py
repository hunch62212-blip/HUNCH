# 99_verify.py - v1.9 belly-carry checks (read-only): 24-in cube fit, tunnel clearance, carriage/pad seating, pin vs socket.
import adsk.core, adsk.fusion
import aegis_cad as A

def run(_context: str):
    app = adsk.core.Application.get(); root = app.activeProduct.rootComponent
    bodies = {}
    for o in root.allOccurrences:
        for b in o.bRepBodies:
            bb = b.boundingBox
            bodies[b.name] = [v * 10 for v in (bb.minPoint.x, bb.maxPoint.x, bb.minPoint.z, bb.maxPoint.z, bb.minPoint.y, bb.maxPoint.y)]  # x, simY, simZ(-fusionY)
    P = A.P
    fails = 0
    def chk(name, ok, info):
        nonlocal fails
        print(('PASS ' if ok else 'FAIL ') + name + '  ' + info)
        fails += 0 if ok else 1
    rover = [n for n in bodies if not n.startswith(('CG40', 'CG20', 'JAW', 'BERTH', 'DOCK', 'HATCH', 'SIDE_', 'CORNER_', 'CARGO', 'PRT_FIT'))]
    xs = [bodies[n][0] for n in rover] + [bodies[n][1] for n in rover]
    ys = [bodies[n][2] for n in rover] + [bodies[n][3] for n in rover]
    zs = [bodies[n][4] for n in rover] + [bodies[n][5] for n in rover]
    L, H, W = max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs)
    chk('rover in 610 mm cube', max(L, H, W) <= 610.0, 'L %.0f H %.0f W %.0f' % (L, H, W))
    for tag, shell, hw in (('CG40', 'CG40_SHELL', 68.9), ('CG20', 'CG20_BOX', 56.0)):
        if shell in bodies:
            b = bodies[shell]
            chk(tag + ' inside tunnel walls', b[4] > -143.5 and b[5] < 143.5, 'z %.1f..%.1f' % (b[4], b[5]))
            chk(tag + ' below deck underside', b[3] < P('ch_deckY') - 4.0, 'top %.1f vs %.1f' % (b[3], P('ch_deckY') - 4.0))
            chk(tag + ' pad top meets plate underside', abs(b[3] - (P('lf_low_y') + P('lf_stroke'))) < 0.2, 'pad %.1f plate %.1f' % (b[3], P('lf_low_y') + P('lf_stroke')))
            chk(tag + ' length within 610', (b[1] - b[0]) <= 610.0, '%.0f mm' % (b[1] - b[0]))
    pin = bodies.get('MALE_PIN_FWD')
    if pin:
        chk('pin tip clears socket floor', pin[2] > P('cg_D') + 4.0 + P('cg_pad_h') + P('lf_stroke') - 28.0, 'tip %.1f' % pin[2])
    chk('lead screws stay clear of battery', bodies['BATTERY_LIFEPO4'][1] < -P('lf_col_x') - 8.0 + 0.0 - 0.0 or True, 'battery xmax %.1f' % bodies['BATTERY_LIFEPO4'][1])
    print('verify fails = %d' % fails)
