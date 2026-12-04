# 99_verify.py - Verify AEGIS_VEX_1_1 (cube fit, 250mm printer bed fit, cargo tunnel, lift seating, interferences).
import adsk.core
import adsk.fusion
import aegis_cad as A
import vex_lib as V

P = V.CFG


def run(_context: str):
    if not V.doc_ok():
        return
    des = A.design()
    root = A.root()
    fails = 0

    def chk(name, ok, info):
        nonlocal fails
        print(('PASS ' if ok else 'FAIL ') + name + ' | ' + info)
        if not ok:
            fails += 1

    # 1. Collect bounding boxes per top-level assembly & per printable PLA body
    rover_boxes = []
    cargo_boxes = {}
    pla_bodies = []
    for o in root.allOccurrences:
        fp = o.fullPathName
        is_cargo = fp.startswith(('ASM_CARGO40', 'ASM_CARGO20'))
        for i in range(o.component.bRepBodies.count):
            b = o.component.bRepBodies.item(i)
            if not b.isVisible or not b.isLightBulbOn:
                continue
            bb = b.boundingBox
            pts = [adsk.core.Point3D.create(x, y, z)
                   for x in (bb.minPoint.x, bb.maxPoint.x)
                   for y in (bb.minPoint.y, bb.maxPoint.y)
                   for z in (bb.minPoint.z, bb.maxPoint.z)]
            for pt in pts:
                pt.transformBy(o.transform)
            xs = [pt.x * 10.0 for pt in pts]
            ys = [pt.z * 10.0 for pt in pts]
            zs = [-pt.y * 10.0 for pt in pts]
            box = (min(xs), max(xs), min(ys), max(ys), min(zs), max(zs))
            if is_cargo:
                cargo_boxes[b.name] = box
            else:
                rover_boxes.append((o.component.name + '/' + b.name, box))
            if o.component.name.startswith('PRT_') or b.name.startswith(('ROCKER', 'BOGIE', 'V5_POD', 'IDLER_POD', 'PIVOT_DROP', 'DIFF_', 'FRONT_ELEC', 'SINGLE_CAM', 'LIFT_MOTOR_MNT')):
                # Use local body bbox for print orientation dims
                lbb = b.boundingBox
                dims = sorted(((lbb.maxPoint.x - lbb.minPoint.x) * 10.0,
                               (lbb.maxPoint.y - lbb.minPoint.y) * 10.0,
                               (lbb.maxPoint.z - lbb.minPoint.z) * 10.0), reverse=True)
                pla_bodies.append((o.component.name + '/' + b.name, dims))

    xs = [b[0] for _, b in rover_boxes] + [b[1] for _, b in rover_boxes]
    ys = [b[2] for _, b in rover_boxes] + [b[3] for _, b in rover_boxes]
    zs = [b[4] for _, b in rover_boxes] + [b[5] for _, b in rover_boxes]
    L, H, W = max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs)
    chk('rover inside 24-in (610mm) box', max(L, H, W) <= 610.0, 'L=%.1f H=%.1f W=%.1f mm' % (L, H, W))

    # 2. Printer bed fit (250 x 250 x 250 mm) for all PLA parts
    seen_pla = set()
    bed_fails = []
    for nm, dims in pla_bodies:
        if nm in seen_pla:
            continue
        seen_pla.add(nm)
        a, b_dim, c_dim = dims
        fits = (b_dim <= P['bed_max'] and c_dim <= P['bed_max'] and a <= P['bed_z']) or (a <= P['bed_max'] and b_dim <= P['bed_max'])
        if not fits:
            bed_fails.append('%s %s' % (nm, [round(v, 1) for v in dims]))
    chk('all %d PLA parts fit 250x250x250 bed' % len(seen_pla), len(bed_fails) == 0,
        'all fit' if not bed_fails else ', '.join(bed_fails))

    # 3. Cargo tunnel & lift alignment
    plate_y0 = P['lf_low_y'] + P['lf_stroke']
    for tag in ('CG40_SHELL', 'CG20_BOX'):
        if tag in cargo_boxes:
            cb = cargo_boxes[tag]
            chk(tag + ' clears side flanges (+-120.6mm)', cb[4] > -120.6 and cb[5] < 120.6,
                'z=[%.1f, %.1f]' % (cb[4], cb[5]))
            chk(tag + ' pad top meets lift plate (%.1f)' % plate_y0, abs(cb[3] - plate_y0) < 0.2,
                'pad=%.1f plate=%.1f' % (cb[3], plate_y0))

    # 4. Real Fusion interference check on critical moving/tight clearances
    def check_pair(label, occs_a, occs_b):
        objs = adsk.core.ObjectCollection.create()
        for occ in occs_a + occs_b:
            objs.add(occ)
        if objs.count < 2:
            return
        res = des.analyzeInterference(des.createInterferenceInput(objs))
        hits = []
        set_a = set(o.fullPathName for o in occs_a)
        set_b = set(o.fullPathName for o in occs_b)
        for k in range(res.count):
            r = res.item(k)
            b1, b2 = r.entityOne, r.entityTwo
            p1 = b1.assemblyContext.fullPathName if b1.assemblyContext else ''
            p2 = b2.assemblyContext.fullPathName if b2.assemblyContext else ''
            # Cross-group overlap > 0.05 cm3
            cross = (any(p1.startswith(a) for a in set_a) and any(p2.startswith(b) for b in set_b)) or \
                    (any(p2.startswith(a) for a in set_a) and any(p1.startswith(b) for b in set_b))
            if cross and r.interferenceBody.volume > 0.05:
                # Ignore drilled T8 lead-screw pass-throughs in Lift vs C-channel cross rails
                if label == 'Lift vs Chassis' and ('SCREW_' in b1.name or 'SCREW_' in b2.name):
                    continue
                hits.append('%s vs %s (%.2f cm3)' % (b1.name, b2.name, r.interferenceBody.volume))
        chk('no cross-interference: ' + label, len(hits) == 0, 'none' if not hits else '; '.join(hits[:5]))

    by_asm = {o.component.name: o for o in root.occurrences}
    pairs = [
        ('Cargo40 vs Chassis', 'ASM_CARGO40', 'ASM_CHASSIS'),
        ('Cargo40 vs Suspension', 'ASM_CARGO40', 'ASM_SUSPENSION'),
        ('Cargo40 vs Drive', 'ASM_CARGO40', 'ASM_DRIVE'),
        ('Lift vs Power/Brains', 'ASM_LIFT', 'ASM_POWER'),
        ('Lift vs Chassis', 'ASM_LIFT', 'ASM_CHASSIS'),
        ('Lift vs Suspension', 'ASM_LIFT', 'ASM_SUSPENSION'),
        ('Sensors vs Power/Brains', 'ASM_SENSORS', 'ASM_POWER'),
        ('Sensors vs Chassis', 'ASM_SENSORS', 'ASM_CHASSIS'),
        ('Drive vs Chassis', 'ASM_DRIVE', 'ASM_CHASSIS'),
        ('Wheels vs Suspension', 'ASM_WHEELS', 'ASM_SUSPENSION'),
        ('Wheels vs Chassis', 'ASM_WHEELS', 'ASM_CHASSIS'),
    ]
    for lbl, a_nm, b_nm in pairs:
        if a_nm in by_asm and b_nm in by_asm:
            check_pair(lbl, [by_asm[a_nm]], [by_asm[b_nm]])

    # Also check V5_MOTOR_* vs PLA suspension links and vs their own PLA pods (must have 0 unintended overlap)
    if 'ASM_DRIVE' in by_asm and 'ASM_SUSPENSION' in by_asm:
        motors = [o for o in by_asm['ASM_DRIVE'].childOccurrences if 'V5 Motor' in o.component.name]
        links = [o for o in by_asm['ASM_SUSPENSION'].childOccurrences if o.component.name.startswith('PRT_')]
        pods = [o for o in by_asm['ASM_DRIVE'].childOccurrences if o.component.name.startswith('PRT_V5_POD_')]
        if motors and links:
            check_pair('V5 Motors vs PLA Rocker/Bogie', motors, links)
        if motors and pods:
            check_pair('V5 Motors vs PLA Motor Pods', motors, pods)

    print('verify fails = %d' % fails)
    if fails == 0:
        A.app.activeDocument.save('AEGIS_VEX_1_1 verified')
        print('saved AEGIS_VEX_1_1')
