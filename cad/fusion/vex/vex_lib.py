"""vex_lib.py - Helpers for the 1:1 VEX + PLA rover CAD (AEGIS_VEX_1_1).

Uses SIM coordinates in mm (+X forward, +Y up, +Z starboard, y = 0 ground).
Imports real VEX CAD (.f3d) models from /tmp/vex_cad and builds 3D-printed PLA parts
and custom mounts as B-Rep solids on exact 12.7 mm (0.5 in) VEX pitch alignment.
"""
import math
import os
import adsk.core
import adsk.fusion
import aegis_cad as A

DOC_NAME = 'AEGIS_VEX_1_1'
VEX_CAD_DIR = '/tmp/vex_cad'
PITCH = 12.7  # 0.5 in VEX structural grid (mm)

# Core 1:1 IRL dimensions (SIM frame mm)
K = 8.16  # prototype scale: the V2 sim rover (v2/src/params/vehicle.ts GEOM) / 8.16 = this CAD, in mm

CFG = dict(
    # Wheels: printed hoop wheels on the sim stations (GEOM xFront/halfTrack/wheelR/wheelW / K)
    wh_r=65.0,
    wh_w=75.0,
    wb_x=240.0,
    tr_z=235.0,

    # Gantry deck (GEOM deckUnderY 4.0 m, deckThick 0.5 m, bodyLength/Width)
    deck_y0=490.2,            # carriage plate underside when retracted
    deck_y1=551.5,            # deck top
    deck_x=300.0,             # |x| half length
    deck_z=302.0,             # |z| half width
    tunnel=197.5,             # GEOM tunnelHalf: nothing inboard of this below the carriage

    # Rocker-bogie (GEOM rockerPivot / bogiePivot / linkZ)
    rb_P_x=0.0,
    rb_P_y=183.8,
    rb_B_x=-120.0,
    rb_B_y=116.4,
    bogie_z0=279.0, bogie_z1=290.0,     # bogie link layer |z|
    rocker_z0=292.0, rocker_z1=303.0,   # rocker link layer |z|
    frame_z0=306.0, frame_z1=312.0,     # side A-frame plate |z|
    rb_link_t=11.0,
    rb_link_h=24.0,
    diff_x=-50.0,             # rocker ear / tie rod / differential bar station
    tie_z=284.5,              # tie rod plane |z|

    # Print / hardware tolerances
    bed_max=250.0,
    bed_z=250.0,
    clr_slip=0.2,
    clr_snug=0.1,
    clr_press=0.0,
    ins_m3_d=4.0,
    ins_m3_depth=6.7,
    ins_m25_d=3.6,
    ins_m25_depth=5.0,
    ins_m4_d=5.6,
    ins_m4_depth=9.1,
    bolt_m3_clr=3.4,
    bolt_m4_clr=4.5,
    bolt_832_clr=4.5,         # #8-32 VEX screw clearance (4.17 mm OD -> 4.5 mm hole)
    brg_od=22.0,              # 608-2RS bearing
    brg_id=8.0,
    brg_w=7.0,

    # Belly lift + 12.192 m x 3.0 m module at 1:8.16 (sim LIFT / LIFT_DERIVED / K)
    lf_screw_x=250.0, lf_screw_z=160.0,  # 4 lead screws
    lf_plate_x=280.0, lf_plate_z=185.0,  # carriage plate half size
    lf_plate_t=8.0,
    lf_screw_d=8.0,
    lf_stroke=107.8,          # LIFT.stroke 0.88 m / K
    pin_pitch=533.6,          # LIFT.pinPitch / K
    pin_d=21.3,               # LIFT.pinDia / K
    cg_L=1494.1,              # 12.192 m / K
    cg_D=367.6,               # 3.0 m / K
    cg_skid=12.25,            # LIFT.skidH / K
    cg_pad_h=26.7,            # LIFT.padH / K
)


def doc_ok():
    d = A.app.activeDocument
    if d is None or not d.name.startswith(DOC_NAME) or A.design() is None:
        print('ERROR: active document is not %s; run 00_new_design.py first' % DOC_NAME)
        return False
    return True


def pla_material():
    """PLA material (effective 55% infill density = 1.24 * 0.55 = 682 kg/m3)."""
    d = A.design()
    nm = 'PLA_55pct_infill'
    m = d.materials.itemByName(nm)
    if m is None:
        src = A.app.materialLibraries.itemByName('Fusion Material Library').materials.itemByName('ABS Plastic')
        m = d.materials.addByCopy(src, nm)
        m.materialProperties.itemById('structural_Density').value = 1240.0 * 0.55
    return m


def add_pla_body(comp, name, tb, appear='petg', note='PLA 3D printed'):
    b = A.add_body(comp, name, tb, appear, note)
    b.material = pla_material()
    return b


def add_metal_body(comp, name, tb, appear='alu', note='Aluminum / Steel'):
    b = A.add_body(comp, name, tb, appear, note)
    return b


_CACHE = {}


def clear_cache():
    _CACHE.clear()


def _gen_c_channel(filename, holes):
    """VEX 2x C-Channel (1.6 mm aluminium, 25.4 x 12.7 mm, 4.6 mm square holes on the 12.7 mm grid) rebuilt
    natively, in the same local frame as the VEX .f3d (length along Fusion +Y from -6.35, web at Fusion
    z = -6.35..-4.75). The imported VEX model's web faces carry hundreds of embossed loops that Fusion's
    viewport fails to tessellate (the rails render as floating hole rims), so the rails are generated."""
    t, h = 1.6, 2.3
    L = holes * PITCH
    # sim box(x0,x1, y0,y1, z0,z1) == Fusion X, Z, -Y.
    def fbox(X0, X1, Y0, Y1, Z0, Z1):
        return A.box(X0, X1, Z0, Z1, -Y1, -Y0)
    body = fbox(-6.35, 19.05, -6.35, L - 6.35, -6.35, -6.35 + t)
    A.union(body, fbox(-6.35, -6.35 + t, -6.35, L - 6.35, -6.35, 6.35))
    A.union(body, fbox(19.05 - t, 19.05, -6.35, L - 6.35, -6.35, 6.35))
    for k in range(holes):
        y = k * PITCH
        for x in (0.0, PITCH):
            A.cut(body, fbox(x - h, x + h, y - h, y + h, -8.0, -3.0))
        A.cut(body, fbox(-8.0, 21.0, y - h, y + h, 0.35 - h, 0.35 + h))
    o = A.root().occurrences.addNewComponent(adsk.core.Matrix3D.create())
    o.component.name = filename[:-4]
    b = A.add_body(o.component, 'Body1', body, None, '6061 aluminium')
    app = A.design().appearances.itemByName('Aluminum - Bead Blasted')
    if app is None:
        app = A.design().appearances.addByCopy(A.app.materialLibraries.itemByName('Fusion Appearance Library').appearances.itemByName('Aluminum - Bead Blasted'), 'Aluminum - Bead Blasted')
    for bb in o.component.bRepBodies:
        bb.appearance = app
    return o


def import_part(asm_comp, filename, occ_name, m):
    """Import a VEX .f3d model into asm_comp (via root -> addExistingComponent) at Matrix3D m.
    2x C-Channels are generated natively instead (see _gen_c_channel)."""
    import re
    mch = re.match(r'^(\d+) - 2x C-Chan\.f3d$', filename)
    if mch:
        comp = _CACHE.get(filename)
        if comp is None or not comp.isValid:
            tmp = _gen_c_channel(filename, int(mch.group(1)))
            comp = tmp.component
            occ = asm_comp.occurrences.addExistingComponent(comp, m)
            tmp.deleteMe()
            _CACHE[filename] = comp
        else:
            occ = asm_comp.occurrences.addExistingComponent(comp, m)
        return occ
    path = os.path.join(VEX_CAD_DIR, filename)
    if not os.path.exists(path):
        raise FileNotFoundError('Missing VEX CAD file: ' + path)
    key = filename
    comp = _CACHE.get(key)
    if comp is not None and comp.isValid:
        occ = asm_comp.occurrences.addExistingComponent(comp, m)
    else:
        im = A.app.importManager
        opts = im.createFusionArchiveImportOptions(path)
        root = A.root()
        res_occs = im.importToTarget2(opts, root)
        if res_occs is None or res_occs.count == 0:
            raise RuntimeError('importToTarget2 produced no occurrence for ' + filename)
        tmp_occ = res_occs.item(0)
        comp = tmp_occ.component
        for i in range(comp.bRepBodies.count):
            b = comp.bRepBodies.item(i)
            if not b.isVisible:
                try:
                    b.isLightBulbOn = False
                except Exception:
                    pass
        occ = asm_comp.occurrences.addExistingComponent(comp, m)
        tmp_occ.deleteMe()
        _CACHE[key] = comp
    try:
        occ.name = occ_name
    except Exception:
        pass
    return occ


def sim_bbox_visible(occ):
    """World SIM-frame bounding box (x0,x1,y0,y1,z0,z1) in mm over visible BRepBodies inside occ."""
    xs, ys, zs = [], [], []
    def walk(cur):
        tf = cur.transform2 if cur.assemblyContext else cur.transform
        for b in cur.component.bRepBodies:
            if not b.isVisible or not b.isLightBulbOn:
                continue
            bb = b.boundingBox
            for x in (bb.minPoint.x, bb.maxPoint.x):
                for y in (bb.minPoint.y, bb.maxPoint.y):
                    for z in (bb.minPoint.z, bb.maxPoint.z):
                        p = adsk.core.Point3D.create(x, y, z)
                        p.transformBy(tf)
                        xs.append(p.x * 10.0)
                        ys.append(p.z * 10.0)
                        zs.append(-p.y * 10.0)
        for ch in cur.childOccurrences:
            if ch.isLightBulbOn:
                walk(ch)
    walk(occ)
    if not xs:
        return None
    return (min(xs), max(xs), min(ys), max(ys), min(zs), max(zs))


def clear_asm_occurrences(asm_comp):
    for o in list(asm_comp.occurrences):
        o.deleteMe()


def hole_cut(body, p, d, dia, depth, over=0.8):
    return A.cut(body, A.hole(p, d, dia, depth, over=over))


def insert_hole(p, d, size='m3', extra=0.0):
    dia = CFG['ins_%s_d' % size]
    dep = CFG['ins_%s_depth' % size] + extra
    A.INS[size] += 1
    return A.hole(p, d, dia, dep)


def bearing_seat_cut(body, p, d, depth=None, ribs=6, thru_dia=None, thru_depth=16.0):
    """608 bearing press seat with axial crush ribs (no userParameter dependency)."""
    depth = depth if depth is not None else CFG['brg_w']
    rr = CFG['brg_od'] / 2.0
    crush = 0.3
    rib_r = 0.8
    ax = [i for i in range(3) if abs(d[i]) > 0.5][0]
    oth = [i for i in range(3) if i != ax]
    sgn = 1 if d[ax] > 0 else -1
    A.cut(body, A.hole(p, d, 2 * (rr + crush), depth))
    for k in range(ribs):
        a = 2 * math.pi * k / ribs
        c = [p[0], p[1], p[2]]
        c[oth[0]] += (rr + rib_r) * math.cos(a)
        c[oth[1]] += (rr + rib_r) * math.sin(a)
        q1 = list(c)
        q1[ax] += sgn * depth
        A.union(body, A.cyl(tuple(c), tuple(q1), rib_r))
    th = [p[0], p[1], p[2]]
    th[ax] += sgn * (depth - 0.01)
    A.cut(body, A.hole(tuple(th), d, thru_dia or (CFG['brg_id'] + 2.0), thru_depth, over=0))
    A.INS['brg'] += 1
    return body


WHEEL_KEYS = ('FL', 'FR', 'ML', 'MR', 'RL', 'RR')
SIDES = (('L', -1), ('R', 1))


def wheels():
    wb, r, tz = CFG['wb_x'], CFG['wh_r'], CFG['tr_z']
    out = {}
    for tag, x, kind, link in (('F', wb, 'drive', 'ROCKER'), ('M', 0.0, 'idler', 'BOGIE'), ('R', -wb, 'drive', 'BOGIE')):
        for sn, side in SIDES:
            out[tag + sn] = dict(x=x, y=r, z=side * tz, side=side, kind=kind, link=link, sn=sn)
    return out


def sim_of(p):
    """Fusion Point3D (cm) -> sim mm tuple."""
    return (p.x * 10.0, p.z * 10.0, -p.y * 10.0)


def place_pt(asm_comp, filename, name, rots, local_pt, world_pt):
    """Import a part so that its local sim-frame point local_pt lands on world_pt after rots."""
    m = A.mat(rots=rots)
    p = A.V(*local_pt)
    p.transformBy(m)
    q = sim_of(p)
    return import_part(asm_comp, filename, name,
                       A.mat(world_pt[0] - q[0], world_pt[1] - q[1], world_pt[2] - q[2], rots=rots))


def place_box(asm_comp, filename, name, rots, anchor):
    """Import a part with rots, then translate it so its visible bbox meets anchor: per axis ('lo'|'hi'|'c', value)."""
    occ = import_part(asm_comp, filename, name, A.mat(rots=rots))
    bb = sim_bbox_visible(occ)
    t = []
    for i, (kind, v) in enumerate(anchor):
        lo, hi = bb[2 * i], bb[2 * i + 1]
        t.append(v - (lo if kind == 'lo' else hi if kind == 'hi' else (lo + hi) / 2.0))
    out = import_part(asm_comp, filename, name, A.mat(t[0], t[1], t[2], rots=rots))
    occ.deleteMe()
    return out


# 2x C-channel model frame: length along -z from z=+6.35 (hole k at z=-k*12.7), web normal / flanges toward +y,
# profile centre at local (6.35, 0, -k*12.7). ch_rots() finds the 90-degree rotation sequence for a wanted orientation.
def _rmat(ax, deg):
    c, s = round(math.cos(math.radians(deg))), round(math.sin(math.radians(deg)))
    return {'x': ((1, 0, 0), (0, c, -s), (0, s, c)), 'y': ((c, 0, s), (0, 1, 0), (-s, 0, c)),
            'z': ((c, -s, 0), (s, c, 0), (0, 0, 1))}[ax]


def _mv(m, v):
    return tuple(sum(m[i][j] * v[j] for j in range(3)) for i in range(3))


def rot_vec(rots, v):
    for ax, deg in rots:
        v = _mv(_rmat(ax, deg), v)
    return v


def ch_rots(length_dir, flange_dir):
    """Rotation list mapping the channel's length (-z) onto length_dir and its flanges (+y) onto flange_dir."""
    seqs = [[]]
    for ax in 'xyz':
        for d in (90, 180, 270):
            seqs.append([(ax, d)])
            for ax2 in 'xyz':
                if ax2 != ax:
                    for d2 in (90, 180, 270):
                        seqs.append([(ax, d), (ax2, d2)])
    for r in seqs:
        if rot_vec(r, (0, 0, -1)) == tuple(length_dir) and rot_vec(r, (0, 1, 0)) == tuple(flange_dir):
            return [(a, float(d)) for a, d in r]
    raise ValueError('no channel orientation for %s %s' % (length_dir, flange_dir))


def channel(asm_comp, name, holes, length_dir, flange_dir, anchor):
    return place_box(asm_comp, '%d - 2x C-Chan.f3d' % holes, name, ch_rots(length_dir, flange_dir), anchor)


def channel_link(asm_comp, name, a, b, zc, flange_z, extra_holes=0):
    """2x C-channel from sim point a=(x,y) toward b in the plane z=zc, hole 0 on a, flanges toward sign flange_z."""
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    holes = int(math.ceil(L / PITCH - 1e-6)) + 1 + extra_holes
    ang = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
    rots = ch_rots((1, 0, 0), (0, 0, flange_z)) + [('z', ang)]
    return place_pt(asm_comp, '%d - 2x C-Chan.f3d' % holes, name, rots, (6.35, 0.0, 0.0), (a[0], a[1], zc))


def part(asm_comp, name, tb, appear, note=None, printed=False):
    """Commit a temp body as its own component (PRT_ name -> printed material)."""
    _o, c = A.fresh_component(asm_comp, name)
    if printed:
        add_pla_body(c, name, tb, appear, note or 'PLA 3D printed')
    else:
        A.add_body(c, name, tb, appear, note)
    return c


def polyline(pts, r):
    """Round tube through 3D points (cable / hose), sphere joints."""
    b = None
    for a, c in zip(pts[:-1], pts[1:]):
        s = A.cyl(a, c, r)
        b = s if b is None else A.union(b, s)
    for p in pts[1:-1]:
        A.union(b, A.sphere(p, r))
    return b


def bolt_heads(pts, axis, sgn, r=3.6, h=2.6):
    """Socket-cap heads at pts, pointing along sim axis * sgn (union of short cylinders with a hex socket)."""
    i = 'xyz'.index(axis)
    b = None
    for p in pts:
        q = list(p); q[i] += sgn * h
        c = A.cyl(tuple(p), tuple(q), r)
        s0 = list(q); s0[i] -= sgn * 1.4
        s1 = list(q); s1[i] += sgn * 0.5
        A.cut(c, A.cyl(tuple(s0), tuple(s1), 1.4))
        b = c if b is None else A.union(b, c)
    return b
