"""AEGIS-V1 prototype CAD helper library (Fusion 360 Python API).

Frames
------
Scripts work in the SIM frame, in millimetres:  +X forward, +Y up, +Z right, y = 0 is the ground.
Fusion is Z-up, so every point goes through V(): sim (x, y, z) mm -> Fusion (x, -z, y) cm.
(Proper rotation: det = +1, so handedness is preserved.)  Fusion internal unit is cm; never pass
raw mm to the API.

Geometry is built as temporary B-Rep solids (box / cyl / union / cut) and committed with add_body(),
which wraps them in a base feature.  Every dimension comes from User Parameters via P(); re-running a
script rebuilds its components from the current parameter values.

Import in a script (the MCP sends code text, so __file__ is unavailable):
    CAD_DIR = r'<repo>/cad/fusion'
    sys.path.insert(0, CAD_DIR + '/lib'); import aegis_cad as A; importlib.reload(A)
"""
import adsk.core, adsk.fusion, math, json, os

app = adsk.core.Application.get()
TBM = adsk.fusion.TemporaryBRepManager.get()
MM = 0.1                       # mm -> cm
DOC_PREFIX = 'AEGIS_PROTO_v1_9'   # belly-carry rebuild: a Save As copy of AEGIS_PROTO_v1_8, which stays untouched
DOC_NAME = 'AEGIS_PROTO_v1_9'

# --------------------------------------------------------------------------- document / params
def design():
    return adsk.fusion.Design.cast(app.activeProduct)

def root():
    return design().rootComponent

def doc_ok():
    """True when the active document is the AEGIS design (prints an error otherwise)."""
    d = app.activeDocument
    if d is None or not d.name.startswith(DOC_PREFIX) or design() is None:
        print('ERROR: active document is not %s*; run 00_new_design.py first' % DOC_PREFIX)
        return False
    return True

def P(name):
    """User parameter as a python float: mm for length params, degrees for angle params, raw otherwise."""
    p = design().userParameters.itemByName(name)
    if p is None:
        raise KeyError('missing user parameter ' + name)
    u = p.unit
    if u == 'mm':
        return p.value * 10.0
    if u == 'cm':
        return p.value * 10.0
    if u == 'm':
        return p.value * 1000.0
    if u in ('deg', '°'):
        return math.degrees(p.value)
    return p.value

def ps():
    """Print layout scale print_s = sim_K / print_K (FUSION2): multiply sim-derived literal mm values by this."""
    return P('print_s')

def pexpr(name):
    return name   # parameter name usable directly in ValueInput.createByString

# --------------------------------------------------------------------------- coordinates
def V(x, y, z):
    """sim mm -> Fusion Point3D (cm)."""
    return adsk.core.Point3D.create(x * MM, -z * MM, y * MM)

def VV(x, y, z):
    """sim direction -> Fusion Vector3D (unit not enforced)."""
    return adsk.core.Vector3D.create(x, -z, y)

AX = {'x': (1, 0, 0), 'y': (0, 1, 0), 'z': (0, 0, 1)}

def mat(tx=0.0, ty=0.0, tz=0.0, rx=0.0, ry=0.0, rz=0.0, rots=None):
    """Matrix3D for an occurrence: rotations (deg, about SIM axes through the origin) applied in order, then a
    world translation (mm).  Use rots=[('z', a), ('y', 180)] for an explicit order (first item applied first);
    otherwise rx, ry, rz are applied in that order."""
    seq = rots if rots is not None else [('x', rx), ('y', ry), ('z', rz)]
    o = adsk.core.Point3D.create(0, 0, 0)
    m = adsk.core.Matrix3D.create()
    for ax, ang in seq:
        if ang:
            r = adsk.core.Matrix3D.create()
            r.setToRotation(math.radians(ang), VV(*AX[ax]), o)
            m.transformBy(r)          # m = r * m  -> later rotations act in the world frame (applied after earlier ones)
    m.translation = adsk.core.Vector3D.create(tx * MM, -tz * MM, ty * MM)
    return m

# --------------------------------------------------------------------------- appearances
COLORS = {
    'orange': (255, 110, 0), 'grey': (140, 140, 145), 'darkgrey': (70, 70, 75), 'yellow': (255, 200, 0),
    'white': (240, 240, 240), 'gold': (212, 175, 55), 'red': (210, 25, 25), 'black': (25, 25, 28),
    'petg': (60, 130, 175), 'asa': (45, 45, 50), 'tpu': (230, 230, 60), 'green': (30, 150, 70),
    'alu': (190, 195, 200), 'steel': (120, 125, 135), 'wood': (200, 160, 100), 'rubber': (35, 35, 38),
    'blue': (40, 90, 220), 'pcb': (20, 110, 60),
}
_BASE = {'blue_t': 'Plastic - Translucent Glossy (Blue)'}

def appearance(key):
    """Design-local appearance (created on demand). key: COLORS name, or 'buy' for translucent blue."""
    d = design()
    nm = 'AEG_' + key
    a = d.appearances.itemByName(nm)
    if a is not None:
        return a
    lib = app.materialLibraries.itemByName('Fusion Appearance Library')
    if key == 'buy':
        base = lib.appearances.itemByName(_BASE['blue_t'])
        return d.appearances.addByCopy(base, nm)
    base = lib.appearances.itemByName('Plastic - Matte (White)')
    a = d.appearances.addByCopy(base, nm)
    r, g, b = COLORS[key]
    for prop in a.appearanceProperties:
        if prop.name == 'Color':
            cp = adsk.core.ColorProperty.cast(prop)
            if cp:
                cp.value = adsk.core.Color.create(r, g, b, 255)
                break
    return a

# --------------------------------------------------------------------------- solids (temporary B-Rep)
def box(x0, x1, y0, y1, z0, z1):
    """Axis-aligned box in sim mm (any order of bounds)."""
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    c = V((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
    o = adsk.core.OrientedBoundingBox3D.create(c, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
                                               (x1 - x0) * MM, (z1 - z0) * MM, (y1 - y0) * MM)
    return TBM.createBox(o)

def cyl(p0, p1, r):
    """Cylinder from sim point p0 to p1 (mm), radius r."""
    return TBM.createCylinderOrCone(V(*p0), r * MM, V(*p1), r * MM)

def cone(p0, r0, p1, r1):
    return TBM.createCylinderOrCone(V(*p0), r0 * MM, V(*p1), r1 * MM)

def cylx(x0, x1, y, z, r): return cyl((x0, y, z), (x1, y, z), r)
def cyly(y0, y1, x, z, r): return cyl((x, y0, z), (x, y1, z), r)
def cylz(z0, z1, x, y, r): return cyl((x, y, z0), (x, y, z1), r)

def sphere(c, r):
    return TBM.createSphere(V(*c), r * MM)

def copy(b):
    return TBM.copy(b)

def union(a, *bs):
    for b in bs:
        if b is not None:
            TBM.booleanOperation(a, b, adsk.fusion.BooleanTypes.UnionBooleanType)
    return a

def cut(a, *bs):
    for b in bs:
        if b is not None:
            TBM.booleanOperation(a, b, adsk.fusion.BooleanTypes.DifferenceBooleanType)
    return a

def inter(a, b):
    TBM.booleanOperation(a, b, adsk.fusion.BooleanTypes.IntersectionBooleanType)
    return a

def move(b, tx=0.0, ty=0.0, tz=0.0, rx=0.0, ry=0.0, rz=0.0):
    """Transform a temp body in place (rotate about the sim origin first, then translate). Returns the body."""
    TBM.transform(b, mat(tx, ty, tz, rx, ry, rz))
    return b

def rot_about(b, axis, deg, center):
    """Rotate temp body about a sim axis line through center (mm)."""
    m = adsk.core.Matrix3D.create()
    m.setToRotation(math.radians(deg), VV(*AX[axis]), V(*center))
    TBM.transform(b, m)
    return b

def rbox_z(x0, x1, y0, y1, z0, z1, r):
    """Box with its four edges parallel to Z rounded (radius r) - plate outlines."""
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    r = min(r, (x1 - x0) / 2.0, (y1 - y0) / 2.0)
    if r <= 0.01:
        return box(x0, x1, y0, y1, z0, z1)
    b = box(x0 + r, x1 - r, y0, y1, z0, z1)
    union(b, box(x0, x1, y0 + r, y1 - r, z0, z1))
    for cx in (x0 + r, x1 - r):
        for cy_ in (y0 + r, y1 - r):
            union(b, cylz(z0, z1, cx, cy_, r))
    return b

def rbox_x(x0, x1, y0, y1, z0, z1, r):
    """Box with edges parallel to X rounded."""
    r = min(r, (y1 - y0) / 2.0, (z1 - z0) / 2.0)
    b = box(x0, x1, y0 + r, y1 - r, z0, z1)
    union(b, box(x0, x1, y0, y1, z0 + r, z1 - r))
    for cy_ in (y0 + r, y1 - r):
        for cz in (z0 + r, z1 - r):
            union(b, cylx(x0, x1, cy_, cz, r))
    return b

def rbox_y(x0, x1, y0, y1, z0, z1, r):
    """Box with edges parallel to Y rounded (plan-view rounded rectangle)."""
    x0, x1 = sorted((x0, x1)); z0, z1 = sorted((z0, z1))
    r = min(r, (x1 - x0) / 2.0, (z1 - z0) / 2.0)
    if (x1 - x0) - 2 * r < 0.02 and (z1 - z0) - 2 * r < 0.02:   # fully round (circle): no zero-width boxes
        return cyly(y0, y1, (x0 + x1) / 2.0, (z0 + z1) / 2.0, r)
    b = box(x0 + r, x1 - r, y0, y1, z0, z1) if (x1 - x0) - 2 * r >= 0.02 else box(x0, x1, y0, y1, z0 + r, z1 - r)
    if (x1 - x0) - 2 * r >= 0.02 and (z1 - z0) - 2 * r >= 0.02:
        union(b, box(x0, x1, y0, y1, z0 + r, z1 - r))
    for cx in (x0 + r, x1 - r):
        for cz in (z0 + r, z1 - r):
            union(b, cyly(y0, y1, cx, cz, r))
    return b

def bar_xy(p0, p1, w, z0, z1):
    """Stadium-shaped bar in the sim XY plane: ends at p0/p1 (mm), width w, extruded z0..z1."""
    (ax, ay), (bx, by) = p0, p1
    L = math.hypot(bx - ax, by - ay)
    ang = math.degrees(math.atan2(by - ay, bx - ax))
    b = box(0, L, -w / 2.0, w / 2.0, z0, z1)
    union(b, cylz(z0, z1, 0, 0, w / 2.0), cylz(z0, z1, L, 0, w / 2.0))
    rot_about(b, 'z', ang, (0, 0, 0))
    return move(b, ax, ay, 0)

def tube_x(x0, x1, y, z, ro, ri):
    x0, x1 = min(x0, x1), max(x0, x1)      # FUSION2: a reversed range left 1 mm solid caps in the bore (port-side 608s)
    b = cylx(x0, x1, y, z, ro)
    return cut(b, cylx(x0 - 1, x1 + 1, y, z, ri))

def tube_z(z0, z1, x, y, ro, ri):
    z0, z1 = min(z0, z1), max(z0, z1)
    b = cylz(z0, z1, x, y, ro)
    return cut(b, cylz(z0 - 1, z1 + 1, x, y, ri))

def tube_y(y0, y1, x, z, ro, ri):
    y0, y1 = min(y0, y1), max(y0, y1)
    b = cyly(y0, y1, x, z, ro)
    return cut(b, cyly(y0 - 1, y1 + 1, x, z, ri))

# --------------------------------------------------------------------------- holes, inserts, bearings
INS = {'m3': 0, 'm25': 0, 'm4': 0, 'm5': 0, 'brg': 0}      # counters, flushed to body attributes by add_body

def hole(p, d, dia, depth, over=0.6):
    """Cutting cylinder starting at surface point p, going along unit sim direction d for `depth` mm
    (and `over` mm back out of the surface)."""
    p0 = (p[0] - d[0] * over, p[1] - d[1] * over, p[2] - d[2] * over)
    p1 = (p[0] + d[0] * depth, p[1] + d[1] * depth, p[2] + d[2] * depth)
    return cyl(p0, p1, dia / 2.0)

def cbore(p, d, dia, depth, cdia, cdepth):
    """Clearance hole with counterbore (head recess) - dia through `depth`, cdia for the first cdepth."""
    h = hole(p, d, dia, depth)
    return union(h, hole(p, d, cdia, cdepth))

def insert_hole(p, d, size='m3', extra=0.0):
    """Blind heat-set insert hole: depth = insert length + 1 mm (plan 1.3), no chamfer."""
    INS[size] += 1
    return hole(p, d, P('ins_%s_d' % size), P('ins_%s_depth' % size) + extra)

def insert_boss(p, d, size='m3', length=None):
    """Solid boss around an insert hole: OD ins_*_boss (>= insert OD + 2*wall_min), starting at p going along d."""
    od = P('ins_%s_boss' % size) if size != 'm25' else P('ins_m25_d') + 2 * P('wall_min')
    L = length if length is not None else P('ins_%s_depth' % size) + 1.0
    p1 = (p[0] + d[0] * L, p[1] + d[1] * L, p[2] + d[2] * L)
    return cyl(p, p1, od / 2.0)

def bearing_seat_cut(body, p, d, depth=None, ribs=6, thru_dia=None, thru_depth=None):
    """608 press seat cut into `body` at surface point p going along unit direction d.
    Bore = brg_od + 2*clr_press + 2*crush_rib; `ribs` axial crush ribs (inner edge at the nominal press
    radius, i.e. interference = crush_rib at the ribs) are added back.  A shaft through-hole (thru_dia,
    default brg_id + 2) continues behind the seat for thru_depth (default 14 mm).  Returns body."""
    depth = depth if depth is not None else P('brg_w')
    rr = (P('brg_od') + 2 * P('clr_press')) / 2.0
    rib_r = 0.8
    ax = [i for i in range(3) if abs(d[i]) > 0.5][0]
    oth = [i for i in range(3) if i != ax]
    sgn = 1 if d[ax] > 0 else -1
    cut(body, hole(p, d, 2 * (rr + P('crush_rib')), depth))
    for k in range(ribs):
        a = 2 * math.pi * k / ribs
        c = [p[0], p[1], p[2]]
        c[oth[0]] += (rr + rib_r) * math.cos(a)
        c[oth[1]] += (rr + rib_r) * math.sin(a)
        q1 = list(c); q1[ax] += sgn * depth
        union(body, cyl(tuple(c), tuple(q1), rib_r))
    th = [p[0], p[1], p[2]]
    th[ax] += sgn * (depth - 0.01)
    cut(body, hole(tuple(th), d, thru_dia or (P('brg_id') + 2.0), thru_depth or 14.0, over=0))
    INS['brg'] += 1
    return body

# --------------------------------------------------------------------------- components
import re as _re
def bn(name):
    """Component base name: Fusion appends ' (1)' when a deleted component of that name is still in the undo history."""
    return _re.sub(r' \(\d+\)$', '', name)

def find_occ(parent_comp, name):
    for o in parent_comp.occurrences:
        if bn(o.component.name) == name:
            return o
    return None

def asm(name):
    """Top-level ASM_ component occurrence (find or create), identity transform. Returns component."""
    o = find_occ(root(), name)
    if o is None:
        o = root().occurrences.addNewComponent(adsk.core.Matrix3D.create())
        o.component.name = name
    return o.component

def fresh_component(parent_comp, name, m=None):
    """Delete every occurrence of a component called `name` under parent_comp and create it anew
    (identity transform).  Returns (occurrence, component).  Idempotent re-run helper."""
    for o in list(parent_comp.occurrences):
        if bn(o.component.name) == name:
            o.deleteMe()
    o = parent_comp.occurrences.addNewComponent(m if m is not None else adsk.core.Matrix3D.create())
    o.component.name = name
    return o, o.component


def place(parent_comp, comp, m):
    """Add another occurrence of an existing component with matrix m (from mat())."""
    return parent_comp.occurrences.addExistingComponent(comp, m)

PETG_NAME = 'PETG_55pct_infill'
PETG_DENSITY_KG_M3 = 1270.0 * 0.55          # rho_petg 1.27 g/cm3 x infill_eff 0.55 (params.csv); Fusion density unit is kg/m3
PRINTED_PREFIXES = ('PRT_', 'WHEEL_', 'CG')  # printed parts and cargo dummies; BUY_* / REF_* keep the default material

def petg_material():
    """Design material for printed parts (PET Plastic copy, effective density = PETG x infill). Created on demand."""
    d = design()
    m = d.materials.itemByName(PETG_NAME)
    if m is None:
        src = adsk.core.Application.get().materialLibraries.itemByName('Fusion Material Library').materials.itemByName('PET Plastic')
        m = d.materials.addByCopy(src, PETG_NAME)
        m.materialProperties.itemById('structural_Density').value = PETG_DENSITY_KG_M3
    return m

def add_body(comp, name, tb, appear=None, material_note=None):
    """Commit a temporary body to `comp` as a named solid (base feature).  Flushes insert counters to
    body attributes group 'aegis'.  Returns the BRepBody."""
    bf = comp.features.baseFeatures.add()
    bf.startEdit()
    b = comp.bRepBodies.add(tb, bf)
    b.name = name
    bf.finishEdit()
    b.name = name
    for bb in comp.bRepBodies:         # re-find (the body object can be stale after finishEdit)
        if bb.name == name:
            b = bb
    if appear:
        b.appearance = appearance(appear) if isinstance(appear, str) else appear
    if comp.name.startswith(PRINTED_PREFIXES):
        b.material = petg_material()    # otherwise Fusion defaults to Steel and every mass is ~11x too high
    for k, v in INS.items():
        if v:
            b.attributes.add('aegis', 'n_' + k, str(v))
        INS[k] = 0
    if material_note:
        b.attributes.add('aegis', 'material', material_note)
    return b

def bbox_mm(body):
    """Sim-frame bounding box (x0,x1,y0,y1,z0,z1) in mm of a BRepBody (world space of its component)."""
    bb = body.boundingBox
    lo, hi = bb.minPoint, bb.maxPoint
    zs = sorted((-hi.y * 10, -lo.y * 10))
    return (lo.x * 10, hi.x * 10, lo.z * 10, hi.z * 10, zs[0], zs[1])

def dims_sorted(body):
    b = bbox_mm(body)
    return sorted((b[1] - b[0], b[3] - b[2], b[5] - b[4]), reverse=True)

# --------------------------------------------------------------------------- bed split
def bed_fits(dims, bed=None, bedz=None):
    """Plan 7.4 rule: sorted dims a>=b>=c: (b,c <= bed and a <= bed_z) or (a,b <= bed)."""
    bed = bed if bed is not None else P('bed_max')
    bedz = bedz if bedz is not None else P('bed_z')
    a, b, c = dims
    return (b <= bed and c <= bed and a <= bedz) or (a <= bed and b <= bed)

def split_keyed(tb, axis, at, keys, key_w=14.0, key_h=6.0, key_depth=10.0, bolt='m3', toward=1, bolt_len=30.0):
    """Split a temp body at the plane axis=at into (half_lo, half_hi) joined by tongue-and-groove keys.
    `keys` = list of (u, v) positions in the plane (the two non-split axes in x,y,z order).  The tongue
    (key_w x key_h, protruding key_depth into half_hi) is part of half_lo; the groove in half_hi is
    clr_snug oversized per side.  Each key also gets an M3 bolt along the split axis: clearance hole
    through half_lo's tongue, heat-set insert hole in half_hi.  Returns (lo, hi).
    NOTE: in the plane, key_w runs along the first in-plane axis, key_h along the second."""
    ai = 'xyz'.index(axis)
    oth = [i for i in range(3) if i != ai]
    big = 5000.0
    def half(sign):
        lo = [-big, -big, -big]; hi = [big, big, big]
        if sign < 0:
            hi[ai] = at
        else:
            lo[ai] = at
        return box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2])
    lo_b = inter(copy(tb), half(-1))
    hi_b = inter(copy(tb), half(+1))
    snug = P('clr_snug')
    for (u, v) in keys:
        def mk(w, h, d0, d1, grow=0.0):
            mn = [0, 0, 0]; mx = [0, 0, 0]
            mn[ai] = at + d0; mx[ai] = at + d1
            mn[oth[0]] = u - w / 2 - grow; mx[oth[0]] = u + w / 2 + grow
            mn[oth[1]] = v - h / 2 - grow; mx[oth[1]] = v + h / 2 + grow
            return box(mn[0], mx[0], mn[1], mx[1], mn[2], mx[2])
        union(lo_b, mk(key_w, key_h, -0.5, key_depth))
        cut(hi_b, mk(key_w, key_h, -0.5, key_depth + snug, grow=snug))
        # M3 bolt along the split axis: clearance hole through the tongue and into half_lo, heat-set insert in half_hi
        d = [0, 0, 0]; d[ai] = 1
        tip = [0, 0, 0]; tip[ai] = at + key_depth; tip[oth[0]] = u; tip[oth[1]] = v
        cut(lo_b, hole(tuple(tip), tuple(-x for x in d), P('bolt_m3_clr'), key_depth + bolt_len, over=0))
        cut(hi_b, insert_hole(tuple(tip), tuple(d), 'm3'))
    return lo_b, hi_b

# --------------------------------------------------------------------------- misc
def report(comp, indent=''):
    for b in comp.bRepBodies:
        print(indent + b.name, 'vol cm3=%.2f' % b.volume, 'dims', ['%.1f' % x for x in dims_sorted(b)])

def set_view(eye, target, up=(0, 0, 1), fit=True, ortho=False):
    """Camera in FUSION (cm) coordinates - convenience for screenshots."""
    vp = app.activeViewport
    cam = vp.camera
    cam.isSmoothTransition = False
    cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType if ortho else adsk.core.CameraTypes.PerspectiveCameraType
    cam.eye = adsk.core.Point3D.create(*eye)
    cam.target = adsk.core.Point3D.create(*target)
    cam.upVector = adsk.core.Vector3D.create(*up)
    vp.camera = cam
    if fit:
        vp.fit()
    app.activeViewport.refresh()

# --------------------------------------------------------------------------- shared layout geometry
def wheels():
    """The six wheels: dict name -> {x, y, z, side(+1 = right/+z), kind, pivot, arm_ang, link}.
    arm_ang = direction (deg, world XY plane) from the wheel centre toward its link pivot (rocker P for F*, bogie B for M*/R*).
    FL/FR/RL/RR are driven; ML/MR are passive idlers."""
    wb, r, tz = P('wb_x'), P('wh_r'), P('tr_z')
    Pp = (P('rb_P_x'), P('rb_P_y')); Bp = (P('rb_B_x'), P('rb_B_y'))
    out = {}
    for tag, x, piv, kind, link in (('F', wb, Pp, 'drive', 'rocker'), ('M', 0.0, Bp, 'idler', 'bogie'), ('R', -wb, Bp, 'drive', 'bogie')):
        for sn, side in (('L', -1), ('R', 1)):
            out[tag + sn] = dict(x=x, y=r, z=side * tz, side=side, kind=kind, pivot=piv, link=link,
                                 arm_ang=math.degrees(math.atan2(piv[1] - r, piv[0] - x)))
    return out

def pod_mat(w):
    """Occurrence matrix for a pod-frame component (origin = wheel centre, +z outboard, local +x = arm toward the
    link pivot).  Right side: rotate about z by arm_ang.  Left side: rotate about z by 180-arm_ang, then flip about y."""
    if w['side'] > 0:
        rots = [('z', w['arm_ang'])]
    else:
        rots = [('z', 180.0 - w['arm_ang']), ('y', 180.0)]
    return mat(w['x'], w['y'], w['z'], rots=rots)

def floor_bolts():
    """(x, z) of the M3 bolts through the tub floor: battery tray (4) and electronics tray halves (4 each)."""
    out = []
    bx, bl = P('bat_x'), P('bat_W')          # FUSION2: pack turned 90 deg, its 100 mm side runs along x
    for sx in (-1, 1):
        for sz in (-1, 1):
            out.append((bx + sx * (bl / 2 + 8), sz * 58.5))
    ex = P('ele_x')
    for sx in (-1, 1):
        for zz in (6.0, 137.0, -6.0, -137.0):
            out.append((ex + sx * 45.0, zz))
    return out

def tub_angle_x():
    return tuple(round(v * ps(), 2) for v in (-150.0, 80.0, 160.0))

def ext_profile(body_axis, x0, x1, y0, y1, z0, z1):
    """2020 extrusion with centre bore and 4 T-slots, along `body_axis` ('x' or 'z'). Bounds in sim mm."""
    b = box(x0, x1, y0, y1, z0, z1)
    cx, cy, cz = (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2
    s = max(x1 - x0, z1 - z0) if True else 0
    if body_axis == 'x':
        L0, L1 = x0, x1
        cut(b, cylx(L0 - 1, L1 + 1, cy, cz, 2.1))
        for sy, sz in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ey, ez = cy + sy * 10, cz + sz * 10
            # slot opening 6.2 wide x 2 deep + chamber 11 wide x 4.5 deep
            def slot(w, d0, d1):
                if sy:
                    return box(L0 - 1, L1 + 1, ey - sy * d1, ey - sy * d0, cz - w / 2, cz + w / 2)
                return box(L0 - 1, L1 + 1, cy - w / 2, cy + w / 2, ez - sz * d1, ez - sz * d0)
            cut(b, slot(6.2, -1, 2.0), slot(11.0, 2.0, 6.5))
    else:
        L0, L1 = z0, z1
        cut(b, cylz(L0 - 1, L1 + 1, cx, cy, 2.1))
        for sy, sx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ey, ex = cy + sy * 10, cx + sx * 10
            def slot(w, d0, d1):
                if sy:
                    return box(cx - w / 2, cx + w / 2, ey - sy * d1, ey - sy * d0, L0 - 1, L1 + 1)
                return box(ex - sx * d1, ex - sx * d0, cy - w / 2, cy + w / 2, L0 - 1, L1 + 1)
            cut(b, slot(6.2, -1, 2.0), slot(11.0, 2.0, 6.5))
    return b

def place_pods(asm, occ0, comp, base_name, keys, wmap=None):
    """Instance a pod-frame component at the wheels in `keys` (e.g. ['FL','FR']).  occ0 must have been created with
    fresh_component(asm, name, pod_mat(wmap[keys[0]])) - nested occurrences cannot be moved afterwards."""
    wmap = wmap or wheels()
    for i, k in enumerate(keys):
        o = occ0 if i == 0 else place(asm, comp, pod_mat(wmap[k]))
        try:
            o.name = '%s_%s' % (base_name, k)
        except Exception:
            pass

def rect_xy(p, ang_deg, s0, s1, w, z0, z1):
    """Rectangle (no rounded ends) in the sim XY plane starting at point p, running along direction ang_deg from
    distance s0 to s1, width w, extruded z0..z1 (mm)."""
    b = box(s0, s1, -w / 2.0, w / 2.0, z0, z1)
    rot_about(b, 'z', ang_deg, (0, 0, 0))
    return move(b, p[0], p[1], 0)

def dir_xy(ang_deg):
    return (math.cos(math.radians(ang_deg)), math.sin(math.radians(ang_deg)))

# --------------------------------------------------------------------------- arm geometry (P2b / P3c)
# Link frames: origin on the joint axis, local +x along the link, local y = in-plane perpendicular, z = lateral
# (bodies are modelled directly at sim z = side * d, d = |lateral|).  A link is placed with link_mat().
def arm_layers():
    """Lateral layer stack (d = |z|, mm) of one arm.  Shaft axis of the big servos = their H dimension."""
    t, cw, c, H = P('arm_plate_t'), P('arm_cw'), P('clr_slip'), P('srv_big_H')
    ht = P('arm_horn_t')
    stack = t + 0.3 + cw + c + H + c + 0.3 + t
    a = P('arm_z') - stack / 2.0
    L = {}
    L['uin'] = (a, a + t)
    L['wall'] = (a + t + 0.3, a + t + 0.3 + cw)
    L['srv'] = (L['wall'][1] + c, L['wall'][1] + c + H)
    L['uout'] = (L['srv'][1] + c + 0.3, L['srv'][1] + c + 0.3 + t)
    L['horn'] = (L['uout'][1] + 0.4, L['uout'][1] + 0.4 + ht)
    L['fout'] = (L['horn'][1] + 0.2, L['horn'][1] + 0.2 + t)
    L['fin'] = (a - 0.8 - t, a - 0.8)
    Hs = P('srv_std_H')
    L['wsrv'] = (L['fin'][1] + 0.2, L['fin'][1] + 0.2 + Hs)           # wrist servo (shaft face against F_in)
    L['whorn'] = (L['fin'][0] - 0.4 - ht, L['fin'][0] - 0.4)
    L['hook'] = (L['whorn'][0] - P('hook_t') - 0.2, L['whorn'][0] - 0.2)
    L['gate'] = (L['hook'][0] - 0.3 - P('gate_t'), L['hook'][0] - 0.3)
    L['hsrv'] = (L['hook'][1] + 0.2, L['hook'][1] + 0.2 + P('srv_mic_H'))   # latch servo outboard of the hook plate
    return L

SERVO = {'big': 'srv_big_', 'std': 'srv_std_', 'mic': 'srv_mic_'}
def servo_spec(kind):
    p = SERVO[kind]
    g = lambda n, dflt=None: P(p + n) if n in ('L', 'W', 'H', 'holeX') or kind != 'mic' else dflt
    sp = dict(L=P(p + 'L'), W=P(p + 'W'), H=P(p + 'H'), hx=P(p + 'holeX'))
    if kind == 'mic':
        sp.update(fl=sp['L'] + 10.0, fz=P(p + 'H') - 10.0, hy=0.0, off=6.0)
    else:
        sp.update(fl=P(p + 'flangeL'), fz=P(p + 'flange_z'), hy=P(p + 'holeY'), off=P(p + 'shaft_off'))
    return sp

def servo_model(kind, shx, shy, d_top, dirn, s, bdir=-1):
    """Stylised servo (temp body).  Shaft axis along lateral z at (shx, shy); shaft face at |z| = d_top, body extends
    toward `dirn` (+1 increasing |z|, -1 decreasing).  Body length runs from the shaft toward bdir (+-1) along local x."""
    sp = servo_spec(kind)
    x0, x1 = (shx - (sp['L'] - sp['off']), shx + sp['off']) if bdir < 0 else (shx - sp['off'], shx + (sp['L'] - sp['off']))
    dd = lambda u: d_top + dirn * u
    body = box(x0, x1, shy - sp['W'] / 2, shy + sp['W'] / 2, s * dd(0), s * dd(sp['H']))
    ear_u = sp['H'] - sp['fz']
    xc = (x0 + x1) / 2
    union(body, box(xc - sp['fl'] / 2, xc + sp['fl'] / 2, shy - sp['W'] / 2, shy + sp['W'] / 2, s * dd(ear_u), s * dd(ear_u + 2.5)))
    union(body, cylz(s * dd(0), s * dd(-4.0), shx, shy, 3.0))                 # spline stub
    return body, (xc, ear_u + 2.5, sp)

def arm_geom():
    S = (P('arm_sh_x'), P('arm_sh_y'))
    return S, P('arm_L1'), P('arm_L2')

def ik2(tx, ty, up=True, branch=None):
    """Two-link IK for the wrist axis (tx, ty).  Returns (q1, q2) rad.  branch=None picks the higher elbow; branch='neg' forces
    q2 < 0 (pick / apex / stow side), branch='pos' forces q2 > 0 (place side, sim ARM.limits comment: arm reaching back over the shoulder)."""
    S, L1, L2 = arm_geom()
    dx, dy = tx - S[0], ty - S[1]
    d = math.hypot(dx, dy)
    D = max(-1.0, min(1.0, (d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2)))
    best = None
    for sg in (-1, 1):
        if (branch == 'neg' and sg > 0) or (branch == 'pos' and sg < 0):
            continue
        q2 = sg * math.acos(D)
        q1 = math.atan2(dy, dx) - math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
        ey = S[1] + L1 * math.sin(q1)
        if best is None or (ey > best[0]) == up:
            best = (ey, q1, q2)
    return best[1], best[2]

# sim ARM.limits (rad): q1 [-1.05, 3.0], q2 [-3.0, 2.4], q3 [-2.8, 2.8]  (src/sim/config.js)
ARM_LIM = ((-1.05, 3.0), (-3.0, 2.4), (-2.8, 2.8))
# pose table: seat target (x, y) of the hook seat, hook angle psi (rad), elbow branch.  Stow = sim fk(ARM.stow.q) tip / 8.16 (K), psi 1.2.
STOW_Q = (2.8, -2.8, 1.2)       # sim ARM.stow.q (rad)
def stow_seat_xy():
    """Stowed hook SEAT (trunnion) = wrist axis (stow_x, stow_y) + hook_off along the hook (psi 1.2 rad): where the stow cradle pin goes."""
    return P('stow_x') + P('hook_off') * math.cos(STOW_Q[0] + STOW_Q[1] + STOW_Q[2]), P('stow_y') + P('hook_off') * math.sin(sum(STOW_Q))

def stow_rest_xy():
    """FUSION2: stow rest pin centre (world x, y): STOW_REST_RH in the hook frame at the stow pose.  The hook heel rests on it; the V seat
    stays free, so the sim's straight joint-space moves out of / into stow lift off / set down without dragging the seat over a pin."""
    a = sum(STOW_Q); r, h = STOW_REST_RH
    return P('stow_x') + r * math.cos(a) - h * math.sin(a), P('stow_y') + r * math.sin(a) + h * math.cos(a)

PRE_FWD, PRE_BELOW = 30.0, 20.0   # sim ARM.pick.preFwd k(0.03) m, preBelow k(0.02) m (src/sim/config.js:275) / 8.16 (K), in mm; x ps() at use
APPROACH_SCOOP = (-120.0, -60.0)  # FUSION2 sim hand-off (NOT in the sim yet): two waypoints 'approach1', 'approach2' between stow and
                                  # preGrasp = the preGrasp hook pose rotated about the trunnion centre by these angles (deg, + about
                                  # sim +z).  The hook scoops in from above-behind the trunnion; the direct stow > preGrasp joint line
                                  # sweeps it down through the trunnion, and a low 'behind' waypoint put the wrist in the front wheel
GATE_OPEN_DEG = 70.0              # FUSION2: hook gate open angle (80 met the deck sheet at releaseDrop), + about sim +z (CCW in the hook frame): the bar swings DOWN under
                                  # the hook, away from the mouth; a trunnion pushing up on the closed bar loads the stop pin, not the servo
STOW_REST_RH = (-21.5, -10.0)     # FUSION2: stow rest pin centre in the hook frame (r, h): 0.5 mm under the heel end face (TPU pad r6)
SWEEP_ALLOW = ('PRT_CAMERA_POD', 'PRT_CAMERA_POD_BACK', 'PRT_CAMERA_MAST', 'BUY_CAM_OV5647', 'PRT_OS1_MOUNT_A', 'PRT_OS1_MOUNT_B')
                                  # FUSION2: parts the sim places inside the REF_SWEEP keep-out box (OS1s, stereo cameras); expected
                                  # intrusions, cleared against the moving arms + ACM by the pose sweep (45_sensors.py, 99_verify.py)
APEX_Y = 515.0                    # sim arm apex seat height / 8.16 (K), mm; x ps() at use

def approach_target(i, pre_fwd=None):
    """FUSION2: hook SEAT (x, y) mm and psi (rad) of approach waypoint i: the preGrasp hook pose rotated about the trunnion centre
    by APPROACH_SCOOP[i].  pre_fwd overrides PRE_FWD (pre-scale mm)."""
    pf = PRE_FWD if pre_fwd is None else pre_fwd
    cx, cy = P('pick_x'), P('acm_trun_y')
    dx, dy = -pf * ps(), -PRE_BELOW * ps()
    th = math.radians(APPROACH_SCOOP[i])
    return (cx + dx * math.cos(th) - dy * math.sin(th), cy + dx * math.sin(th) + dy * math.cos(th)), th

def pose_target(pose):
    """Hook SEAT (trunnion) target (x, y) mm, hook angle psi (rad), elbow branch: the sim arm.js poses / 8.16 (K).
    preGrasp = (xBody - preFwd, TRUN_Y - preBelow) = (390, 70); grasp = (xBody, TRUN_Y) = (420, 90); place = (placeX, deckY + TRUN_Y)."""
    return {'approach1': approach_target(0) + ('neg',), 'approach2': approach_target(1) + ('neg',),
            'pregrasp': ((P('pick_x') - PRE_FWD * ps(), P('acm_trun_y') - PRE_BELOW * ps()), 0.0, 'neg'),
            'pick': ((P('pick_x'), P('acm_trun_y')), 0.0, 'neg'),
            'apex': ((P('arm_sh_x'), APEX_Y * ps()), 0.0, 'neg'),
            'place': ((P('dk_place_x'), P('ch_deckY') + P('acm_trun_y')), 0.0, 'pos')}[pose]

def arm_pose_q(pose):
    """Joint angles (q1, q2, q3) rad for a named pose; the hook SEAT (trunnion) hits the pose target with hook angle psi
    (the wrist axis sits hook_off behind it along the hook).  q3 is wrapped into the sim limit window (-pi, pi]."""
    if pose == 'stow':
        return STOW_Q                                   # sim ARM.stow.q exactly: wrist axis = sim fk tip (stow_x, stow_y), elbow (-38.4, 342)
    ho = P('hook_off')
    (tx, ty), psi, br = pose_target(pose)
    q1, q2 = ik2(tx - ho * math.cos(psi), ty - ho * math.sin(psi), branch=br)
    q3 = psi - q1 - q2
    q3 = (q3 + math.pi) % (2 * math.pi) - math.pi
    return q1, q2, q3

def acm_pose_xy(pose):
    """ACM base-centre (x, y) for a pose (ACM carried by the hook from apex on; on the ground / deck otherwise)."""
    if pose in ('pick', 'pregrasp', 'approach1', 'approach2'):
        return P('pick_x'), 0.0
    if pose == 'place':
        return P('dk_place_x'), P('ch_deckY')
    if pose == 'apex':
        return P('arm_sh_x'), APEX_Y * ps() - P('acm_trun_y')
    return P('pick_x'), 0.0

def link_mats(q):
    """Occurrence matrices of links 1..3 for joint angles q (rad)."""
    S, L1, L2 = arm_geom()
    a1 = q[0]; a2 = q[0] + q[1]; a3 = q[0] + q[1] + q[2]
    E = (S[0] + L1 * math.cos(a1), S[1] + L1 * math.sin(a1))
    W = (E[0] + L2 * math.cos(a2), E[1] + L2 * math.sin(a2))
    deg = math.degrees
    return [mat(S[0], S[1], 0, rots=[('z', deg(a1))]), mat(E[0], E[1], 0, rots=[('z', deg(a2))]),
            mat(W[0], W[1], 0, rots=[('z', deg(a3))])], E, W

def deck_mount_pts():
    """(x, z) of the M3 bolts through the deck sheet. v1.9 belly carry: the arm towers, stow cradles, locating pins and deck
    latch are gone; the deck carries only the electronics, the sensors and the lift-carriage columns (see lift_deck_pts())."""
    return list(lift_deck_pts())

def lift_deck_pts():
    """M3 holes in the deck for the two lift-column motor mounts (x = +-lf_col_x, z = +-lf_col_z)."""
    out = []
    cx, cz = P('lf_col_x'), P('lf_col_z')
    for sx in (-1, 1):
        for sz in (-1, 1):
            for dx, dz in ((-12, -12), (12, -12), (-12, 12), (12, 12)):
                out.append((sx * cx + dx, sz * cz + dz))
    return out

def os1_units():
    """FUSION2: the two scaled OS1-32 dummies, (tag, x, y, z) of the optical centre = sim lidar.mountLocal x print_s.
    Unit A (prime) at sim z -0.15, unit B (cold spare) mirrored (sensors.js). SCALED REPRESENTATION: the print-scale rover scans with the X2L.
    Built |z| = os1_z_built (inboard of the sim os1_z): at the sim |z| the upper-arm inner plate sweeps through the heads at pregrasp / pick."""
    return [('A', P('os1_x'), P('os1_y'), -P('os1_z_built')), ('B', P('os1_x'), P('os1_y'), P('os1_z_built'))]

def stub_m5_x(front):
    """|x| of the M5 screws from the deck into each 2020 stub T-nut. Front stubs: one plain + the two OS1-plinth screws."""
    sx_in = P('ch_tubL') / 2 - 30.0
    if front:
        return (sx_in + 15.0, P('os1_x') - OS1_M5_DX, P('os1_x') + OS1_M5_DX)
    return (sx_in + 15.0, P('ch_cross_x') - P('ext_size') / 2 - 25.0)

def cross_m5_z(front):
    """z of the M5 screws from the deck into the front / rear cross-rail T-nuts (front +-18 = camera mast, rear 0 = antenna fin)."""
    return (-140.0, -70.0, -18.0, 18.0, 70.0, 140.0) if front else (-140.0, -70.0, 0.0, 70.0, 140.0)

def sensor_mount_pts():
    """(x, z) of the M3 screws (from the top, counterbored, into M3 rivet nuts in the deck) of the camera mast and the antenna fin.
    (The OS1 plinths use only the 2 x M5 stub screws.)"""
    out = []
    for dz in (-10.0, 10.0):
        out.append((P('cam_x') + CAM_M3_DX, dz))       # behind the mast, clear of the pod for the hex key
    out.append((ANT_FIN['m3_x'], 0.0))
    return out

# antenna fin on the rear deck (outside the arm sweep): fin outline in the sim XY plane above the 4 mm flange, cable hole, M3 rivet nut
ANT_FIN = dict(x0=-277.0, x1=-229.0, top=34.0, crest=(-268.0, -256.0), half_t=6.0, wall=1.6, cable_x=-253.0, m3_x=-221.0,
               flange=(-293.0, -214.0, 12.0))

def deck_pass_throughs():
    """Cable openings in the deck sheet: (x0, x1, z0, z1, corner r). Camera FFC slot behind the mast, antenna pigtail hole."""
    cx = P('cam_x') + CAM_SLOT_DX
    a = ANT_FIN['cable_x']
    return [(cx - CAM_SLOT_W / 2, cx + CAM_SLOT_W / 2, -CAM_SLOT_HZ, CAM_SLOT_HZ, 1.7), (a - 3.0, a + 3.0, -3.0, 3.0, 3.0)]

OS1_M5_DX = 14.5      # OS1 plinth M5 screws at os1_x +- 14.5 (clear of the pylon foot)
CAM_SLOT_DX = -14.23  # camera FFC channel centre x = cam_x - 14.23 = pod floor slot (u -13..-9.5) where it meets the mast saddle (45 checks it)
CAM_SLOT_W, CAM_SLOT_HZ = 4.0, 8.5   # FFC channel 4 mm (x) by 17 mm (z): two 16 mm OV5647 FFCs stacked
CAM_M3_DX = -25.9     # camera flange M3 rivet-nut screws at cam_x - 25.9, z +-10

def hatch_pts():
    """(x, z) of the 4 countersunk M3 screws of the deck hatch (M3 rivet nuts in the deck sheet)."""
    hx0, hx1, hz = P('hatch_x0'), P('hatch_x1'), P('hatch_hz')
    return [(x, s * (hz - 25.0)) for x in (hx0 - 5.0, hx1 + 5.0) for s in (-1, 1)]

def servo_cradle(kind, shx, shy, d_top, dirn, s, bdir, d_far, ins='m3'):
    """Block (temp) that holds a servo by its ears: solid from d_far to the ledge on the bulk side of the ears,
    body pocket (clr_slip per side) through the ledge, and heat-set insert holes in the ledge for the ear screws.
    Returns (solid, pocket, ledge_d, [(x, y), ...] insert positions)."""
    sp = servo_spec(kind); c = P('clr_slip')
    x0, x1 = (shx - (sp['L'] - sp['off']), shx + sp['off']) if bdir < 0 else (shx - sp['off'], shx + (sp['L'] - sp['off']))
    xc = (x0 + x1) / 2.0
    ear_u = sp['H'] - sp['fz']
    ledge = d_top + dirn * (ear_u + 2.5 + c)
    solid = box(xc - sp['fl'] / 2 - 3, xc + sp['fl'] / 2 + 3, shy - sp['W'] / 2 - 4, shy + sp['W'] / 2 + 4, s * d_far, s * ledge)
    pocket = box(x0 - c, x1 + c, shy - sp['W'] / 2 - c, shy + sp['W'] / 2 + c, s * (d_top + dirn * (sp['H'] + c)), s * (ledge - dirn * 2.0))
    into = 1 if d_far > ledge else -1
    ys = [shy - sp['hy'] / 2, shy + sp['hy'] / 2] if sp['hy'] > 0 else [shy]
    pts = [(xc + sx_ * sp['hx'] / 2, y) for sx_ in (-1, 1) for y in ys]
    size = 'm25' if kind == 'mic' else 'm3'
    for (x, y) in pts:
        cut(solid, insert_hole((x, y, s * ledge), (0, 0, s * into), size))
    return solid, pocket, ledge, pts

def hook_geom():
    """Hook-frame geometry (origin = wrist axis, +x along the forearm, mouth opens toward +y)."""
    ho = P('hook_off'); rt = P('trun_d') / 2.0
    half = math.radians(P('hook_seat_ang') / 2.0)
    yA = -rt / math.sin(half)                       # V apex
    throat = P('hook_mouth') / 2.0
    y_throat = yA + throat / math.tan(half)         # where the flanks reach the mouth half-width
    # FUSION2: gate pivot (= MG90S shaft) moved forward and below the seat height, (ho+34, 9) -> (ho+38, -6), and the gate made an
    # inverted L whose bar still runs latch_gap over the trunnion (bar_y).  With the pivot high the MG90S cage met the forearm inner
    # plate from wrist q3 = +148 deg, short of the sim place-side fold (prePlace q3 150-152 deg, ARM.limits.q3 +-160.4 deg); the
    # low cage clears F_in to +160.4 deg (place side) and to about -150 deg (pick side, which the sim sequence uses to -46 deg).
    return dict(ho=ho, rt=rt, yA=yA, throat=throat, y_throat=y_throat, tan_c=math.tan(math.radians(P('hook_cheek_ang'))),
                pivot=(ho + 38.0, -6.0), bar_y=rt + P('latch_gap') + P('gate_t') / 2.0,
                # FUSION2: +r flank = approach ramp h = ramp_m (r - ho) - ramp_c (slope = sim preBelow / preFwd, 1.5 mm under the trunnion
                # when seated), +r top flat at top_pos, -r top at top_neg (30 mm releaseDrop clears it by 3.5 mm); gate stop pin (r, h)
                ramp_m=PRE_BELOW / PRE_FWD, ramp_c=9.0, top_pos=10.0, top_neg=20.0, stop=(ho + 38.0 + 6.0 + 0.2 + 2.5, 3.0))

def poly_prism_z(pts, z0, z1):
    """Prism of a polygon given in sim XY (mm) extruded z0..z1: union of triangles fan from pts[0] (convex pieces via boxes is
    avoided: Fusion temp bodies are built from a swept profile through the sketch-free path - here we fan convex quads)."""
    # build by wedge cuts: intersection of half-planes applied to a big box -> only valid for CONVEX polygons
    # FUSION2: start from the polygon's bounding box (was a +-2000 box whose far corners survived the edge cuts) and size the
    # cutters from it, so every half-plane cutter covers the whole start box
    xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
    big = 4.0 * (max(xs) - min(xs) + max(ys) - min(ys)) + 10.0
    z0, z1 = min(z0, z1), max(z0, z1)
    b = box(min(xs), max(xs), min(ys), max(ys), z0, z1)
    n = len(pts)
    for i in range(n):
        (ax, ay), (bx, by) = pts[i], pts[(i + 1) % n]
        dx, dy = bx - ax, by - ay
        # keep the left side of the directed edge (CCW polygon): remove the right side with a large box rotated onto the edge
        L = math.hypot(dx, dy)
        ang = math.degrees(math.atan2(dy, dx))
        cutter = box(-big, big, -big, 0, z0 - 1, z1 + 1)
        rot_about(cutter, 'z', ang, (0, 0, 0))
        move(cutter, ax, ay, 0)
        cut(b, cutter)
    return b

LINK_OF = {'PRT_UPPER_ARM': 0, 'BUY_ELBOW_SERVO': 0, 'BUY_SHOULDER_HORN': 0,
           'PRT_FORE_ARM': 1, 'BUY_WRIST_SERVO': 1, 'BUY_ELBOW_HORN': 1,
           'PRT_HOOK': 2, 'BUY_LATCH_SERVO': 2, 'BUY_WRIST_HORN': 2}
GATE = 'PRT_LATCH_GATE'

def _mclose(a, b, tol=1e-4):
    return all(abs(x - y) < tol for x, y in zip(a.asArray(), b.asArray()))

def _replace(parent, old, m):
    """Re-place a link occurrence at matrix m.  Fusion composes the matrix given to addExistingComponent with the transform of
    the existing occurrence, so the inverse of the old transform is folded in (tries both composition orders)."""
    comp = old.component
    inv = old.transform2.copy()
    inv.invert()
    for first in (True, False):
        a = m.copy(); b = inv.copy()
        if first:
            a.transformBy(b)
            cand = a
        else:
            b.transformBy(m)
            cand = b
        new = parent.occurrences.addExistingComponent(comp, cand)
        if _mclose(new.transform2, m):
            old.deleteMe()
            return new
        new.deleteMe()
    raise RuntimeError('could not place %s at the requested matrix' % comp.name)

def apply_pose(name, gate_open=None):
    """Move both arms (link proxies re-placed through transform2) and the ACM to a named pose.  Removes the motion links and joints
    of 90_assembly_joints.py first (clear_joints; re-run 90 afterwards).  Returns the joint angles (deg)."""
    q = arm_pose_q(name)
    mats, E, W = link_mats(q)
    if gate_open is None:
        gate_open = name in ('approach1', 'approach2', 'pregrasp')
    g = hook_geom()
    # NOTE: the as-built joints of 90_assembly_joints.py are chained (each child's axis point lives in its parent link's component),
    # but poses are applied here by re-placing the link occurrences, which requires removing the joints (re-run 90 afterwards).
    clear_joints()
    # transform overrides can only be set on root-context proxies (root.allOccurrences)
    for o in list(root().allOccurrences):
        fp = o.fullPathName
        if not (fp.startswith('ASM_ARM_R:') or fp.startswith('ASM_ARM_L:')) or o.assemblyContext is None:
            continue
        base = bn(o.component.name).rsplit('_', 1)[0]
        if base in LINK_OF:
            o.transform2 = mats[LINK_OF[base]]
        elif base == GATE:
            m = adsk.core.Matrix3D.create()
            if gate_open:
                m.setToRotation(math.radians(GATE_OPEN_DEG), VV(0, 0, 1), V(g['pivot'][0], g['pivot'][1], 0))
            m.transformBy(mats[2])
            o.transform2 = m
    ax, ay = acm_pose_xy(name)
    for o in root().occurrences:
        if o.component.name == 'ASM_ACM':
            o.transform2 = mat(ax, ay, 0)
    app.activeViewport.refresh()
    return [round(math.degrees(v), 1) for v in q]

# --------------------------------------------------------------------------- joints (P3c)
def all_joints():
    return [j for j in root().allAsBuiltJoints] if hasattr(root(), 'allAsBuiltJoints') else list(root().asBuiltJoints)

def get_joint(name):
    for j in all_joints():
        if j.name == name:
            return j
    return None

def clear_joints():
    """Delete the root motion links (they reference joints, e.g. ML_DIFFERENTIAL), then every as-built joint."""
    for ml in list(getattr(root(), 'motionLinks', None) or []):
        ml.deleteMe()
    for j in list(all_joints()):
        j.deleteMe()

def find_prox(comp_name, asm_prefix=None):
    """All assembly-context occurrence proxies (root.allOccurrences) of a component name (exact name, or Fusion's 'NAME (N)'
    duplicates, e.g. 'WHEEL_DRIVEN'); asm_prefix filters on the fullPathName start (e.g. 'ASM_ARM_R')."""
    out = []
    for o in root().allOccurrences:
        if (o.component.name == comp_name or o.component.name.startswith(comp_name + ' (')) and (asm_prefix is None or o.fullPathName.startswith(asm_prefix)):
            out.append(o)
    return out

def occ_origin_sim(o):
    """World position (sim mm) of an occurrence proxy's component origin."""
    t = o.transform2.translation
    return (t.x * 10.0, t.z * 10.0, -t.y * 10.0)       # fusion (x, y, z) cm -> sim (x, y=fz, z=-fy)

def joint_sketch():
    for sk in list(root().sketches):
        if sk.name == 'J_POINTS':
            sk.deleteMe()
    sk = root().sketches.add(root().xZConstructionPlane)
    sk.name = 'J_POINTS'
    return sk

def joint_pt(sk, x, y):
    """Sketch point at sim (x, y, 0) on the root J_POINTS (xZ) sketch.  A revolute through it turns about the sketch normal
    (Fusion +Y = sim -z, see make_joint).  Fixed in the root: use it only when the parent part does not move (tub, tower)."""
    p = sk.modelToSketchSpace(adsk.core.Point3D.create(x * MM, 0.0, y * MM))
    return sk.sketchPoints.add(adsk.core.Point3D.create(p.x, p.y, 0))

_JPTS = {}

def clear_comp_joint_pts():
    """Delete every 'J_PTS' sketch (made by comp_joint_pt) in the design; 90_assembly_joints.py calls it before rebuilding."""
    _JPTS.clear()
    for c in design().allComponents:
        for s in list(c.sketches):
            if s.name == 'J_PTS':
                s.deleteMe()

def comp_joint_pt(occ, x, y, z=0.0):
    """Joint point that travels WITH occ (a root-context proxy, the parent link of a chained joint): a point in a 'J_PTS' sketch on
    occ's own component xZ plane, on the lateral (sim z) line through world sim (x, y), returned as a proxy in occ's context.
    The line is followed along the component's Y axis onto its xZ plane, so occ's Y axis must be lateral (checked).  One point
    per component and position is shared by all occurrences of that component (e.g. the 4 motor mounts at their origin)."""
    comp = occ.component
    m = occ.transform2
    ay = adsk.core.Vector3D.create(m.getCell(0, 1), m.getCell(1, 1), m.getCell(2, 1))
    if abs(ay.y) < 0.999:
        print('WARNING comp_joint_pt: %s Y axis (%.3f, %.3f, %.3f) is not lateral' % (occ.fullPathName, ay.x, ay.y, ay.z))
    inv = m.copy(); inv.invert()
    p = adsk.core.Point3D.create(x * MM, -z * MM, y * MM)
    p.transformBy(inv)                                  # world -> component space
    p = adsk.core.Point3D.create(p.x, 0.0, p.z)          # slide along the component Y (= the joint axis) onto its xZ plane
    key = (comp.name, round(p.x, 5), round(p.z, 5))
    sp = _JPTS.get(key)
    if sp is None or not sp.isValid:
        sk = next((s for s in comp.sketches if s.name == 'J_PTS'), None)
        if sk is None:
            sk = comp.sketches.add(comp.xZConstructionPlane)
            sk.name = 'J_PTS'
        q = sk.modelToSketchSpace(p)
        sp = sk.sketchPoints.add(adsk.core.Point3D.create(q.x, q.y, 0))
        if _jpt_err(sp.createForAssemblyContext(occ), x, y) > 0.001:       # fallback: plain xZ-sketch mapping (x, -z)
            sp.deleteMe()
            sp = sk.sketchPoints.add(adsk.core.Point3D.create(p.x, -p.z, 0))
        _JPTS[key] = sp
    px = sp.createForAssemblyContext(occ)
    err = _jpt_err(px, x, y)
    if err > 0.001:
        w = px.worldGeometry
        print('WARNING comp_joint_pt: %s point at sim (%.3f, %.3f), wanted (%.3f, %.3f)' % (occ.fullPathName, w.x * 10, w.z * 10, x, y))
    return px

def _jpt_err(px, x, y):
    """Distance (mm, in the sim xy plane) between a sketch-point proxy and sim (x, y)."""
    w = px.worldGeometry
    return math.hypot(w.x - x * MM, w.z - y * MM) * 10.0

def joint_sim_sign(j, vertical=False):
    """+1 / -1 such that sim angle = sign * Fusion rotationValue.  Lateral joints turn about sim +z = Fusion -Y, vertical ones
    about sim +y = Fusion +Z (V()).  Warns when the joint axis is not along that direction."""
    v = j.jointMotion.rotationAxisVector
    c = v.z if vertical else -v.y
    if abs(c) < 0.999:
        print('WARNING %s axis (%.3f, %.3f, %.3f) is not along sim %s' % (j.name, v.x, v.y, v.z, 'y' if vertical else 'z'))
    return 1 if c >= 0 else -1

def joint_sketch_y():
    for sk in list(root().sketches):
        if sk.name == 'J_POINTS_Y':
            sk.deleteMe()
    sk = root().sketches.add(root().xYConstructionPlane)
    sk.name = 'J_POINTS_Y'
    return sk

def joint_pt_y(sk, x, z):
    """Sketch point at sim (x, z) for a vertical (sim y) revolute axis (Fusion Z)."""
    return sk.sketchPoints.add(adsk.core.Point3D.create(x * MM, -z * MM, 0))

def make_joint(name, moving, fixed, pt=None, lo=None, hi=None, vertical=False):
    """As-built joint: revolute through sketch point pt about the sketch NORMAL, or rigid when pt is None.  Limits lo..hi in deg,
    sim sign: about sim +z for lateral joints (points on xZ sketches), about sim +y when vertical (xY sketch).
    JointGeometry.createByPoint(sketch point) takes the sketch frame: Z = sketch normal, X / Y = sketch x / y.  So the axis must be
    ZAxisJointDirection; the YAxisJointDirection used up to v1.8 turned every lateral joint about the VERTICAL (sketch y = -Z)."""
    g = adsk.fusion.JointGeometry.createByPoint(pt) if pt is not None else None
    inp = root().asBuiltJoints.createInput(moving, fixed, g)
    if pt is not None:
        inp.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
    else:
        inp.setAsRigidJointMotion()
    j = root().asBuiltJoints.add(inp)
    j.name = name
    if pt is not None:
        s = joint_sim_sign(j, vertical)
        if lo is not None:
            lim = j.jointMotion.rotationLimits
            lim.isMinimumValueEnabled = True; lim.isMaximumValueEnabled = True
            a, b = (lo, hi) if s > 0 else (-hi, -lo)
            lim.minimumValue = math.radians(a); lim.maximumValue = math.radians(b)
    return j
