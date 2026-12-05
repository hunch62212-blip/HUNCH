# 90_export.py - Triangulates every visible body of the rover (all ASM_* except ASM_CARGO) into world SIM-frame
# millimetres and writes one JSON file per run (default cad/fusion/vex/out/aegis_vex_mesh.json, gitignored).
# v2/tools/cad-to-model.mjs then groups the bodies by moving part, rescales x K and writes v2/public/models/.
import json
import math
import os
import adsk.core
import adsk.fusion
import aegis_cad as A
import vex_lib as V

OUT = os.environ.get('AEGIS_MESH_OUT', '/tmp/aegis_vex_mesh.json')
SKIP = ('ASM_CARGO',)
TOL = float(os.environ.get('AEGIS_MESH_TOL', '0.025'))
DEV = float(os.environ.get('AEGIS_MESH_DEV', '22'))


def colour_of(app):
    if app is None:
        return None
    for prop in app.appearanceProperties:
        if prop.name == 'Color':
            cp = adsk.core.ColorProperty.cast(prop)
            if cp and cp.value:
                return [cp.value.red, cp.value.green, cp.value.blue]
    return None


def top_asm(occ):
    p = occ.fullPathName.split('+')[0]
    return p.split(':')[0]


def run(_context: str):
    if not V.doc_ok():
        return
    root = A.root()
    out = []
    tris = 0
    for occ in root.allOccurrences:
        asm = top_asm(occ)
        if not asm.startswith('ASM_') or asm in SKIP or not occ.isVisible:
            continue
        tf = occ.transform2
        for b in occ.component.bRepBodies:
            if not b.isVisible or not b.isLightBulbOn:
                continue
            mc = b.meshManager.createMeshCalculator()
            mc.setQuality(adsk.fusion.TriangleMeshQualityOptions.LowQualityTriangleMesh)
            mc.surfaceTolerance = TOL                 # cm; 0.25 mm at prototype = 2 mm full size
            mc.maxNormalDeviation = math.radians(DEV)
            m = mc.calculate()
            pts = m.nodeCoordinates
            nrm = m.normalVectors
            P, N = [], []
            for p in pts:
                p.transformBy(tf)
                P += [round(p.x * 10.0, 2), round(p.z * 10.0, 2), round(-p.y * 10.0, 2)]
            for n in nrm:
                n.transformBy(tf)
                N += [round(n.x, 3), round(n.z, 3), round(-n.y, 3)]
            app = b.appearance
            out.append({'asm': asm, 'occ': occ.component.name, 'body': b.name,
                        'app': app.name if app else '', 'rgb': colour_of(app),
                        'p': P, 'n': N, 'i': list(m.nodeIndices)})
            tris += m.triangleCount
    with open(OUT, 'w') as fh:
        json.dump(out, fh, separators=(',', ':'))
    print('exported', len(out), 'bodies', tris, 'triangles to', OUT)
