# 00_new_design.py - Create or activate AEGIS_VEX_1_1 in Fusion 360 and set up the clean VEX assembly skeleton.
import adsk.core
import adsk.fusion
import aegis_cad as A
import vex_lib as V

SKELETON = [
    'ASM_CHASSIS',
    'ASM_SUSPENSION',
    'ASM_DRIVE',
    'ASM_WHEELS',
    'ASM_POWER',
    'ASM_SENSORS',
    'ASM_LIFT',
    'ASM_CARGO40',
    'ASM_CARGO20',
    'ASM_WIRING',
    'ASM_DETAIL',
]


def run(_context: str):
    app = A.app
    # Check if already open
    target_doc = None
    for d in list(app.documents):
        if d.name.startswith(V.DOC_NAME):
            target_doc = d
            break
    if target_doc is not None:
        target_doc.activate()
        des = adsk.fusion.Design.cast(app.activeProduct)
        if des.designType != adsk.fusion.DesignTypes.ParametricDesignType:
            des.designType = adsk.fusion.DesignTypes.ParametricDesignType
    else:
        for d in list(app.documents):
            if d.name.startswith('Untitled') and not d.isSaved:
                d.close(False)
        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        des = adsk.fusion.Design.cast(app.activeProduct)
        des.designType = adsk.fusion.DesignTypes.ParametricDesignType
        des.unitsManager.distanceDisplayUnits = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
        saved = False
        for proj in app.data.dataProjects:
            if proj.name == 'Assets':
                try:
                    doc.saveAs(V.DOC_NAME, proj.rootFolder, 'AEGIS 1:1 IRL VEX + PLA Rocker-Bogie Rover', '')
                    print('saved into project:', proj.name)
                    saved = True
                    break
                except Exception as e:
                    print('saveAs failed:', str(e)[:120])
        if not saved:
            for proj in app.data.dataProjects:
                try:
                    doc.saveAs(V.DOC_NAME, proj.rootFolder, 'AEGIS 1:1 IRL VEX + PLA Rocker-Bogie Rover', '')
                    saved = True
                    break
                except Exception:
                    pass
    V.clear_cache()
    des = adsk.fusion.Design.cast(app.activeProduct)
    # Switch briefly to DirectDesignType before clearing so Fusion does not recompute the timeline O(N^2) times
    if len(A.root().occurrences) > 0:
        try:
            des.designType = adsk.fusion.DesignTypes.DirectDesignType
        except Exception:
            pass
    root = A.root()
    for o in list(root.occurrences):
        o.deleteMe()
    if des.designType != adsk.fusion.DesignTypes.ParametricDesignType:
        des.designType = adsk.fusion.DesignTypes.ParametricDesignType
    for n in SKELETON:
        A.asm(n)
    print('active doc:', app.activeDocument.name, '| root components:', [o.component.name for o in root.occurrences])
