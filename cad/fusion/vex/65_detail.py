# 65_detail.py - ASM_DETAIL: the small things that make it read as a real VEX + Pi 4 build.
#   * 8-32 hex screws on every cross-rail joint (real VEX hardware, imported)
#   * Raspberry Pi 4 detail: heatsink, 40-pin GPIO header, port faces, LEDs, micro-HDMI and USB-C
#   * V5 Robot Radio on the rear deck, velcro straps on the power bank and V5 battery
#   * rod-end ball joints on the differential tie rods
#   * smooth rocker-bogie: every PLA suspension link gets a fillet on all edges (printed links are rounded)
import adsk.core
import adsk.fusion
import aegis_cad as A
import vex_lib as V

P = V.CFG


def lib_app(nm):
    d = A.design()
    a = d.appearances.itemByName(nm)
    if a is None:
        a = d.appearances.addByCopy(A.app.materialLibraries.itemByName('Fusion Appearance Library').appearances.itemByName(nm), nm)
    return a


def add(comp, name, tb, app_name):
    A.add_body(comp, name, tb, None, app_name)
    for b in comp.bRepBodies:
        if b.name == name:
            b.appearance = lib_app(app_name)


def u(acc, tb):
    if acc is None:
        return tb
    A.union(acc, tb)
    return acc


def fillet_all(body, radii=(2.0, 1.2, 0.6)):
    comp = body.parentComponent
    for r in radii:
        try:
            edges = adsk.core.ObjectCollection.create()
            for e in body.edges:
                edges.add(e)
            fi = comp.features.filletFeatures.createInput()
            fi.addConstantRadiusEdgeSet(edges, adsk.core.ValueInput.createByReal(r * A.MM), True)
            comp.features.filletFeatures.add(fi)
            return r
        except Exception:
            continue
    return 0.0


def run(_context: str):
    if not V.doc_ok():
        return
    asm = A.asm('ASM_DETAIL')
    V.clear_asm_occurrences(asm)
    dy = P['deck_y']

    # ---- 8-32 x 0.500 hex screws on each cross-rail to side-rail joint (2 holes per end) ----
    cross_x0 = [260.4, 108.0, 44.5, -69.8, -133.3, -285.7]
    n_scr = 0
    for x0 in cross_x0:
        for hx in (x0 + 6.35, x0 + 19.05):
            on_tray = (112.0 <= hx <= 274.0) or (-280.0 <= hx <= -112.0)
            ys = dy + (4.0 if on_tray else 0.0)
            for hz in (-P['rail_hole_z'], P['rail_hole_z']):
                V.import_part(asm, '0.500 Hex Screw (8-32, Steel).f3d', 'SCREW', A.mat(hx, ys, hz, rots=[('x', -90.0)]))
                n_scr += 1
    # Keps/nylock nuts under the side-rail top flange are inside the channel; the visible ones are on the pivot drops.
    for s in (-1, 1):
        for hy in (190.5, 203.2):
            V.import_part(asm, 'Nylock Nut (8-32, Steel).f3d', 'NUT', A.mat(0.0, hy, s * (P['rail_outer_z'] + 13.65), rots=[('x', 90.0 * s)]))

    # ---- Raspberry Pi 4 detail (board at x 122..207, z -18..38, PCB top y = dy + 4 + 6 + 1.6) ----
    _, cpi = A.fresh_component(asm, 'BUY_PI4_DETAIL')
    pi_x0, pi_z0 = 122.0, -18.0
    top = dy + 4.0 + 6.0 + 1.6
    hs = A.box(140.0, 158.0, top, top + 2.0, 0.0, 16.0)
    for k in range(7):
        z = 0.6 + k * 2.45
        A.union(hs, A.box(140.0, 158.0, top + 2.0, top + 11.0, z, z + 1.1))
    add(cpi, 'SOC_HEATSINK', hs, 'Aluminum - Anodized Glossy (Grey)')
    pins = None
    for i in range(20):
        for zz in (pi_z0 + 50.7, pi_z0 + 53.24):
            x = pi_x0 + 11.0 + i * 2.54
            pins = u(pins, A.box(x - 0.32, x + 0.32, top + 8.5, top + 14.5, zz - 0.32, zz + 0.32))
    add(cpi, 'GPIO_PINS', pins, 'Gold - Polished')
    # Port faces on the USB / Ethernet stack (x = 207.6)
    add(cpi, 'ETH_JACK', A.box(186.0, 208.4, top, top + 13.5, pi_z0 + 2.0, pi_z0 + 18.0), 'Steel - Satin')
    usb3 = A.box(193.0, 208.4, top + 1.0, top + 15.5, pi_z0 + 38.0, pi_z0 + 52.0)
    add(cpi, 'USB3_STACK', usb3, 'Steel - Satin')
    add(cpi, 'USB3_TONGUES', A.box(207.0, 208.8, top + 3.0, top + 13.5, pi_z0 + 42.0, pi_z0 + 48.0), 'Plastic - Glossy (Blue)')
    add(cpi, 'USB2_STACK', A.box(193.0, 208.4, top + 1.0, top + 15.5, pi_z0 + 21.0, pi_z0 + 35.0), 'Steel - Satin')
    add(cpi, 'USB2_TONGUES', A.box(207.0, 208.8, top + 3.0, top + 13.5, pi_z0 + 25.0, pi_z0 + 31.0), 'Plastic - Glossy (Black)')
    side = A.box(pi_x0 + 3.5, pi_x0 + 12.5, top, top + 3.2, pi_z0 - 1.0, pi_z0 + 6.0)        # USB-C
    A.union(side, A.box(pi_x0 + 22.0, pi_x0 + 29.0, top, top + 3.0, pi_z0 - 1.0, pi_z0 + 6.0))  # micro HDMI 0
    A.union(side, A.box(pi_x0 + 35.5, pi_x0 + 42.5, top, top + 3.0, pi_z0 - 1.0, pi_z0 + 6.0))  # micro HDMI 1
    A.union(side, A.box(pi_x0 + 50.0, pi_x0 + 57.0, top, top + 6.0, pi_z0 - 0.5, pi_z0 + 12.0))  # audio jack
    add(cpi, 'SIDE_PORTS', side, 'Steel - Satin')
    add(cpi, 'LED_PWR', A.box(pi_x0 + 1.5, pi_x0 + 3.5, top, top + 0.8, pi_z0 + 4.0, pi_z0 + 5.6), 'LED (Red)')
    add(cpi, 'LED_ACT', A.box(pi_x0 + 1.5, pi_x0 + 3.5, top, top + 0.8, pi_z0 + 7.0, pi_z0 + 8.6), 'LED (Green)')
    add(cpi, 'CSI_CONNECTOR', A.box(pi_x0 + 43.0, pi_x0 + 47.0, top, top + 5.5, pi_z0 + 19.0, pi_z0 + 37.0), 'Plastic - Matte (White)')

    # ---- V5 Robot Radio on the rear deck between the Brain and the battery ----
    _, crd = A.fresh_component(asm, 'BUY_V5_RADIO')
    rb = A.rbox_y(-205.0, -168.0, dy + 4.0, dy + 4.0 + 18.0, -4.0, 30.0, 4.0)
    add(crd, 'V5_RADIO', rb, 'Plastic - Matte (Black)')
    add(crd, 'V5_RADIO_LED', A.box(-200.0, -194.0, dy + 22.0, dy + 22.6, 4.0, 10.0), 'LED (Green)')
    add(crd, 'V5_RADIO_BADGE', A.box(-190.0, -172.0, dy + 22.0, dy + 22.3, 4.0, 26.0), 'Paint - Enamel Glossy (Red)')

    # ---- Velcro straps ----
    _, cv = A.fresh_component(asm, 'BUY_VELCRO')
    straps = None
    for x in (148.0, 196.0):          # power bank 122..222 x, y up to dy+4+24, z 50..115
        st = A.box(x - 9.0, x + 9.0, dy + 4.0, dy + 4.0 + 25.2, 48.8, 116.2)
        A.cut(st, A.box(x - 10.0, x + 10.0, dy + 3.0, dy + 4.0 + 24.0, 50.0, 115.0))
        straps = u(straps, st)
    for x in (-215.0, -180.0):        # V5 battery x -278..-116, y 247..278, z 45..91
        st = A.box(x - 9.0, x + 9.0, dy + 4.0, 278.8, 43.8, 92.4)
        A.cut(st, A.box(x - 10.0, x + 10.0, dy + 3.0, 277.6, 44.8, 91.2))
        straps = u(straps, st)
    add(cv, 'VELCRO_STRAPS', straps, 'Plastic - Matte (Black)')

    # ---- Rod-end ball joints on the differential tie rods ----
    _, cre = A.fresh_component(asm, 'BUY_ROD_ENDS')
    dx = -V.PITCH
    balls = None
    for s in (-1, 1):
        for (x, y, z) in ((dx, 200.0, s * 158.5), (dx - 24.0, 287.0, s * 158.5)):
            balls = u(balls, A.sphere((x, y, z), 5.2))
    add(cre, 'ROD_END_BALLS', balls, 'Steel - Satin')

    # ---- Smooth rocker-bogie: fillet every PLA suspension link ----
    sus = A.asm('ASM_SUSPENSION')
    done = []
    for o in sus.occurrences:
        if not o.component.name.startswith('PRT_'):
            continue
        for b in list(o.component.bRepBodies):
            r = fillet_all(b)
            done.append('%s:%.1f' % (b.name, r))
    print('screws', n_scr, '| fillets', done)
