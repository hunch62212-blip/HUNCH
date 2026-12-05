# 40_electronics.py - ASM_POWER: deck-top avionics. V5 Brain and V5 Battery (real VEX models), Raspberry Pi 4 in a
# vented case, VEXnet radio, USB-C power bank, E-stop, high-gain dish, beacon, all on printed trays and standoffs.
import math
import aegis_cad as A
import vex_lib as V

P = V.CFG


def standoffs(pts, y0, y1, r=3.2):
    b = None
    for x, z in pts:
        c = A.cyly(y0, y1, x, z, r)
        b = c if b is None else A.union(b, c)
    return b


def run(_context: str):
    if not V.doc_ok():
        return
    asm = A.asm('ASM_POWER')
    V.clear_asm_occurrences(asm)
    yt = P['deck_y1']
    # ---- V5 Brain on 8 mm standoffs, front-left pad ----
    V.part(asm, 'BRAIN_STANDOFFS', standoffs([(118, -122), (250, -122), (118, -28), (250, -28)], yt, yt + 8.0), 'alu', 'Al standoffs')
    V.place_box(asm, 'V5 Brain Simple.f3d', 'V5_BRAIN', [], (('c', 184.0), ('lo', yt + 8.0), ('c', -75.0)))
    # ---- V5 Battery + clips, rear-right pad ----
    V.place_box(asm, 'V5 Battery Simple.f3d', 'V5_BATTERY', [], (('c', -182.0), ('lo', yt + 2.0), ('c', 72.0)))
    strap = None
    for x in (-240.0, -124.0):
        s = A.rbox_x(x - 8.0, x + 8.0, yt, yt + 34.0, 46.0, 98.0, 4.0)
        A.cut(s, A.box(x - 9.0, x + 9.0, yt - 1.0, yt + 31.5, 49.0, 95.0))
        strap = s if strap is None else A.union(strap, s)
    V.part(asm, 'PRT_BATTERY_STRAPS', strap, 'black', 'TPU straps', printed=True)
    # ---- electronics tray (front-right): Pi 4 case, radio, power bank ----
    tray = A.rbox_y(100.0, 266.0, yt, yt + 4.0, 30.0, 150.0, 8.0)
    for x0 in (112.0, 160.0, 208.0):
        A.cut(tray, A.rbox_y(x0, x0 + 40.0, yt - 1, yt + 5, 40.0, 140.0, 6.0))
    V.part(asm, 'PRT_ETRAY', tray, 'darkgrey', 'PLA tray', printed=True)
    yb = yt + 4.0
    case = A.rbox_y(110.0, 205.0, yb, yb + 24.0, 40.0, 104.0, 6.0)
    A.cut(case, A.rbox_y(113.0, 202.0, yb + 2.0, yb + 22.0, 43.0, 101.0, 4.0))
    for k in range(9):                                         # vent slots
        A.cut(case, A.rbox_y(124.0 + 8.0 * k, 128.0 + 8.0 * k, yb + 20.0, yb + 26.0, 52.0, 92.0, 1.9))
    V.part(asm, 'PRT_PI4_CASE', case, 'red', 'Pi 4 case (red/white)', printed=True)
    pcb = A.box(115.0, 200.0, yb + 4.0, yb + 5.6, 44.0, 100.0)
    V.part(asm, 'PI4_PCB', pcb, 'pcb', 'Raspberry Pi 4B 8GB')
    soc = A.box(150.0, 165.0, yb + 5.6, yb + 8.0, 62.0, 77.0)
    A.union(soc, A.box(118.0, 136.0, yb + 5.6, yb + 21.0, 46.0, 98.0))   # USB/Ethernet block
    A.union(soc, A.cyly(yb + 8.0, yb + 26.0, 175.0, 70.0, 12.0))         # fan (pokes through the lid)
    V.part(asm, 'PI4_PARTS', soc, 'steel', 'SoC, ports, 30 mm fan')
    radio = A.rbox_y(214.0, 258.0, yb, yb + 22.0, 60.0, 128.0, 5.0)
    V.part(asm, 'VEX_RADIO', radio, 'darkgrey', 'VEXnet 4.0 radio')
    ant = A.cyly(yb + 22.0, yb + 110.0, 236.0, 120.0, 3.0)
    A.union(ant, A.cyly(yb + 22.0, yb + 30.0, 236.0, 120.0, 6.0))
    V.part(asm, 'RADIO_ANTENNA', ant, 'black', 'whip antenna')
    bank = A.rbox_y(-262.0, -120.0, yt, yt + 22.0, 104.0, 168.0, 7.0)
    V.part(asm, 'POWER_BANK', bank, 'black', '20 Ah USB-C PD power bank (Pi supply)')
    # ---- E-stop mushroom, rear-left ----
    est = A.rbox_y(-260.0, -200.0, yt, yt + 30.0, -150.0, -90.0, 6.0)
    A.union(est, A.cyly(yt + 30.0, yt + 38.0, -230.0, -120.0, 9.0))
    V.part(asm, 'ESTOP_BOX', est, 'yellow', 'E-stop enclosure')
    V.part(asm, 'ESTOP_BUTTON', A.cyly(yt + 38.0, yt + 52.0, -230.0, -120.0, 17.0), 'red', 'E-stop mushroom')
    # ---- high-gain dish on a mast, rear-left ----
    mast = A.cyly(yt, yt + 95.0, -150.0, -200.0, 5.0)
    A.union(mast, A.cyly(yt, yt + 6.0, -150.0, -200.0, 16.0))
    V.part(asm, 'DISH_MAST', mast, 'alu', 'Al tube')
    dish = A.sphere((-150.0, yt + 150.0, -200.0), 52.0)
    A.cut(dish, A.sphere((-150.0, yt + 153.0, -200.0), 50.5))
    A.cut(dish, A.box(-260.0, -40.0, yt + 130.0, yt + 260.0, -320.0, -80.0))
    A.rot_about(dish, 'x', -25.0, (-150.0, yt + 112.0, -200.0))
    A.union(dish, A.cyly(yt + 92.0, yt + 104.0, -150.0, -200.0, 9.0))
    V.part(asm, 'PRT_DISH', dish, 'white', 'PLA dish, foil-lined', printed=True)
    feed = A.cyl((-150.0, yt + 104.0, -200.0), (-150.0, yt + 136.0, -186.0), 2.5)
    A.union(feed, A.sphere((-150.0, yt + 136.0, -186.0), 5.0))
    V.part(asm, 'DISH_FEED', feed, 'gold', 'feed horn')
    # ---- beacon (amber) ----
    V.part(asm, 'BEACON_BASE', A.cyly(yt, yt + 12.0, -90.0, 230.0, 14.0), 'black', 'beacon base')
    V.part(asm, 'BEACON_LENS', A.cyly(yt + 12.0, yt + 34.0, -90.0, 230.0, 11.0), 'orange', 'amber beacon lens')
    print('ASM_POWER', [round(v, 1) for v in V.sim_bbox_visible(A.find_occ(A.root(), 'ASM_POWER'))])
