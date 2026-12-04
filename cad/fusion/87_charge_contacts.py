# 87_charge_contacts.py - v1.9: charging receiver moved off the belly (tunnel is open) to the rear end of the deck.
# Two spring-loaded copper contact pads on a small rear plate; they meet the dock's rear-docking blades.
import adsk.core, adsk.fusion
import aegis_cad as A

def run(_context: str):
    if not A.doc_ok():
        return
    P = A.P
    asm = A.asm('ASM_POWER')
    _, c = A.fresh_component(asm, 'PRT_CHG_RECEIVER')
    xr = -294.9                                   # deck rear edge (deck sheet x min)
    y0 = P('ch_deckY') - 4.0
    plate = A.box(xr - 6.0, xr, y0 - 14.0, y0 + 14.0, -40.0, 40.0)
    A.add_body(c, 'CHG_PLATE', plate, 'black', '4 mm PETG plate, 2 x M3 to the deck rear edge')
    for sz, nm in ((1, 'POS'), (-1, 'NEG')):
        A.add_body(c, 'CHG_PAD_' + nm, A.box(xr - 9.0, xr - 6.0, y0 - 6.0, y0 + 6.0, sz * 25.0 - 8.0, sz * 25.0 + 8.0), 'gold',
                   'copper contact pad 16 x 12 mm, spring loaded')
    print('charge receiver at x=%.1f' % xr)
