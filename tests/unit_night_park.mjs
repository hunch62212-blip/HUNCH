// Night park (USER DECISION 2026-12-03): the dock charges from its arrays by day and carries the parked rover through the night.
// Pass: sunset clock correct; an idle rover starts the night-park mission when sunset is near and not before; it never takes over
// while a mission runs or while loaded; the dock bank carries the worst-case rover night load (survival + hub heaters + 40 W
// mechanism heaters) for a full 354 h night from its 50 % reserve.
import { check, within, atLeast } from './lib/check.mjs';
import RAPIER from '@dimforge/rapier3d-compat';
import { Sim } from '../src/sim/sim.js';
import { runCommand } from '../src/sim/commands.js';
import { POWER_DOCK } from '../src/sim/config.js';
await RAPIER.init();
const sim = new Sim(RAPIER), A = sim.autonomy, R = sim.rover, PD = sim.powerDock;
const cmd = (l) => runCommand(sim, {}, l);
const run = (s) => { const end = sim.time + s; while (sim.time < end) sim.stepOnce(); };
if (!R.powered) { cmd('start'); run(5); }
run(2);
// sunset clock: lunar cycle 900 s, sun sets at phase 0.484
sim.lunar.on = true; sim.lunar.periodS = 900; sim.lunar.phase = 0.25; run(1.5);
within('sunset clock at midday (phase 0.25)', A.sunsetInS(), 900 * 0.234 - 3, 900 * 0.234 + 3, ' s', 0);
check('no night return at midday', !A.gen, A.missionName || 'idle');
// close to sunset: must start
const p = R.pose(), L = PD.layout, need = Math.hypot(p.x - L.pad.x, p.z - L.pad.z) / 0.8 + 120;
sim.lunar.periodS = Math.max(900, need * 4); sim.lunar.phase = 0.484 - 0.9 * need / sim.lunar.periodS; run(12);
check('idle rover starts night park before sunset', /Night park/.test(A.missionName || ''), A.missionName || 'idle');
// not while a mission runs
A.abort('test'); cmd('goto ' + (p.x + 5).toFixed(1) + ' ' + p.z.toFixed(1)); run(12);
check('never replaces a running mission', !/Night park/.test(A.missionName || ''), A.missionName || 'idle');
A.abort('test'); sim.lunar.on = false;
// dock bank sizing for the worst-case rover night load
const worstW = 155 + 6 * 6.2 + 40;
PD.bankWh = POWER_DOCK.nightReserveSoc * POWER_DOCK.bankWh;
console.log(`dock bank night park endurance at ${worstW.toFixed(0)} W rover load: ${PD.nightParkHours(worstW).toFixed(0)} h from the 50 % reserve; from full: ${(PD.nightParkHours(worstW) * (1 - 0.12) / (POWER_DOCK.nightReserveSoc - 0.12)).toFixed(0)} h`);
atLeast('dock bank carries the worst-case rover night load for a 354 h night (from the 50 % reserve)', PD.nightParkHours(worstW), 354, ' h', 0);
