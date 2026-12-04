// Mission commands must start under a natural terrain LOS shadow (the M1-M6 buttons), but still queue under an injected comms fault.
import { check, equal } from './lib/check.mjs';
import RAPIER from '@dimforge/rapier3d-compat';
import { Sim } from '../src/sim/sim.js';
import { runCommand } from '../src/sim/commands.js';
await RAPIER.init();
const sim = new Sim(RAPIER);
const A = sim.autonomy;
const cmd = (l) => runCommand(sim, {}, l);
A.faults.comms = true; sim.comms.losNatural = true;
const nat = cmd('mission 1');
equal('natural LOS: mission not queued', (A.queuedCommands || []).length, 0);
check('natural LOS: no COMMS LOSS queue message', !nat.some((o) => /queued/.test(o.msg)));
A.queuedCommands = []; sim.comms.losNatural = false;
cmd('mission 1');
equal('injected comms fault: mission queued', A.queuedCommands.length, 1);
