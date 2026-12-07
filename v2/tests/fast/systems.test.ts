import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Bus } from '../../src/core/bus.ts';
import { DT } from '../../src/core/clock.ts';
import type { SimEvents } from '../../src/core/events.ts';
import { RngStreams } from '../../src/core/rng.ts';
import { AR } from '../../src/params/aux.ts';
import { CM } from '../../src/params/comms.ts';
import { SUNV } from '../../src/params/env.ts';
import { BAT, DOCKP, LOAD, POWER_DERIVED } from '../../src/params/power.ts';
import { TH } from '../../src/params/thermal.ts';
import { PhysicsWorld } from '../../src/physics/physworld.ts';
import type { DriveCmd } from '../../src/physics/rover.ts';
import { siteLayout, TestGround } from '../../src/physics/terrain.ts';
import { Arm, armFK, armIK } from '../../src/systems/arm.ts';
import { Comms } from '../../src/systems/comms.ts';
import { PowerDock } from '../../src/systems/dock.ts';
import { Systems } from '../../src/systems/index.ts';
import { LD, nightPlan, PowerSystem } from '../../src/systems/power.ts';
import { Scout } from '../../src/systems/scout.ts';
import { Sun, type SunState } from '../../src/systems/sun.ts';
import { NB, NV, Thermal } from '../../src/systems/thermal.ts';

const CS = POWER_DERIVED.stringCapacity.value;
/** sun state at a day phase (copied: Sun.update returns its shared state) */
const at = (sun: Sun, phase: number): SunState => ({ ...sun.update((((phase - SUNV.phase0) % 1) + 1) % 1 * sun.dayS) });

test('sun: night length and the sunset/sunrise clocks agree with a scan of isDay', () => {
  const sun = new Sun(), N = 20000;
  let dark = 0;
  for (let i = 0; i < N; i++) if (!sun.isDay((i / N) * sun.dayS)) dark++;
  assert.ok(Math.abs(dark / N - sun.nightLength() / sun.dayS) < 2e-3, `scan ${dark / N} vs ${sun.nightLength() / sun.dayS}`);
  const eps = 1e-4 * sun.dayS;
  const ts = sun.timeToSunset(0);
  assert.ok(sun.isDay(ts - eps) && !sun.isDay(ts + eps), 'sunset lands on the transition');
  const tn = ts + 10 * eps, tr = sun.timeToSunrise(tn);
  assert.ok(!sun.isDay(tn + tr - eps) && sun.isDay(tn + tr + eps), 'sunrise lands on the transition');
  assert.equal(sun.timeToSunset(tn), 0);
  assert.ok(at(sun, 0.25).fluxVert > 0 && at(sun, 0.75).fluxVert === 0);
});

test('rover power ledger closes: stored0 + in - out - loss - clamp = stored', () => {
  const p = new PowerSystem(), r = new RngStreams(3).get('t');
  for (let i = 0; i < 20000; i++) {
    p.loadW.fill(0);
    p.loadW[LD.drive] = r.range(-30000, 60000); p.loadW[LD.avionics] = LOAD.avionics; p.loadW[LD.heaters] = r.range(0, 500);
    if (i === 5000) p.setContactor(2, false, 'test');
    p.step(0.5, Math.min(p.room(), r.chance(0.3) ? r.range(0, 20000) : 0), r.range(0, 3000));
  }
  assert.ok(Math.abs(p.balance()) < 1e-6 * BAT.capacity, `residual ${p.balance()} J`);
  // a pack drained flat clamps, and the clamp is booked
  p.loadW.fill(0); p.loadW[LD.avionics] = 100000;
  for (let i = 0; i < 20000; i++) p.step(1, 0, 0);
  assert.ok(p.depleted && p.clampJ < 0, "the demand an empty pack cannot serve is booked as a negative clamp");
  assert.ok(Math.abs(p.balance()) < 1e-6 * BAT.capacity, `residual ${p.balance()} J`);
});

test('survival mode below 6 % SOC holds until 30 %', () => {
  const bus = new Bus<SimEvents>(), p = new PowerSystem(bus);
  p.bat.E.fill(0.07 * CS);
  p.loadW.fill(0); p.loadW[LD.avionics] = 20000;
  let n = 0;
  while (!p.survival && n++ < 10000) p.step(1, 0, 0);
  assert.ok(p.survival && p.bat.soc() > 0.05 && p.bat.soc() < 0.06, `soc ${p.bat.soc()}`);
  assert.ok(bus.since('power').some((e) => e.kind === 'survival'));
  p.loadW.fill(0); p.loadW[LD.avionics] = LOAD.survivalVault;
  while (p.bat.soc() < 0.295) { p.step(10, p.room(), 0); assert.ok(p.survival, `left survival at ${p.bat.soc()}`); }
  for (let i = 0; i < 100 && p.survival; i++) p.step(10, p.room(), 0);
  assert.ok(!p.survival && p.bat.soc() >= 0.3);
});

test('night plan: continue, return to the dock, or stranded survival on the remaining energy', () => {
  const cap = BAT.capacity;
  const base = { energyJ: 0.8 * cap, capJ: cap, distToDock: 1000, speed: 1, nightS: 354 * 3600, marginS: 600 };
  assert.equal(nightPlan({ ...base, toSunset: 10 * 3600 }).action, 'continue');
  assert.equal(nightPlan({ ...base, toSunset: 1200 }).action, 'return-to-dock');
  assert.equal(nightPlan({ ...base, toSunset: 500 }).action, 'stranded-survival');
  // 154 W x 354 h is 36 % of the pack above the 6 % survival floor
  assert.equal(nightPlan({ ...base, energyJ: 0.3 * cap, toSunset: 0 }).survivable, false);
  assert.equal(nightPlan({ ...base, energyJ: 0.5 * cap, toSunset: 0 }).survivable, true);
});

test('comms: 2.6 s Earth delay, loss timeout, store-and-forward, E-stop bypass, 250 ms watchdog latch', () => {
  const bus = new Bus<SimEvents>(), g = new TestGround();
  const c = new Comms<string>(new RngStreams(5).get('comms'), bus);
  const mast = { x: 0, y: 5, z: 0 }, relay = { x: 100, z: 0 }, out: string[] = [];
  let t = 0;
  const run = (sec: number): number => {
    let stops = 0;
    for (let i = 0; i < Math.round(sec / DT); i++) { t += DT; bus.now = t; stops += c.step(t, DT, g, mast, relay, out); }
    return stops;
  };
  run(0.6);
  assert.ok(c.linked());
  while (c.pending() === 0) c.send(t, 'a'); // 1 % seeded packet loss
  run(CM.oneWayDelay - 0.1);
  assert.equal(out.length, 0, 'not before the delay');
  run(0.2);
  assert.deepEqual(out, ['a']);
  out.length = 0;
  // radio fault: link lost after the timeout, commands wait, the local E-stop still arrives
  c.radioOk = false;
  run(CM.lossTimeout + 0.1);
  assert.ok(c.lost && bus.since('comms').some((e) => e.kind === 'loss'));
  assert.match(c.send(t, 'b').reason, /queued/);
  c.sendEstop(t);
  assert.equal(run(CM.localDelay + 0.02), 1);
  c.radioOk = true;
  run(0.1);
  assert.ok(!c.lost && bus.since('comms').some((e) => e.kind === 'restored'));
  run(CM.oneWayDelay + 0.1);
  assert.deepEqual(out, ['b']);
  // heartbeat watchdog
  c.hbOk = false;
  assert.equal(run(0.2), 0);
  assert.equal(run(0.1), 1);
  assert.ok(c.watchdog);
  c.hbOk = true;
  assert.equal(run(0.5), 0);
  assert.ok(c.watchdog, 'latched until reset');
  c.resetWatchdog(t);
  run(0.5);
  assert.ok(!c.watchdog);
});

test('thermal: heaters hold vault and battery through the night; louvers close cold and open hot', () => {
  const th = new Thermal(), sun = new Sun(), night = at(sun, 0.75);
  for (let i = 0; i < 48 * 60; i++) th.step(60, night, sun.dayS);
  assert.ok(Math.abs(th.T[NV]! - TH.vaultSet) < 3, `vault ${th.T[NV]! - 273.15} C`);
  assert.ok(Math.abs(th.T[NB]! - TH.batSet) < 3, `battery ${th.T[NB]! - 273.15} C`);
  assert.ok(th.heaterW[NV]! > 0 && th.rad[NV]! <= TH.louverMin * TH.vaultEmis + 1e-9);
  th.Q[NV] = 4000;
  for (let i = 0; i < 24 * 60; i++) th.step(60, night, sun.dayS);
  assert.ok(th.rad[NV]! > TH.louverMin * TH.vaultEmis && th.heaterW[NV] === 0, 'hot vault opens its louver');
  // a failed heater lets the vault cool
  th.Q[NV] = 0; th.heaterOk[NV] = 0;
  for (let i = 0; i < 24 * 60; i++) th.step(60, night, sun.dayS);
  assert.ok(th.T[NV]! < TH.vaultSet - 5);
});

test('radiators: covers shut while driving and the wax soaks the vault heat; dust builds up when open; the dust shield lifts it', () => {
  const th = new Thermal(), sun = new Sun(), noon = at(sun, 0.25);
  th.Q[NV] = 1000; th.Q[NB] = 300;
  // drive 1 h at 1 m/s: covers stay shut until a node runs hot, the vault parks on the wax melting point
  let maxV = 0;
  for (let i = 0; i < 3600; i++) { th.motion(1, true); th.step(1, noon, sun.dayS); maxV = Math.max(maxV, th.T[NV]!); }
  assert.ok(th.wax > 0.05, `wax melted ${th.wax}`);
  assert.ok(maxV < TH.vaultHot, `vault peak ${maxV - 273.15} C`);
  const dustShut = th.dust[0]!;
  assert.ok(dustShut < 3600 * TH.dustPerM * 0.6, `dust under closed covers ${dustShut}`);
  // stop: the covers open, the wax refreezes
  for (let i = 0; i < 2400; i++) { th.motion(0, false); th.step(1, noon, sun.dayS); }
  assert.ok(th.cover > 0.99, 'covers open at a stop');
  assert.ok(th.wax < 0.01 && th.T[NV]! < TH.waxMelt, `wax refrozen ${th.wax}, vault ${th.T[NV]! - 273.15} C`);
  // forced open while driving 3 km: dust builds up and raises the solar load
  th.setCovers('open');
  for (let i = 0; i < 3000; i++) { th.motion(1, true); th.step(1, noon, sun.dayS); }
  const dusty = th.dust[0]!;
  assert.ok(dusty > 0.2 && th.dust[1]! < dusty, `side ${dusty}, top ${th.dust[1]}`);
  // the dust shield runs only at a stop with the covers open, and lifts most of the loose dust
  assert.ok(th.startEds().accepted);
  assert.equal(th.startEds().accepted, false, 'one cycle at a time');
  for (let i = 0; i < 120; i++) { th.motion(0, false); th.step(1, noon, sun.dayS); }
  assert.equal(th.edsRuns, 1);
  assert.ok(Math.abs(th.dust[0]! - (TH.edsFloor + (dusty - TH.edsFloor) * (1 - TH.edsRemove))) < 0.02, `after cleaning ${th.dust[0]}`);
  // forced shut refuses a cleaning cycle; the snapshot round-trips
  th.setCovers('closed');
  assert.equal(th.startEds().accepted, false);
  const t2 = new Thermal(); t2.restore(th.snapshot());
  assert.deepEqual(t2.snapshot(), th.snapshot());
});

test('radiators: shut covers cut the night heater power on a parked rover', () => {
  const sun = new Sun(), night = at(sun, 0.75), heat = (mode: 'auto' | 'open'): number => {
    const th = new Thermal(); th.setCovers(mode); th.Q[NV] = 150;
    let j = 0;
    for (let i = 0; i < 48 * 60; i++) { th.step(60, night, sun.dayS); if (i >= 24 * 60) j += th.heaterTotal() * 60; }
    return j;
  };
  const shut = heat('auto'), open = heat('open');
  assert.ok(shut < 0.7 * open, `heater energy shut ${(shut / 3.6e6).toFixed(1)} kWh vs open ${(open / 3.6e6).toFixed(1)} kWh`);
});

test('power dock: night park carries the rover bus so its pack holds through a 354 h night; ledgers close', () => {
  const dock = new PowerDock(), p = new PowerSystem(), sun = new Sun(), night = at(sun, 0.75);
  const soc0 = p.bat.soc();
  for (let i = 0; i < 354 * 60; i++) {
    p.loadW.fill(0);
    p.loadW[LD.avionics] = LOAD.sleepAvionics; p.loadW[LD.comms] = LOAD.comms; p.loadW[LD.heaters] = 100;
    const busW = LOAD.sleepAvionics + LOAD.comms + 100;
    p.step(60, dock.step(60, night, 0.2, p.room(), busW), 0);
  }
  assert.ok(dock.coupled && dock.night);
  assert.ok(p.bat.soc() >= soc0 - 0.01, `rover soc ${soc0} -> ${p.bat.soc()}`);
  assert.ok(dock.bankSoc() > DOCKP.bankFloor && !dock.dark, `bank ${dock.bankSoc()}`);
  assert.ok(Math.abs(dock.balance()) < 1e-6 * dock.bankCap, `dock residual ${dock.balance()}`);
  assert.ok(Math.abs(p.balance()) < 1e-6 * BAT.capacity);
  // off the pad nothing flows
  assert.equal(dock.step(60, night, Infinity, p.room(), 400), 0);
});

test('power dock by day: the arrays charge the bank, surplus is curtailed', () => {
  const dock = new PowerDock(), sun = new Sun(), noon = at(sun, 0.25);
  dock.bank = 0.3 * dock.bankCap;
  dock.led.bank0 = dock.bank;
  for (let i = 0; i < 2000; i++) dock.step(60, noon, Infinity, 0, 0);
  assert.ok(dock.bankSoc() > 0.99 && dock.curtailW > 0 && !dock.night);
  assert.ok(Math.abs(dock.balance()) < 1e-6 * dock.bankCap);
});

test('arm IK/FK round trip; scout leads around a rock and maps it', () => {
  for (const [x, y] of [[3.4, 1.7], [-1, 6], [2.5, 3]] as const) {
    const q = armIK(x, y);
    assert.ok(q, `reach ${x},${y}`);
    const h = armFK(q[0], q[1], { x: 0, y: 0 });
    assert.ok(Math.abs(h.x - x) < 1e-9 && Math.abs(h.y - y) < 1e-9);
  }
  assert.equal(armIK(AR.shoulderX + 10, AR.shoulderY), null);
  const g = new TestGround();
  g.rocks.push({ x: 30, z: 0, y: 0, r: 1.2 });
  const s = new Scout();
  s.place(g, 0, 0, 0);
  s.command('lead');
  const rover = { x: -40, y: 0, z: 0, yaw: 0 } as unknown as Parameters<Scout['step']>[3];
  for (let i = 0; i < 60 * 30; i++) s.step(i / 30, 1 / 30, g, rover, { x: 70, z: 0 });
  assert.ok(Math.hypot(s.x - 70, s.z) < 3, `scout at ${s.x.toFixed(1)}, ${s.z.toFixed(1)}`);
  assert.ok(s.nHaz >= 1 && Math.abs(s.haz[0]! - 30) < 0.01, 'rock mapped');
  assert.ok(s.E < s.soc() * 1e12 && s.soc() < 1);
});

test('systems: fixed tick order runs with the physics; ledgers close; snapshot/restore replays the hash', async () => {
  const g = new TestGround(), site = siteLayout((x, z) => g.heightAt(x, z));
  const phys = await PhysicsWorld.create(g, { start: { x: 0, z: 0, yaw: 0 }, collide: false, cargo: [{ id: 'A1', type: 'acm', x: Arm.graspX('acm'), z: 0, yaw: 0 }] });
  const streams = new RngStreams(9), bus = new Bus<SimEvents>();
  const sys = new Systems<string>(phys, site, streams, bus);
  const cmd: DriveCmd = { vL: 1, vR: 1, accel: 0.5, brake: false, estop: false };
  let t = 0;
  const run = (n: number, c: DriveCmd): void => { for (let i = 0; i < n; i++) { phys.step(c); t += DT; bus.now = t; sys.step(t, DT); } };
  run(480, cmd);
  assert.ok(Math.hypot(sys.sensors.x - phys.pose.x, sys.sensors.z - phys.pose.z) < 0.5, 'dead reckoning tracks');
  assert.ok(sys.power.loadW[LD.drive]! > 0 && Math.abs(sys.power.balance()) < 1e-6 * BAT.capacity);
  const sp = phys.snapshot(), ss = sys.snapshot(), rs = streams.snapshot(), t0 = t;
  run(240, cmd);
  const h1 = sys.hash(phys.hash()).hex();
  phys.restore(sp); sys.restore(ss); streams.restore(rs); t = t0;
  run(240, cmd);
  assert.equal(sys.hash(phys.hash()).hex(), h1);
});

test('arm kit: picks an ACM onto the deck and sets it down; misses outside tolerance; trips on overload', async () => {
  const mk = (type: string, z = 0): Promise<PhysicsWorld> => PhysicsWorld.create(new TestGround(), {
    start: { x: 0, z: 0, yaw: 0 }, collide: false, cargo: [{ id: 'A1', type, x: Arm.graspX(type), z, yaw: 0 }],
  });
  const go = (arm: Arm, phys: PhysicsWorld): number => {
    let t = 0;
    do { arm.step(0.05, phys, true); t += 0.05; } while (arm.phase !== 'stowed' && t < 600);
    return t;
  };
  const phys = await mk('acm'), arm = new Arm(), m0 = phys.mass;
  assert.ok(arm.pick(phys, 0).accepted);
  assert.equal(arm.pick(phys, 0).accepted, false, 'busy');
  const tp = go(arm, phys);
  assert.equal(arm.result, 'picked', arm.reason);
  assert.equal(phys.cargo[0]!.phase, 'deck');
  assert.ok(Math.abs(phys.mass - m0 - 2400) < 1e-6 && tp < 300, `pick ${tp.toFixed(0)} s`);
  assert.ok(arm.place(phys).accepted);
  go(arm, phys);
  assert.equal(arm.result, 'placed', arm.reason);
  const c = phys.cargo[0]!;
  assert.ok(c.phase === 'ground' && Math.abs(phys.mass - m0) < 1e-6);
  assert.ok(Math.abs(c.x - Arm.graspX('acm')) < 0.05 && Math.abs(c.z) < 0.05 && Math.abs(c.y - 1.142 / 2) < 0.05, `set down at ${c.x}, ${c.y}, ${c.z}`);
  const p2 = await mk('acm', 0.2), a2 = new Arm();
  a2.pick(p2, 0); go(a2, p2);
  assert.equal(a2.result, 'miss');
  assert.equal(p2.cargo[0]!.phase, 'ground');
  const p3 = await mk('acmHeavy'), a3 = new Arm();
  a3.pick(p3, 0); go(a3, p3);
  assert.equal(a3.result, 'overload');
  assert.equal(p3.cargo[0]!.phase, 'ground');
});
