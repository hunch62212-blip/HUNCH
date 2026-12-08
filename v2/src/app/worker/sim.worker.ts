// The sim worker: owns one Sim, steps it at 120 Hz times the warp factor against the wall clock, publishes the render
// frame every slice (SharedArrayBuffer, or a posted copy) and a UI snapshot plus new events five times a second.
// The page never touches the sim directly; every command goes through submit() and gets {accepted, reason} back.
/// <reference lib="webworker" />
import { hashString } from '../../core/hash.ts';
import { DT } from '../../core/clock.ts';
import type { SimEventType } from '../../core/events.ts';
import { taskText } from '../../exec/missions.ts';
import { Sim } from '../../exec/sim.ts';
import { paramsCanonical } from '../../params/index.ts';
import { D } from '../../params/vehicle.ts';
import { ARM_PHASES } from '../../systems/arm.ts';
import { LOAD_IDS, SOURCE_IDS, SRC_I } from '../../systems/power.ts';
import { COVER_MODES, NB, NODES, NV } from '../../systems/thermal.ts';
import { KIT_KG, LRUS } from '../../params/faults.ts';
import { FRAME_LEN, FrameWriter, packFrame } from './frame.ts';
import type { EventRec, FromWorker, StartOptions, ToWorker, UiState } from './protocol.ts';

const ctx = self as unknown as DedicatedWorkerGlobalScope;
const post = (m: FromWorker, transfer: Transferable[] = []): void => ctx.postMessage(m, transfer);

let sim: Sim | null = null;
let writer: FrameWriter | null = null;
const frame = new Float64Array(FRAME_LEN);
let warp = 1, paused = false;
let simDebt = 0; // sim seconds owed to the wall clock
let lastWall = 0, lastUi = 0, lastFramePost = 0, framesInFlight = 0;
let events: EventRec[] = [];
let pathVersion = 0, lastPathRef: number[] | null = null;
let achieved = 0, achAcc = 0, achWall = 0;
let gen = 0; // bumps on restart so a stale loop stops
const PARAMS_HASH = hashString(paramsCanonical());
const KWH = 1 / 3.6e6;

async function start(opts: StartOptions): Promise<void> {
  const my = ++gen;
  post({ type: 'progress', text: 'generating terrain and physics' });
  const s = await Sim.create({ seed: opts.seed, sun: opts.sun, phase0: opts.phase0, rocks: opts.rocks });
  if (my !== gen) return;
  sim = s; events = []; pathVersion++; lastPathRef = null; simDebt = 0;
  s.bus.onAny((type: SimEventType, data, t) => {
    events.push({ t, type, data: data as unknown as Record<string, unknown> });
    if (events.length > 2000) events.splice(0, events.length - 2000);
  });
  const T = s.terrain!;
  const h = T.h.slice();
  let minH = Infinity, maxH = -Infinity;
  for (let i = 0; i < h.length; i++) { const v = h[i]!; if (v < minH) minH = v; if (v > maxH) maxH = v; }
  const R = T.rocks;
  const rocks = R ? { x: R.x.slice(), y: R.y.slice(), z: R.z.slice(), r: R.r.slice(), yaw: R.yaw.slice(), shape: R.shape.slice(), cell: R.cell, cells: R.cells, half: R.half, start: R.start.slice() } : null;
  const P = s.sys.ports;
  const structures = [{ id: 'hab', x: s.site.hab.x, y: 0, z: s.site.hab.z, yaw: s.site.heading, hx: 0, hy: 0, hz: 0 }];
  post({
    type: 'ready', opts, paramsHash: PARAMS_HASH,
    terrain: { n: T.n, spacing: T.spacing, half: T.half, seed: T.seed, h, minH, maxH, rocks },
    scene: {
      site: JSON.parse(JSON.stringify(s.site)), armPhases: [...ARM_PHASES],
      ports: { x: [...P.x], z: [...P.z], y: P.y, ax: P.ax, az: P.az, yaw: P.yaw },
      cargo: s.phys.cargo.map((c) => ({ id: c.id, type: c.type })), structures,
    },
  }, [h.buffer, ...(rocks ? [rocks.x.buffer, rocks.y.buffer, rocks.z.buffer, rocks.r.buffer, rocks.yaw.buffer, rocks.shape.buffer, rocks.start.buffer] : [])]);
  lastWall = performance.now();
  publish(true);
  sendUi();
  loop(my);
}

function publish(force = false): void {
  if (!sim) return;
  packFrame(sim, frame, ARM_PHASES);
  if (writer) { writer.publish(frame); return; }
  const now = performance.now();
  if (!force && (now - lastFramePost < 14 || framesInFlight > 2)) return;
  lastFramePost = now; framesInFlight++;
  const copy = frame.slice();
  post({ type: 'frame', buf: copy }, [copy.buffer]);
}

let lastSpd = 0, lastSpdT = -1, accF = 0;
/** Drive and stability readouts for the HUD (accel from the speed change between UI samples, low-passed). */
function driveUi(s: NonNullable<typeof sim>): UiState['drive'] {
  const p = s.phys.pose, rv = s.phys.rover, B = s.phys.ballast, t = s.world().t;
  if (lastSpdT >= 0 && t > lastSpdT) accF += 0.5 * ((p.speed - lastSpd) / (t - lastSpdT) - accF);
  else if (t < lastSpdT) accF = 0;
  lastSpd = p.speed; lastSpdT = t;
  const cmd = (rv.vCmdL + rv.vCmdR) / 2;
  const dir = Math.abs(p.speed) > 0.02 ? Math.sign(p.speed) : Math.sign(cmd) || 1;
  let thr = 0, brk = 0;
  const A = rv.ax, slide = Math.abs(p.vx * A[6]! + p.vy * A[7]! + p.vz * A[8]!);
  for (let i = 0; i < 6; i++) {
    if (i !== 2 && i !== 3) { thr += rv.torque[i]! * dir; brk += Math.abs(rv.brakeTq[i]!); }
  }
  // drive torque against the motion is regenerative braking; the friction brake counts only while the rover moves
  let effort = thr / (4 * D.peakTorque);
  if (Math.abs(p.speed) > 0.02 || rv.estopped) effort -= brk / (4 * D.brakeTorque);
  else if (rv.holding) effort = -0.05;
  return {
    accel: accF, effort: Math.max(-1, Math.min(1, effort)), cmdV: cmd, cap: D.speedCap, accelCap: D.accelCap,
    pitch: p.pitch * 180 / Math.PI, roll: p.roll * 180 / Math.PI,
    ballastX: B.x, ballastZ: B.z, ballastTx: B.tx, ballastTz: B.tz, ballastAuto: B.auto,
    tcs: [...rv.tcs], torque: [...rv.torque], holding: rv.holding, slide, grip: s.exec.grip(),
    yawRate: p.yawRate, mass: p.mass,
  };
}

function radUi(s: Sim): UiState['rad'] {
  const th = s.sys.thermal;
  return {
    vaultC: th.T[NV]! - 273.15, batC: th.T[NB]! - 273.15, louverV: th.louver[0]!, louverB: th.louver[1]!, cover: th.cover,
    coverMode: COVER_MODES[th.coverMode] ?? 'auto', coverFail: !Number.isNaN(th.coverStuck), dustV: th.dust[0]!, dustB: th.dust[1]!, wax: th.wax, heaterW: th.heaterTotal(),
    edsW: th.edsPower(), eds: th.eds, edsRuns: th.edsRuns,
  };
}

function maintUi(s: Sim): UiState['maint'] {
  const h = s.sys.health, stopped = s.sys.stopped(), docked = s.sys.dock.coupled, m = h.maint;
  const lruOf = (id: string) => LRUS.findIndex((l) => l.id === id);
  return {
    swap: m ? { key: m.key, lru: m.lru, name: LRUS[lruOf(m.lru)]?.name ?? m.lru, inst: m.inst, left: m.left, total: m.total, src: m.src } : null,
    faults: h.faults.filter((f) => f.active && f.detected).map((f) => {
      const i = lruOf(f.mode.lru), l = LRUS[i]!, c = h.swapCheck(f.key, stopped, docked);
      const why = c.ok ? (s.exec.mission && !s.exec.held ? 'a mission is running: hold or abort it first' : '') : c.reason;
      return { key: f.key, title: f.mode.title, severity: f.mode.severity, lru: l.id, name: l.name, where: l.repair, minutes: l.minutes, kit: h.kit[i]!, depot: h.depot[i]!, clean: l.qty === 0, why };
    }),
    spares: LRUS.map((l, i) => ({ id: l.id, name: l.name, kit: h.kit[i]!, depot: h.depot[i]! })),
    kitKg: LRUS.reduce((kg, l, i) => kg + h.kit[i]! * l.kg, 0), kitFullKg: KIT_KG, swaps: h.swaps,
  };
}

function navUi(s: NonNullable<typeof sim>): UiState['nav'] {
  const r = s.exec.run, t = s.exec.mission ? r.prog[r.pc] : undefined, g = s.exec.guardFree;
  return {
    step: Math.max(0, Math.min(r.prog.length, r.pc + 1)), steps: s.exec.mission ? r.prog.length : 0, task: t ? taskText(t) : '',
    replans: r.replans, nHaz: s.exec.hazards.n, guard: Number.isFinite(g) ? g : -1, crab: s.sys.sensors.beta,
  };
}

function sendUi(): void {
  const s = sim;
  if (!s) return;
  const w = s.world(), sys = s.sys, pw = sys.power, sun = sys.sun.s, rv = s.phys.rover;
  const { fx, ...world } = w;
  const fxo: Record<string, number | boolean> = {};
  for (const [k, v] of Object.entries(fx)) if (typeof v === 'number' || typeof v === 'boolean') fxo[k] = v;
  const path = s.exec.run.path;
  let pathArr: Float32Array | null = null;
  if (path !== lastPathRef) { lastPathRef = path; pathVersion++; pathArr = Float32Array.from(path); }
  const hz = s.exec.hazards;
  const ui: UiState = {
    world, fx: fxo, report: { ...s.exec.report }, warp, achieved, paused, macro: s.macro,
    sun: { elev: sun.elev, az: sun.az, phase: sun.phase, day: sun.day, frac: sun.frac },
    power: {
      loads: LOAD_IDS.map((n, i) => ({ name: n, kwh: pw.outJ[i]! * KWH })),
      sources: SOURCE_IDS.map((n, i) => ({ name: n, kwh: pw.inJ[i]! * KWH })),
      lossKwh: pw.lossJ * KWH, clampKwh: pw.clampJ * KWH, storedKwh: pw.bat.stored() * KWH, stored0Kwh: pw.stored0 * KWH,
      balanceJ: pw.balance(), soc: pw.bat.soc(), survival: pw.survival, packW: rv.elecW,
      dockW: pw.srcW[SRC_I.dock]!, solarW: pw.srcW[SRC_I.solar]!, regenW: pw.srcW[SRC_I.regen]!,
      outW: pw.loadW.reduce((a, b) => a + b, 0), dumpW: pw.dumpW,
    },
    dock: { bankKwh: sys.dock.bank * KWH, bankCapKwh: sys.dock.bankCap * KWH, solarW: sys.dock.solarW, deliveredW: sys.dock.deliveredW, coupled: sys.dock.coupled, night: sys.dock.night },
    faults: sys.health.faults.filter((f) => f.active || f.detected).map((f) => ({ key: f.key, id: f.mode.id, inst: f.inst, title: f.mode.title, severity: f.mode.severity, active: f.active, detected: f.detected })),
    comms: { pending: sys.comms.pending(), linked: w.linked },
    tip: s.phys.pose.tip, speed: s.phys.pose.speed, lift: s.phys.lift.s, slip: [...rv.slip], loads: [...rv.W],
    drive: driveUi(s),
    nav: navUi(s),
    thermal: NODES.map((n, i) => ({ name: n, c: sys.thermal.T[i]! - 273.15 })),
    rad: radUi(s), maint: maintUi(s),
    hazards: Float32Array.from(hz.h.subarray(0, Math.min(hz.n, 600) * 3)), nHaz: Math.min(hz.n, 600),
    path: pathArr, pathVersion,
  };
  const ev = events; events = [];
  post({ type: 'ui', ui, events: ev });
}

function loop(my: number): void {
  if (my !== gen || !sim) return;
  const s = sim;
  const t0 = performance.now();
  const wallDt = Math.min(0.25, (t0 - lastWall) / 1000);
  lastWall = t0;
  if (!paused) {
    simDebt = Math.min(simDebt + wallDt * warp, Math.max(0.5, warp * 0.25));
    let done = 0;
    // spend at most ~10 ms of wall time per slice so the frame and command messages stay responsive
    while (simDebt >= DT && performance.now() - t0 < 10) {
      for (let k = 0; k < 16 && simDebt >= DT; k++) { const d = s.step(); simDebt -= d; done += d; }
    }
    achAcc += done; achWall += wallDt;
    if (achWall >= 1) { achieved = achAcc / achWall; achAcc = 0; achWall = 0; }
  }
  publish();
  if (t0 - lastUi > 200) { lastUi = t0; sendUi(); }
  const spent = performance.now() - t0;
  setTimeout(() => loop(my), Math.max(0, 6 - spent));
}

ctx.onmessage = (e: MessageEvent<ToWorker>) => {
  const m = e.data;
  try {
    switch (m.type) {
      case 'init':
        if (m.sab) writer = new FrameWriter(m.sab);
        void start(m.opts).catch((err: unknown) => post({ type: 'error', message: String((err as Error)?.stack ?? err) }));
        break;
      case 'restart':
        sim = null;
        void start(m.opts).catch((err: unknown) => post({ type: 'error', message: String((err as Error)?.stack ?? err) }));
        break;
      case 'cmd': {
        if (!sim) { post({ type: 'result', id: m.id, result: { accepted: false, reason: 'sim is still loading' } }); break; }
        const result = sim.submit(m.cmd, m.source);
        post({ type: 'result', id: m.id, result });
        break;
      }
      case 'warp': warp = Math.max(0, Math.min(2000, m.warp)); break;
      case 'pause': paused = m.paused; if (!paused) lastWall = performance.now(); break;
      case 'hash':
        if (sim) post({ type: 'hash', id: m.id, hash: sim.hash(), tick: sim.tick, t: sim.t, log: JSON.parse(JSON.stringify(sim.log)) as unknown[] });
        break;
      case 'frameAck': framesInFlight = Math.max(0, framesInFlight - 1); break;
    }
  } catch (err) {
    post({ type: 'error', message: String((err as Error)?.stack ?? err) });
  }
};
