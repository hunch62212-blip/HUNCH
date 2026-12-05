// The sim worker: owns one Sim, steps it at 120 Hz times the warp factor against the wall clock, publishes the render
// frame every slice (SharedArrayBuffer, or a posted copy) and a UI snapshot plus new events five times a second.
// The page never touches the sim directly; every command goes through submit() and gets {accepted, reason} back.
/// <reference lib="webworker" />
import { hashString } from '../../core/hash.ts';
import { DT } from '../../core/clock.ts';
import type { SimEventType } from '../../core/events.ts';
import { Sim } from '../../exec/sim.ts';
import { paramsCanonical } from '../../params/index.ts';
import { ARM_PHASES } from '../../systems/arm.ts';
import { LOAD_IDS, SOURCE_IDS } from '../../systems/power.ts';
import { NODES } from '../../systems/thermal.ts';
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
    },
    dock: { bankKwh: sys.dock.bank * KWH, bankCapKwh: sys.dock.bankCap * KWH, solarW: sys.dock.solarW, deliveredW: sys.dock.deliveredW, coupled: sys.dock.coupled, night: sys.dock.night },
    faults: sys.health.faults.filter((f) => f.active || f.detected).map((f) => ({ key: f.key, id: f.mode.id, inst: f.inst, title: f.mode.title, severity: f.mode.severity, active: f.active, detected: f.detected })),
    comms: { pending: sys.comms.pending(), linked: w.linked },
    tip: s.phys.pose.tip, speed: s.phys.pose.speed, lift: s.phys.lift.s, slip: [...rv.slip], loads: [...rv.W],
    thermal: NODES.map((n, i) => ({ name: n, c: sys.thermal.T[i]! - 273.15 })),
    scout: { mode: sys.scout.mode, x: sys.scout.x, z: sys.scout.z, batt: sys.scout.soc() },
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
