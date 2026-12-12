// The render frame: one flat Float64Array the sim worker writes after its steps and the renderer reads every
// animation frame. Shared through a SharedArrayBuffer (two slots under a seqlock) when the page is cross-origin
// isolated, otherwise posted as a transferable copy. No Three.js here: the layout, packing and interpolation are
// plain functions so Node tests can check them, including that the per-frame paths allocate nothing.
import type { Sim } from '../../exec/sim.ts';

export const MAX_CARGO = 12;
export const MAX_PORTS = 8;
export const CARGO_STRIDE = 5; // x y z yaw phase
export const CARGO_PHASES = ['ground', 'carried', 'berthed', 'arm', 'deck'] as const;

/** Offsets into the frame. Multi-value fields give the first index. */
export const F = {
  seq: 0, t: 1, tick: 2,
  x: 3, y: 4, z: 5, qx: 6, qy: 7, qz: 8, qw: 9,
  speed: 10, tip: 11,
  wheel: 12, // 6 x (body x, body y)
  spin: 24, // 6 wheel angles
  piv: 30, // bogie pivots: left x y, right x y (body)
  rho: 34, bL: 35, bR: 36,
  lift: 37,
  load: 38, // 6 wheel loads (N)
  slip: 44, // 6 slip ratios
  sun: 50, // dx dy dz frac
  arm: 54, // phase index, cargo, busy, -
  nCargo: 58,
  cargo: 59, // MAX_CARGO x CARGO_STRIDE
  port: 59 + MAX_CARGO * CARGO_STRIDE, // MAX_PORTS port states
  estop: 59 + MAX_CARGO * CARGO_STRIDE + MAX_PORTS,
  night: 60 + MAX_CARGO * CARGO_STRIDE + MAX_PORTS,
  docked: 61 + MAX_CARGO * CARGO_STRIDE + MAX_PORTS,
  mast: 62 + MAX_CARGO * CARGO_STRIDE + MAX_PORTS, // dock array tracking yaw
  align: 63 + MAX_CARGO * CARGO_STRIDE + MAX_PORTS, // dock coupler engage progress 0..1
  depthRange: 64 + MAX_CARGO * CARGO_STRIDE + MAX_PORTS,
  proximity: 65 + MAX_CARGO * CARGO_STRIDE + MAX_PORTS, // left, right, rear
  cameraOn: 68 + MAX_CARGO * CARGO_STRIDE + MAX_PORTS,
} as const;
export const FRAME_LEN = F.cameraOn + 1;

/** Fields that are angles (interpolated the short way round). */
const ANGLES: number[] = [];
for (let i = 0; i < 6; i++) ANGLES.push(F.spin + i);
ANGLES.push(F.mast);
for (let k = 0; k < MAX_CARGO; k++) ANGLES.push(F.cargo + k * CARGO_STRIDE + 3);
const IS_ANGLE = new Uint8Array(FRAME_LEN);
for (const i of ANGLES) IS_ANGLE[i] = 1;
/** Fields copied from the newer frame, never blended (codes, counts, flags). */
const DISCRETE = new Uint8Array(FRAME_LEN);
for (const i of [F.seq, F.tick, F.arm, F.arm + 1, F.arm + 2, F.nCargo, F.estop, F.night, F.docked, F.cameraOn, F.depthRange, F.proximity, F.proximity + 1, F.proximity + 2]) DISCRETE[i] = 1;
for (let k = 0; k < MAX_CARGO; k++) DISCRETE[F.cargo + k * CARGO_STRIDE + 4] = 1;
for (let k = 0; k < MAX_PORTS; k++) DISCRETE[F.port + k] = 1;
for (let i = F.x; i <= F.z; i++) DISCRETE[i] = 0;

const PHASE_CODE: Record<string, number> = Object.fromEntries(CARGO_PHASES.map((p, i) => [p, i]));

const CP = { x: 0, y: 0, z: 0, yaw: 0 };

/** Writes the sim's render state into `out` (allocation free). */
export function packFrame(sim: Sim, out: Float64Array, armPhases: readonly string[]): void {
  const p = sim.phys.pose, rv = sim.phys.rover, lk = rv.link, sys = sim.sys;
  out[F.seq] = out[F.seq]! + 1; out[F.t] = sim.t; out[F.tick] = sim.tick;
  out[F.x] = p.x; out[F.y] = p.y; out[F.z] = p.z; out[F.qx] = p.qx; out[F.qy] = p.qy; out[F.qz] = p.qz; out[F.qw] = p.qw;
  out[F.speed] = p.speed; out[F.tip] = p.tip;
  for (let i = 0; i < 12; i++) out[F.wheel + i] = lk.pos[i]!;
  for (let i = 0; i < 6; i++) { out[F.spin + i] = rv.spin[i]!; out[F.load + i] = rv.W[i]!; out[F.slip + i] = rv.slip[i]!; }
  for (let i = 0; i < 4; i++) out[F.piv + i] = lk.piv[i]!;
  out[F.rho] = lk.rho; out[F.bL] = lk.bL; out[F.bR] = lk.bR;
  out[F.lift] = sim.phys.lift.s;
  const sun = sys.sun.s;
  out[F.sun] = sun.dx; out[F.sun + 1] = sun.dy; out[F.sun + 2] = sun.dz; out[F.sun + 3] = sun.frac;
  out[F.arm] = armPhases.indexOf(sys.arm.phase); out[F.arm + 1] = sys.arm.cargo; out[F.arm + 2] = sys.arm.busy() ? 1 : 0;
  const cg = sim.phys.cargo, n = Math.min(cg.length, MAX_CARGO);
  out[F.nCargo] = n;
  for (let k = 0; k < n; k++) {
    const c = cg[k]!, o = F.cargo + k * CARGO_STRIDE;
    sim.phys.cargoPose(k, CP); // a carried module moves with the rover; its stored pose is only the pickup spot
    out[o] = CP.x; out[o + 1] = CP.y; out[o + 2] = CP.z; out[o + 3] = CP.yaw; out[o + 4] = PHASE_CODE[c.phase] ?? 0;
  }
  const ps = sys.ports;
  for (let k = 0; k < MAX_PORTS; k++) out[F.port + k] = k < ps.n ? ps.state[k]! : 0;
  out[F.estop] = rv.estopped ? 1 : 0;
  out[F.night] = sun.day ? 0 : 1;
  out[F.docked] = sys.dock.coupled ? 1 : 0;
  out[F.mast] = sun.az;
  out[F.align] = sys.dock.align;
  const awake = !sys.input.sleep && !sys.power.survival && !sys.health.fx.busDown;
  out[F.cameraOn] = awake && sys.input.cameraOn && sys.health.fx.camOk ? 1 : 0;
  out[F.depthRange] = out[F.cameraOn] ? sim.exec.hazards.range : 0;
  for (let i = 0; i < 3; i++) out[F.proximity + i] = awake ? sim.exec.hazards.proximity[i]! : -1;
}

const wrap = (a: number): number => a - 2 * Math.PI * Math.floor((a + Math.PI) / (2 * Math.PI));

/** out = a + (b - a) * s, angles the short way, the quaternion normalised-lerped; discrete fields from b. */
export function lerpFrame(a: Float64Array, b: Float64Array, s: number, out: Float64Array): void {
  for (let i = 0; i < FRAME_LEN; i++) {
    const va = a[i]!, vb = b[i]!;
    if (DISCRETE[i]) out[i] = vb;
    else if (IS_ANGLE[i]) out[i] = va + wrap(vb - va) * s;
    else out[i] = va + (vb - va) * s;
  }
  // quaternion: shortest arc, then normalise
  let bx = b[F.qx]!, by = b[F.qy]!, bz = b[F.qz]!, bw = b[F.qw]!;
  const ax = a[F.qx]!, ay = a[F.qy]!, az = a[F.qz]!, aw = a[F.qw]!;
  if (ax * bx + ay * by + az * bz + aw * bw < 0) { bx = -bx; by = -by; bz = -bz; bw = -bw; }
  const qx = ax + (bx - ax) * s, qy = ay + (by - ay) * s, qz = az + (bz - az) * s, qw = aw + (bw - aw) * s;
  const m = 1 / (Math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) || 1);
  out[F.qx] = qx * m; out[F.qy] = qy * m; out[F.qz] = qz * m; out[F.qw] = qw * m;
  // a cargo that changed phase (picked up, berthed) jumps rather than sliding through the ground
  for (let k = 0; k < MAX_CARGO; k++) {
    const o = F.cargo + k * CARGO_STRIDE;
    if (a[o + 4] !== b[o + 4]) for (let j = 0; j < 4; j++) out[o + j] = b[o + j]!;
  }
}

// ---- SharedArrayBuffer double buffer under a seqlock ----
// header (Int32): [0] latest slot, [1] slot 0 sequence, [2] slot 1 sequence, [3] publish count

export const HEADER_INTS = 4;
export const sabBytes = (): number => HEADER_INTS * 4 + 2 * FRAME_LEN * 8;

export class FrameWriter {
  private readonly h: Int32Array; private readonly slots: [Float64Array, Float64Array];
  constructor(sab: SharedArrayBuffer) {
    this.h = new Int32Array(sab, 0, HEADER_INTS);
    this.slots = [new Float64Array(sab, HEADER_INTS * 4, FRAME_LEN), new Float64Array(sab, HEADER_INTS * 4 + FRAME_LEN * 8, FRAME_LEN)];
  }
  publish(src: Float64Array): void {
    const s = 1 - Atomics.load(this.h, 0);
    Atomics.add(this.h, 1 + s, 1); // odd: writing
    this.slots[s].set(src);
    Atomics.add(this.h, 1 + s, 1); // even: done
    Atomics.store(this.h, 0, s);
    Atomics.add(this.h, 3, 1);
  }
}

export class FrameReader {
  private readonly h: Int32Array; private readonly slots: [Float64Array, Float64Array];
  private last = 0; // publish count already consumed (0: nothing published yet)
  constructor(sab: SharedArrayBuffer) {
    this.h = new Int32Array(sab, 0, HEADER_INTS);
    this.slots = [new Float64Array(sab, HEADER_INTS * 4, FRAME_LEN), new Float64Array(sab, HEADER_INTS * 4 + FRAME_LEN * 8, FRAME_LEN)];
  }
  /** Copies a new frame into `out` if one was published since the last call; returns whether it did. */
  read(out: Float64Array): boolean {
    const count = Atomics.load(this.h, 3);
    if (count === this.last) return false;
    for (let tries = 0; tries < 4; tries++) {
      const s = Atomics.load(this.h, 0), q1 = Atomics.load(this.h, 1 + s);
      if (q1 & 1) continue;
      out.set(this.slots[s as 0 | 1]);
      if (Atomics.load(this.h, 1 + s) === q1) { this.last = count; return true; }
    }
    return false;
  }
}

/**
 * Keeps the two newest frames and blends between them by arrival time, so the picture moves smoothly whatever the
 * sim's publishing cadence. Renders about one publish interval behind the sim.
 */
export class FrameInterp {
  readonly prev = new Float64Array(FRAME_LEN); readonly cur = new Float64Array(FRAME_LEN); readonly out = new Float64Array(FRAME_LEN);
  private tPrev = 0; private tCur = 0; private n = 0;
  readonly incoming = new Float64Array(FRAME_LEN);
  /** Call when `incoming` holds a newly arrived frame. `now` in ms. */
  push(now: number): void {
    this.prev.set(this.n ? this.cur : this.incoming);
    this.cur.set(this.incoming);
    this.tPrev = this.n ? this.tCur : now - 16; this.tCur = now; this.n++;
    // a jump in sim time (restart, restore) is not blended
    if (this.cur[F.t]! < this.prev[F.t]! || this.cur[F.t]! - this.prev[F.t]! > 30) this.prev.set(this.cur);
  }
  get ready(): boolean { return this.n > 0; }
  /** Blended frame for wall time `now` (ms). */
  sample(now: number): Float64Array {
    const span = Math.max(1, this.tCur - this.tPrev);
    const s = Math.min(1, Math.max(0, (now - this.tCur) / span));
    lerpFrame(this.prev, this.cur, s, this.out);
    return this.out;
  }
}
