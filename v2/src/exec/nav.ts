// Navigation: the rover's hazard map, the A* planner, pure pursuit on paths and lines, the skid-steer mixer, the speed
// governor and the fiducial target filter. Everything here works in the onboard estimate frame: hazards, targets and
// paths are stored where the rover believes they are, so estimate drift moves them together and only the relative
// measurements (camera landmarks, fiducials) correct it.
import { clamp, wrapPi } from '../core/vec.ts';
import type { Rng } from '../core/rng.ts';
import { CARGO_TYPES } from '../params/cargo.ts';
import { MI } from '../params/mission.ts';
import { BEAMS, inLens, NOSE } from '../systems/optics.ts';
import { SN } from '../params/sensors.ts';
import { D, G } from '../params/vehicle.ts';
import { W } from '../params/world.ts';
import type { DriveCmd } from '../physics/rover.ts';
import type { Ground, Site, XZ } from '../physics/terrain.ts';

export const HAZ_CAP = 2048;

/** World (truth) <-> estimate frame transform from the true pose and the onboard estimate of it. */
export class Frame {
  tx = 0; tz = 0; tyaw = 0; ex = 0; ez = 0; eyaw = 0;
  set(tx: number, tz: number, tyaw: number, ex: number, ez: number, eyaw: number): void {
    this.tx = tx; this.tz = tz; this.tyaw = tyaw; this.ex = ex; this.ez = ez; this.eyaw = eyaw;
  }
  /** truth -> estimate */
  toEst(x: number, z: number, out: XZ): XZ {
    const d = this.eyaw - this.tyaw, c = Math.cos(d), s = Math.sin(d);
    const dx = x - this.tx, dz = z - this.tz;
    // rotation by +d about +Y in the XZ plane (yaw positive turns +x toward -z)
    out.x = this.ex + dx * c + dz * s; out.z = this.ez - dx * s + dz * c;
    return out;
  }
  yawToEst(yaw: number): number { return wrapPi(yaw + this.eyaw - this.tyaw); }
}

/** Obstacle footprints the planner and line approaches keep clear of, in the estimate frame. */
export interface Box { x: number; z: number; yaw: number; hl: number; hw: number }

/** 'nothing there' distance (finite so snapshots stay JSON-safe) */
const NONE = 1e9;

export class HazardMap {
  readonly h = new Float64Array(HAZ_CAP * 3); n = 0; private next = 0;
  readonly cell = MI.plannerCell; readonly cells: number; readonly half: number;
  readonly seen: Uint8Array;
  private readonly buf = new Float64Array(4 * 512);
  private readonly p: XZ = { x: 0, z: 0 };
  /** hazards added since the last planner check */
  fresh = 0;
  /** distance ahead (m) of the nearest rock in the wheel corridor that is too small to avoid but too big to hit fast */
  rough = NONE;

  constructor(half = (W.n - 1) * W.spacing / 2) {
    this.half = half; this.cells = Math.ceil((2 * half) / this.cell);
    this.seen = new Uint8Array(this.cells * this.cells);
  }

  add(x: number, z: number, r: number): void {
    for (let i = 0; i < this.n; i++) {
      const o = 3 * i, dx = this.h[o]! - x, dz = this.h[o + 2]! - z;
      if (dx * dx + dz * dz < 0.25) return; // already known
    }
    const o = 3 * this.next;
    this.h[o] = x; this.h[o + 1] = r; this.h[o + 2] = z;
    this.next = (this.next + 1) % HAZ_CAP; this.n = Math.min(HAZ_CAP, this.n + 1); this.fresh++;
  }

  /** Last first-return distances from the three active proximity sensors. */
  readonly proximity = new Float64Array(BEAMS.length).fill(NONE);
  range = 0;
  private cp = 1; private sp = 0; private cr = 1; private sr = 0;

  private visible(a: number, y: number, l: number, night: boolean): boolean {
    const up = this.cp * y - this.sp * a;
    return inLens(this.cp * a + this.sp * y, this.cr * up + this.sr * l,
      this.cr * l - this.sr * up, this.range, night);
  }

  /** A terrain crest or a nearer boulder can hide the observed point. */
  private clearRay(g: Ground, x: number, y: number, z: number, dx: number, dy: number, dz: number): boolean {
    const steps = Math.ceil(Math.hypot(dx, dz)); // sample at most 1 m apart
    for (let i = 1; i < steps; i++) {
      const t = i / steps, px = x + dx * t, pz = z + dz * t, py = y + dy * t;
      if (g.heightAt(px, pz) > py || g.rockTop(px, pz) > py) return false;
    }
    return true;
  }

  /** Only mark cells whose centres project into the lens. Never turn a
   * proximity return into a claim that the surrounding ground was surveyed. */
  private markSeen(g: Ground, f: Frame, y: number, night: boolean): void {
    const cell = this.cell, r = Math.ceil((this.range + NOSE) / cell);
    const cx = Math.floor((f.ex + this.half) / cell), cz = Math.floor((f.ez + this.half) / cell);
    const ce = Math.cos(f.eyaw), se = Math.sin(f.eyaw), c = Math.cos(f.tyaw), s = Math.sin(f.tyaw);
    for (let j = Math.max(0, cz - r); j <= Math.min(this.cells - 1, cz + r); j++) {
      for (let i = Math.max(0, cx - r); i <= Math.min(this.cells - 1, cx + r); i++) {
        const index = j * this.cells + i;
        if (this.seen[index]) continue;
        const dx = (i + 0.5) * cell - this.half - f.ex, dz = (j + 0.5) * cell - this.half - f.ez;
        const a = dx * ce - dz * se, l = dx * se + dz * ce;
        if (a <= NOSE || (a - NOSE) ** 2 + l * l > this.range ** 2) continue;
        const x = f.tx + a * c + l * s, z = f.tz - a * s + l * c;
        const h = g.heightAt(x, z);
        if (this.visible(a, h - y, l, night) && this.clearRay(g, f.tx + NOSE * c, y + SN.camHeight,
          f.tz - NOSE * s, x - f.tx - NOSE * c, h - y - SN.camHeight, z - f.tz + NOSE * s)) this.seen[index] = 1;
      }
    }
  }

  isSeen(x: number, z: number): boolean {
    const a = Math.floor((x + this.half) / this.cell), b = Math.floor((z + this.half) / this.cell);
    return a >= 0 && b >= 0 && a < this.cells && b < this.cells && this.seen[b * this.cells + a] === 1;
  }

  scan(g: Ground, f: Frame, rangeScale: number, night = false, powered = true,
    y = g.heightAt(f.tx, f.tz), pitch = 0, roll = 0): void {
    this.rough = NONE; this.proximity.fill(NONE);
    this.range = powered ? Math.min(SN.hazCamRange * Math.max(0, rangeScale), night ? SN.nightRange : MI.hazardRange) : 0;
    if (!powered) return;
    this.cp = Math.cos(pitch); this.sp = Math.sin(pitch); this.cr = Math.cos(roll); this.sr = Math.sin(roll);
    const c = Math.cos(f.tyaw), s = Math.sin(f.tyaw), b = this.buf;
    const count = g.rocksNear(f.tx, f.tz, Math.max(this.range + NOSE, SN.tofRange + G.bodyLength), b);
    for (let i = 0; i < count; i++) {
      const o = 4 * i, x = b[o]!, h = b[o + 1]!, z = b[o + 2]!, r = b[o + 3]!;
      const dx = x - f.tx, dz = z - f.tz, a = dx * c - dz * s, l = dx * s + dz * c;
      // Rotate the sphere into chassis coordinates. The closest point in
      // the beam is on the centre ray to the sphere or on the cone edge.
      const up = this.cp * (h - y) - this.sp * a;
      const forward = this.cp * a + this.sp * (h - y), right = this.cr * l - this.sr * up;
      const vertical = this.cr * up + this.sr * l - SN.tofHeight;
      for (let j = 0; j < BEAMS.length; j++) {
        const m = BEAMS[j]!, ax = forward - m.x, az = right - m.z, d = ax * m.dx + az * m.dz;
        if (d <= 0 || d > SN.tofRange + r) continue;
        const off = Math.hypot(ax * m.dz - az * m.dx, vertical);
        const angle = Math.min(SN.tofHalfAngle, Math.atan2(off, d));
        const ca = Math.cos(angle), sa = Math.sin(angle), miss = Math.max(0, off * ca - d * sa);
        if (miss > r) continue;
        const distance = Math.max(0, d * ca + off * sa - Math.sqrt(r * r - miss * miss));
        if (distance <= SN.tofRange && distance < this.proximity[j]!) this.proximity[j] = distance;
      }
      if (!this.visible(a, h + r - y, l, night)) continue;
      const proud = h + r - g.heightAt(x, z);
      if (proud <= MI.roughProud || !this.clearRay(g, f.tx + NOSE * c, y + SN.camHeight, f.tz - NOSE * s,
        dx - NOSE * c, h + r - y - SN.camHeight, dz + NOSE * s)) continue;
      if (Math.abs(l) < G.halfTrack + 1 + r) this.rough = Math.min(this.rough, Math.max(0, a - r));
      if (proud > D.climbMax) {
        f.toEst(x, z, this.p);
        this.add(this.p.x, this.p.z, r);
      }
    }
    // A rangefinder returns distance only. Mark the surface in the
    // estimated frame with the uncertainty of the beam, never the true
    // centre, size or climbability of an object outside the camera view.
    const ce = Math.cos(f.eyaw), se = Math.sin(f.eyaw);
    for (let j = 0; j < BEAMS.length; j++) {
      const m = BEAMS[j]!, d = this.proximity[j]!;
      if (d > SN.tofRange) continue;
      const a = m.x + d * m.dx, l = m.z + d * m.dz;
      this.add(f.ex + ce * a + se * l, f.ez - se * a + ce * l, Math.max(MI.roughProud, d * Math.tan(SN.tofHalfAngle)));
    }
    if (this.range > 0) this.markSeen(g, f, y, night);
  }

  clear(): void { this.n = 0; this.next = 0; this.fresh = 0; this.rough = NONE; this.range = 0; this.proximity.fill(NONE); this.seen.fill(0); }

  snapshot(): number[] { return [this.n, this.next, this.fresh, this.rough, ...this.h.subarray(0, 3 * this.n), this.range, ...this.proximity]; }
  restore(a: readonly number[], seen?: Uint8Array): void {
    this.n = a[0]!; this.next = a[1]!; this.fresh = a[2]!; this.rough = a[3]!;
    for (let i = 0; i < 3 * this.n; i++) this.h[i] = a[4 + i]!;
    this.range = a[4 + 3 * this.n] ?? 0;
    for (let i = 0; i < this.proximity.length; i++) this.proximity[i] = a[5 + 3 * this.n + i] ?? NONE;
    if (seen) this.seen.set(seen);
  }
}

/** Binary min-heap of (cost, id) for A*. */
class Heap {
  private c = new Float64Array(1024); private id = new Int32Array(1024); n = 0;
  push(cost: number, id: number): void {
    if (this.n === this.c.length) {
      const c = new Float64Array(this.n * 2); c.set(this.c); this.c = c;
      const d = new Int32Array(this.n * 2); d.set(this.id); this.id = d;
    }
    let i = this.n++;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (this.c[p]! <= cost) break;
      this.c[i] = this.c[p]!; this.id[i] = this.id[p]!; i = p;
    }
    this.c[i] = cost; this.id[i] = id;
  }
  pop(): number {
    const top = this.id[0]!, cost = this.c[--this.n]!, id = this.id[this.n]!;
    let i = 0;
    for (;;) {
      let m = 2 * i + 1;
      if (m >= this.n) break;
      if (m + 1 < this.n && this.c[m + 1]! < this.c[m]!) m++;
      if (this.c[m]! >= cost) break;
      this.c[i] = this.c[m]!; this.id[i] = this.id[m]!; i = m;
    }
    this.c[i] = cost; this.id[i] = id;
    return top;
  }
}

export interface PlanInput {
  sx: number; sz: number; gx: number; gz: number;
  loaded: boolean;
  hazards: HazardMap;
  boxes: readonly Box[];
  /** slope of the ground at a point (rad), in the estimate frame; null = flat */
  slope: ((x: number, z: number) => number) | null;
  /** optional straight lead-in: arrive at the goal driving along (ux, uz) after a straight run of `len` m (a berthing axis) */
  lead?: { ux: number; uz: number; len: number } | null;
}

export interface PlanResult { ok: boolean; path: number[]; reason: string; cost: number }

const SQ2 = Math.SQRT2;

/**
 * 8-connected A* on a cost grid around the start and goal, then string-pulled to a sparse waypoint list. With a lead-in
 * the search goes to the start of the straight run, approached from outside a lane over the run, so the rover turns onto
 * the axis there and arrives at the goal lined up; from inside that lane, or when no such route exists, it goes direct.
 */
export function planPath(p: PlanInput): PlanResult {
  const ld = p.lead;
  if (ld) {
    const qx = p.gx - ld.ux * ld.len, qz = p.gz - ld.uz * ld.len;
    const al = (p.sx - qx) * ld.ux + (p.sz - qz) * ld.uz, lt = Math.abs((p.sz - qz) * ld.ux - (p.sx - qx) * ld.uz);
    if (!(al > 0 && al < ld.len + 2 * MI.plannerCell && lt < MI.leadLane)) {
      const r = planCore(p, ld);
      if (r.ok) return r;
    }
  }
  return planCore(p, null);
}

function planCore(p: PlanInput, lead: { ux: number; uz: number; len: number } | null): PlanResult {
  const c = MI.plannerCell, m = MI.plannerMargin, infl = p.loaded ? MI.inflateLoaded : MI.inflateEmpty;
  const gx = lead ? p.gx - lead.ux * lead.len : p.gx, gz = lead ? p.gz - lead.uz * lead.len : p.gz;
  const half = p.hazards.half - 10;
  const x0 = clamp(Math.min(p.sx, gx, p.gx) - m, -half, half), x1 = clamp(Math.max(p.sx, gx, p.gx) + m, -half, half);
  const z0 = clamp(Math.min(p.sz, gz, p.gz) - m, -half, half), z1 = clamp(Math.max(p.sz, gz, p.gz) + m, -half, half);
  const nx = Math.max(2, Math.ceil((x1 - x0) / c) + 1), nz = Math.max(2, Math.ceil((z1 - z0) / c) + 1), N = nx * nz;
  const cost = new Float32Array(N); // 0 = blocked, else cell cost multiplier
  const maxS = p.loaded ? MI.maxSlopeLoaded : MI.maxSlope;
  for (let j = 0; j < nz; j++) for (let i = 0; i < nx; i++) {
    const x = x0 + i * c, z = z0 + j * c;
    let k = 1;
    if (p.slope) {
      const s = p.slope(x, z);
      if (s > maxS) { cost[j * nx + i] = 0; continue; }
      k += MI.slopeCost * (s / maxS) ** 2;
    }
    if (!p.hazards.isSeen(x, z)) k += MI.unknownCost;
    cost[j * nx + i] = k;
  }
  // hard inflation blocks; a soft band beyond it adds cost falling to zero, so routes keep clear of rocks and
  // structures and prefer open ground to a rock field
  const band = MI.clearBand, cc = MI.clearCost;
  const block = (cx: number, cz: number, r: number): void => {
    const rr = r + infl, ro = rr + band, a0 = Math.max(0, Math.floor((cx - ro - x0) / c)), a1 = Math.min(nx - 1, Math.ceil((cx + ro - x0) / c));
    const b0 = Math.max(0, Math.floor((cz - ro - z0) / c)), b1 = Math.min(nz - 1, Math.ceil((cz + ro - z0) / c));
    for (let j = b0; j <= b1; j++) for (let i = a0; i <= a1; i++) {
      const dx = x0 + i * c - cx, dz = z0 + j * c - cz, d2 = dx * dx + dz * dz, id = j * nx + i;
      if (d2 <= rr * rr) cost[id] = 0;
      else if (d2 < ro * ro && cost[id]! > 0) { const u = 1 - (Math.sqrt(d2) - rr) / band; cost[id] = cost[id]! + cc * u * u; }
    }
  };
  const H = p.hazards.h;
  for (let k = 0; k < p.hazards.n; k++) block(H[3 * k]!, H[3 * k + 2]!, H[3 * k + 1]!);
  for (const b of p.boxes) {
    const ux = Math.cos(b.yaw), uz = -Math.sin(b.yaw), hl = b.hl + infl, hw = b.hw + infl, R = Math.hypot(hl, hw) + band;
    const a0 = Math.max(0, Math.floor((b.x - R - x0) / c)), a1 = Math.min(nx - 1, Math.ceil((b.x + R - x0) / c));
    const b0 = Math.max(0, Math.floor((b.z - R - z0) / c)), b1 = Math.min(nz - 1, Math.ceil((b.z + R - z0) / c));
    for (let j = b0; j <= b1; j++) for (let i = a0; i <= a1; i++) {
      const dx = x0 + i * c - b.x, dz = z0 + j * c - b.z, id = j * nx + i;
      const qa = Math.abs(dx * ux + dz * uz) - hl, qb = Math.abs(-dx * uz + dz * ux) - hw;
      if (qa <= 0 && qb <= 0) { cost[id] = 0; continue; }
      const d = Math.hypot(Math.max(qa, 0), Math.max(qb, 0));
      if (d < band && cost[id]! > 0) { const u = 1 - d / band; cost[id] = cost[id]! + cc * u * u; }
    }
  }
  // lead-in lane: closed to the search (not an obstacle), so the route reaches the run's start from outside it
  let lane: Uint8Array | null = null;
  if (lead) {
    lane = new Uint8Array(N);
    for (let j = 0; j < nz; j++) for (let i = 0; i < nx; i++) {
      const dx = x0 + i * c - gx, dz = z0 + j * c - gz, al = dx * lead.ux + dz * lead.uz;
      if (al > 0.75 * c && al < lead.len + 2 * c && Math.abs(dz * lead.ux - dx * lead.uz) < MI.leadLane) lane[j * nx + i] = 1;
    }
  }
  const shut = (id: number): boolean => cost[id] === 0 || (lane !== null && lane[id] === 1);
  const cell = (x: number, z: number): number => clamp(Math.round((z - z0) / c), 0, nz - 1) * nx + clamp(Math.round((x - x0) / c), 0, nx - 1);
  const s = cell(p.sx, p.sz), g = cell(gx, gz);
  // the rover's own cell and the goal are always enterable (it is standing there / was asked to go there)
  for (const id of [s, g]) {
    const i0 = id % nx, j0 = (id / nx) | 0;
    for (let j = Math.max(0, j0 - 1); j <= Math.min(nz - 1, j0 + 1); j++) for (let i = Math.max(0, i0 - 1); i <= Math.min(nx - 1, i0 + 1); i++) {
      if (cost[j * nx + i] === 0) cost[j * nx + i] = 1;
    }
  }
  const gS = new Float32Array(N).fill(Infinity), from = new Int32Array(N).fill(-1), closed = new Uint8Array(N);
  const gi = g % nx, gj = (g / nx) | 0;
  const hfun = (id: number): number => {
    const dx = Math.abs((id % nx) - gi), dz = Math.abs(((id / nx) | 0) - gj);
    return (Math.max(dx, dz) + (SQ2 - 1) * Math.min(dx, dz)) * c;
  };
  const heap = new Heap();
  gS[s] = 0; heap.push(hfun(s), s);
  let found = false;
  while (heap.n > 0) {
    const u = heap.pop();
    if (closed[u]) continue;
    closed[u] = 1;
    if (u === g) { found = true; break; }
    const ui = u % nx, uj = (u / nx) | 0, cu = cost[u]!;
    for (let dj = -1; dj <= 1; dj++) for (let di = -1; di <= 1; di++) {
      if (!di && !dj) continue;
      const i = ui + di, j = uj + dj;
      if (i < 0 || j < 0 || i >= nx || j >= nz) continue;
      const v = j * nx + i, cv = cost[v]!;
      if (cv === 0 || closed[v] || (lane !== null && lane[v] === 1)) continue;
      if (di && dj && (shut(uj * nx + i) || shut(j * nx + ui))) continue; // no corner cutting
      const ng = gS[u]! + (di && dj ? SQ2 : 1) * c * 0.5 * (cu + cv);
      if (ng < gS[v]!) { gS[v] = ng; from[v] = u; heap.push(ng + hfun(v), v); }
    }
  }
  if (!found) return { ok: false, path: [], reason: 'no path: the goal is enclosed by hazards, slopes or structures', cost: Infinity };
  const cells: number[] = [];
  for (let u = g; u >= 0; u = from[u]!) cells.push(u);
  cells.reverse();
  // string pulling: keep a waypoint only where the straight line to the next kept one would cross a blocked cell
  const free = (a: number, b: number): boolean => {
    const ai = a % nx, aj = (a / nx) | 0, bi = b % nx, bj = (b / nx) | 0;
    const steps = Math.max(Math.abs(bi - ai), Math.abs(bj - aj)) * 2;
    for (let k = 1; k < steps; k++) {
      const i = Math.round(ai + ((bi - ai) * k) / steps), j = Math.round(aj + ((bj - aj) * k) / steps);
      if (shut(j * nx + i) || cost[j * nx + i]! > 1.5 * Math.min(cost[a]!, cost[b]!) + 0.5) return false;
    }
    return true;
  };
  const path: number[] = [p.sx, p.sz];
  let a = 0;
  while (a < cells.length - 1) {
    let b = cells.length - 1;
    while (b > a + 1 && !free(cells[a]!, cells[b]!)) b--;
    if (b < cells.length - 1) path.push(x0 + (cells[b]! % nx) * c, z0 + ((cells[b]! / nx) | 0) * c);
    a = b;
  }
  path.push(gx, gz);
  // round the corners with arcs the rover can drive (turn radius), shrunk where an arc would leave free ground
  const ok = (x: number, z: number): boolean => cost[cell(x, z)] !== 0 && clearance(x, z, infl, p.hazards, p.boxes) >= 0;
  const R = p.loaded ? MI.turnRadiusLoaded : MI.minTurnRadius;
  if (!lead) return { ok: true, path: filletPath(path, R, ok), reason: '', cost: gS[g]! };
  // the straight run itself must be clear (a rock on the axis): else the caller plans direct
  for (let d = 0; d <= lead.len; d += 0.5 * c) {
    if (!ok(gx + lead.ux * d, gz + lead.uz * d)) return { ok: false, path: [], reason: 'lead-in blocked', cost: Infinity };
  }
  // lead-in: the turn onto the axis may use two thirds of the run; the last third stays straight
  path.push(p.gx - lead.ux * lead.len / 3, p.gz - lead.uz * lead.len / 3);
  const out = filletPath(dropStraight(path), R, ok);
  out.push(p.gx, p.gz);
  return { ok: true, path: out, reason: '', cost: gS[g]! + lead.len };
}

/** Drops interior waypoints where the polyline runs straight on (under 2 deg), so a corner's arc gets the whole leg. */
function dropStraight(path: readonly number[]): number[] {
  const n = path.length / 2, out = [path[0]!, path[1]!];
  for (let k = 1; k < n - 1; k++) {
    const ax = out[out.length - 2]!, az = out[out.length - 1]!, bx = path[2 * k]!, bz = path[2 * k + 1]!, cx = path[2 * k + 2]!, cz = path[2 * k + 3]!;
    const ux = bx - ax, uz = bz - az, vx = cx - bx, vz = cz - bz;
    if (ux * vx + uz * vz > 0 && Math.abs(ux * vz - uz * vx) < 0.035 * Math.hypot(ux, uz) * Math.hypot(vx, vz)) continue;
    out.push(bx, bz);
  }
  out.push(path[2 * n - 2]!, path[2 * n - 1]!);
  return out;
}

/** Distance (m) from a point to the nearest hazard or structure grown by `infl`; negative inside one. */
export function clearance(x: number, z: number, infl: number, hz: HazardMap, boxes: readonly Box[]): number {
  let d = Infinity;
  const H = hz.h;
  for (let k = 0; k < hz.n; k++) {
    const dx = H[3 * k]! - x, dz = H[3 * k + 2]! - z, e = Math.sqrt(dx * dx + dz * dz) - H[3 * k + 1]! - infl;
    if (e < d) d = e;
  }
  for (const b of boxes) {
    const ux = Math.cos(b.yaw), uz = -Math.sin(b.yaw), dx = x - b.x, dz = z - b.z;
    const qa = Math.abs(dx * ux + dz * uz) - b.hl - infl, qb = Math.abs(-dx * uz + dz * ux) - b.hw - infl;
    const e = Math.hypot(Math.max(qa, 0), Math.max(qb, 0)) + Math.min(Math.max(qa, qb), 0);
    if (e < d) d = e;
  }
  return d;
}

/**
 * Rounds each corner of a polyline (x, z pairs) with a circular arc of radius up to R tangent to both legs. The arc is
 * shrunk to fit the legs (half of a shared leg each) and halved until every sample passes `ok`; a corner with no clear
 * arc stays sharp. A skid-steer rover can pivot, but on regolith a pivot stalls and a pure-pursuit cut across a sharp
 * corner leaves the planned clearance; a driven arc keeps both.
 */
export function filletPath(path: readonly number[], R: number, ok: (x: number, z: number) => boolean): number[] {
  const n = path.length / 2;
  if (n < 3) return path.slice();
  const out: number[] = [path[0]!, path[1]!];
  let px = path[0]!, pz = path[1]!;
  const arc: number[] = [];
  for (let k = 1; k < n - 1; k++) {
    const bx = path[2 * k]!, bz = path[2 * k + 1]!, cx = path[2 * k + 2]!, cz = path[2 * k + 3]!;
    const L1 = Math.hypot(bx - px, bz - pz), L2 = Math.hypot(cx - bx, cz - bz);
    if (L1 < 1e-6 || L2 < 1e-6) continue;
    const u1x = (bx - px) / L1, u1z = (bz - pz) / L1, u2x = (cx - bx) / L2, u2z = (cz - bz) / L2;
    const th = Math.acos(clamp(u1x * u2x + u1z * u2z, -1, 1));
    let done = false;
    if (th > 0.035) {
      const tanH = Math.tan(th / 2), room = Math.min(L1, k === n - 2 ? L2 : L2 / 2), sg = u1x * u2z - u1z * u2x > 0 ? 1 : -1;
      // centre on the inside of the turn
      let nX = -u1z, nZ = u1x;
      if (nX * u2x + nZ * u2z < 0) { nX = -nX; nZ = -nZ; }
      const m = Math.max(2, Math.ceil(th / (8 * Math.PI / 180)));
      for (let r = Math.min(R, room / tanH); r >= 1 && !done; r *= 0.5) {
        const t = r * tanH, t1x = bx - u1x * t, t1z = bz - u1z * t, ox = t1x + nX * r, oz = t1z + nZ * r;
        const vx = t1x - ox, vz = t1z - oz;
        arc.length = 0;
        let clear = true;
        for (let j = 0; j <= m && clear; j++) {
          const a = (sg * th * j) / m, ca = Math.cos(a), sa = Math.sin(a);
          const x = ox + vx * ca - vz * sa, z = oz + vx * sa + vz * ca;
          if (!ok(x, z)) clear = false; else arc.push(x, z);
        }
        if (clear) { out.push(...arc); done = true; }
      }
    }
    if (!done) out.push(bx, bz);
    px = out[out.length - 2]!; pz = out[out.length - 1]!;
  }
  out.push(path[2 * n - 2]!, path[2 * n - 1]!);
  return out;
}

/**
 * Obstacle guard, the reactive layer under the planner: free distance (m) the front wheels (`reach` ahead of the
 * centre) can still travel along the arc the rover is driving (curvature kappa, + left) before the swept corridor
 * (`half` each side of the centreline) touches a rock in the camera hazard map. Infinity = clear for `range` metres.
 * It catches what the planner cannot: a rock resolved late, or tracking error eating the planned clearance.
 */
export function guardAhead(x: number, z: number, yaw: number, kappa: number, reach: number, half: number, range: number, hz: HazardMap): number {
  const H = hz.h, far = reach + range, step = 0.5;
  let near = 0;
  const idx = guardIdx;
  for (let k = 0; k < hz.n; k++) {
    const dx = H[3 * k]! - x, dz = H[3 * k + 2]! - z, lim = far + half + H[3 * k + 1]!;
    if (dx * dx + dz * dz < lim * lim && near < idx.length) idx[near++] = k;
  }
  const sy = Math.sin(yaw), cy = Math.cos(yaw), k0 = Math.abs(kappa) < 1e-4 ? 0 : kappa;
  for (let s = reach; s <= far; s += step) {
    let px: number, pz: number;
    if (k0 === 0) { px = x + s * cy; pz = z - s * sy; } else {
      const a = yaw + k0 * s;
      px = x + (Math.sin(a) - sy) / k0; pz = z + (Math.cos(a) - cy) / k0;
    }
    for (let q = 0; q < near; q++) {
      const k = idx[q]!, dx = H[3 * k]! - px, dz = H[3 * k + 2]! - pz, rr = H[3 * k + 1]! + half;
      if (dx * dx + dz * dz < rr * rr) return s - reach;
    }
  }
  return Infinity;
}
const guardIdx = new Int32Array(256);

/** Does a hazard sit on the remaining path (within the inflation radius)? */
export function pathBlocked(path: readonly number[], from: number, hz: HazardMap, loaded: boolean): boolean {
  const infl = (loaded ? MI.inflateLoaded : MI.inflateEmpty) * 0.8;
  for (let k = 0; k < hz.n; k++) {
    const hx = hz.h[3 * k]!, hr = hz.h[3 * k + 1]!, hzz = hz.h[3 * k + 2]!;
    for (let i = Math.max(0, from); i + 3 < path.length; i += 2) {
      const ax = path[i]!, az = path[i + 1]!, bx = path[i + 2]!, bz = path[i + 3]!;
      const dx = bx - ax, dz = bz - az, L2 = dx * dx + dz * dz;
      const u = L2 > 0 ? clamp(((hx - ax) * dx + (hzz - az) * dz) / L2, 0, 1) : 0;
      const ex = ax + u * dx - hx, ez = az + u * dz - hzz;
      if (ex * ex + ez * ez < (hr + infl) ** 2) return true;
    }
  }
  return false;
}

/** Point in the rover body frame: forward a, left b. */
export function rel(x: number, z: number, yaw: number, px: number, pz: number, out: { a: number; b: number }): { a: number; b: number } {
  const dx = px - x, dz = pz - z, c = Math.cos(yaw), s = Math.sin(yaw);
  out.a = dx * c - dz * s; out.b = -(dx * s + dz * c);
  return out;
}

/**
 * Pure-pursuit curvature (1/m, + left) to a point at forward a, left b. A point abeam or behind gets the tightest turn
 * toward its side (the caller clamps it to the turn radius): plain pursuit would drive straight on, away from it.
 */
export const pursuit = (a: number, b: number): number =>
  a <= Math.abs(b) * 0.2 ? (b >= 0 ? 1e3 : -1e3) : (2 * b) / Math.max(1e-6, a * a + b * b);

export interface Follow { kappa: number; remain: number; i: number; cte: number }

/**
 * Pure pursuit on a polyline (x, z pairs). `i` is the index of the segment the rover is on; the lookahead point is
 * found along the path from the rover's projection. Returns the curvature, the distance left and the segment.
 */
export function followPath(path: readonly number[], i: number, x: number, z: number, yaw: number, look: number, out: Follow, tmp: { a: number; b: number }): Follow {
  const nSeg = path.length / 2 - 1;
  // advance the segment while the rover has passed its end
  let seg = Math.min(i, nSeg - 1), u = 0, cte = 0;
  for (;;) {
    const ax = path[2 * seg]!, az = path[2 * seg + 1]!, bx = path[2 * seg + 2]!, bz = path[2 * seg + 3]!;
    const dx = bx - ax, dz = bz - az, L2 = dx * dx + dz * dz;
    u = L2 > 0 ? ((x - ax) * dx + (z - az) * dz) / L2 : 1;
    cte = L2 > 0 ? ((x - ax) * dz - (z - az) * dx) / Math.sqrt(L2) : 0;
    if (u < 1 || seg >= nSeg - 1) break;
    seg++;
  }
  u = clamp(u, 0, 1);
  // walk `look` metres from the projection
  let px = 0, pz = 0, left = look, k = seg, t = u, remain = 0;
  for (; k < nSeg; k++, t = 0) {
    const ax = path[2 * k]!, az = path[2 * k + 1]!, bx = path[2 * k + 2]!, bz = path[2 * k + 3]!;
    const L = Math.hypot(bx - ax, bz - az), rest = L * (1 - t);
    if (rest >= left) { const f = t + left / Math.max(L, 1e-9); px = ax + (bx - ax) * f; pz = az + (bz - az) * f; left = 0; break; }
    left -= rest;
  }
  if (left > 0) { px = path[path.length - 2]!; pz = path[path.length - 1]!; }
  for (let q = seg; q < nSeg; q++) {
    const ax = path[2 * q]!, az = path[2 * q + 1]!, bx = path[2 * q + 2]!, bz = path[2 * q + 3]!;
    remain += Math.hypot(bx - ax, bz - az) * (q === seg ? 1 - u : 1);
  }
  rel(x, z, yaw, px, pz, tmp);
  out.kappa = pursuit(tmp.a, tmp.b); out.remain = remain; out.i = seg; out.cte = cte;
  return out;
}

/** Line tracking state: a directed line (origin, unit direction) and the rover's coordinates along it. */
export interface Line { ox: number; oz: number; ux: number; uz: number }

export interface LineErr { s: number; lat: number; dyaw: number; kappa: number }

/**
 * Pure pursuit on a straight line, forward (dir +1) or reversing (dir -1) along it. lat is the rover's offset to the
 * left of the line, dyaw its heading relative to the line direction, s its position along the line.
 */
export function followLine(ln: Line, x: number, z: number, yaw: number, dir: number, look: number, out: LineErr, tmp: { a: number; b: number }): LineErr {
  const dx = x - ln.ox, dz = z - ln.oz;
  out.s = dx * ln.ux + dz * ln.uz;
  // left normal of (ux, uz) is (uz, -ux)
  out.lat = dx * ln.uz - dz * ln.ux;
  const lineYaw = Math.atan2(-ln.uz, ln.ux);
  out.dyaw = wrapPi(yaw - lineYaw);
  const s1 = out.s + dir * look, px = ln.ox + ln.ux * s1, pz = ln.oz + ln.uz * s1;
  const ty = dir >= 0 ? yaw : yaw + Math.PI;
  rel(x, z, ty, px, pz, tmp);
  out.kappa = pursuit(tmp.a, tmp.b);
  return out;
}

/** Yaw-rate loop and skid-steer mixer. */
export class Mixer {
  integ = 0;
  reset(): void { this.integ = 0; }
  /** Wheel setpoints for forward speed v and yaw rate w given the measured gyro rate. */
  mix(v: number, w: number, gyro: number, dt: number, vmax: number, accel: number, out: DriveCmd, kMax = 1 / MI.minTurnRadius): DriveCmd {
    const err = w - gyro;
    // conditional integration (anti-windup): the loaded rover's yaw rate lags the command by seconds, so only trim
    // the small steady error, never the transient
    if (Math.abs(v) > 0.02 && Math.abs(err) < 0.02) this.integ = clamp(this.integ + MI.yawKi * err * dt, -0.05, 0.05);
    else this.integ *= 0.98;
    let wc = w + MI.yawKp * err + this.integ;
    // the yaw loop must not ask for a tighter arc than the rover can drive: a lagging yaw rate would otherwise push the
    // differential toward a pivot, which stalls in the soil
    if (Math.abs(v) > 0.05) { const m = Math.abs(v) * kMax; wc = clamp(wc, -m, m); }
    const dlt = (wc * 2 * G.halfTrack) / MI.yawGain;
    let vL = v - dlt / 2, vR = v + dlt / 2;
    const m = Math.max(Math.abs(vL), Math.abs(vR));
    if (m > vmax && m > 0) { vL *= vmax / m; vR *= vmax / m; }
    out.vL = vL; out.vR = vR; out.accel = accel; out.brake = false; out.estop = false;
    return out;
  }
}

/** Speed governor: the lowest of every limit that applies. */
export function governSpeed(o: { task: number; fxLimit: number; fxFactor: number; loaded: boolean; kappa: number; tip: number; remain: number; decel: number; rough?: number; grip?: number }): number {
  let v = Math.min(o.task, o.fxLimit, D.speedCap, (o.loaded ? D.speedLoaded : D.speedEmpty) * o.fxFactor * (o.grip ?? 1));
  const aLat = o.loaded ? D.accelLatLoaded : D.accelLat;
  if (Math.abs(o.kappa) > 1e-6) v = Math.min(v, Math.sqrt(aLat / Math.abs(o.kappa)));
  // tip-margin factor: full speed above twice the floor, crawl at the floor
  const fl = MI.minTipMargin;
  if (o.tip < 2 * fl) v = Math.min(v, Math.max(0.1, (o.tip - fl) / fl) * v);
  if (Number.isFinite(o.remain)) v = Math.min(v, Math.sqrt(2 * o.decel * Math.max(0, o.remain)));
  // rough ground: slow to roughSpeed before a small rock (in 1/6 g a fast wheel strike throws the rover into the air)
  if (o.rough !== undefined && o.rough < NONE) v = Math.min(v, Math.sqrt(MI.roughSpeed ** 2 + 2 * MI.roughDecel * Math.max(0, o.rough - 2)));
  return Math.max(0, v);
}

/**
 * Fiducial target filter. A target (cargo pad, port collar, dock pad) carries fiducials; the camera measures the true
 * relative pose plus noise growing with range. The filter keeps the target pose in the estimate frame (est pose +
 * measured relative pose), low-passed.
 */
export class TargetFilter {
  x = 0; z = 0; yaw = 0; valid = false; age = Infinity; range = Infinity; seen = 0;
  private next = 0;
  private readonly p: XZ = { x: 0, z: 0 };

  /** Start from the map pose (estimate frame). */
  init(x: number, z: number, yaw: number): void {
    this.x = x; this.z = z; this.yaw = yaw; this.valid = false; this.age = Infinity; this.seen = 0; this.next = 0;
  }

  /** One tick: the true target pose (world) and the frame; measurements at fiducialHz within range when the camera works. */
  step(t: number, dt: number, f: Frame, tx: number, tz: number, tyaw: number, camOk: boolean, scale: number, rng: Rng): void {
    this.age += dt;
    const range = Math.hypot(tx - f.tx, tz - f.tz);
    this.range = range;
    if (t < this.next) return;
    this.next = t + 1 / MI.fiducialHz;
    if (!camOk || range > SN.fiducialRange) return;
    const sig = (SN.fiducialSigma0 + SN.fiducialSigmaPerM * range) * scale;
    f.toEst(tx + sig * rng.normal(), tz + sig * rng.normal(), this.p);
    const my = f.yawToEst(tyaw) + SN.fiducialYawSigma * scale * rng.normal();
    const k = this.seen === 0 ? 1 : Math.min(1, (1 / MI.fiducialHz) / MI.fiducialTau);
    this.x += (this.p.x - this.x) * k; this.z += (this.p.z - this.z) * k;
    this.yaw = wrapPi(this.yaw + wrapPi(my - this.yaw) * k);
    this.valid = true; this.age = 0; this.seen++;
  }

  snapshot(): number[] { return [this.x, this.z, this.yaw, +this.valid, this.age, this.range, this.seen, this.next]; }
  restore(a: readonly number[]): void {
    this.x = a[0]!; this.z = a[1]!; this.yaw = a[2]!; this.valid = !!a[3]; this.age = a[4]!; this.range = a[5]!; this.seen = a[6]!; this.next = a[7]!;
  }
}

const LANDER_HALF = 8; // m, lander leg circle 6.8 m + margin [ASSUMED]

/** Planner obstacles from the surveyed site map and the cargo the rover knows about (map coordinates). */
export function siteBoxes(site: Site, cargo: readonly { type: string; x: number; z: number; yaw: number; phase: string }[], out: Box[]): Box[] {
  out.length = 0;
  out.push({ x: site.hab.x, z: site.hab.z, yaw: site.heading, hl: W.habDepth / 2, hw: W.habWidth / 2 });
  for (const m of site.dockMasts) out.push({ x: m.x, z: m.z, yaw: 0, hl: 0.6, hw: 0.6 });
  for (const side of [-1, 1]) out.push({ x: site.dock.x + site.l.x * side * W.shedHalfW, z: site.dock.z + site.l.z * side * W.shedHalfW, yaw: site.heading, hl: W.shedHalfL, hw: W.shedWallT / 2 });
  // lander on the pad (no-go core) and the relay mast are surveyed obstacles too
  // (the lander's footprint, legs out to ~6.8 m; the 32 m blast core is a no-go only while a lander flies)
  out.push({ x: site.lander.x, z: site.lander.z, yaw: 0, hl: LANDER_HALF, hw: LANDER_HALF });
  out.push({ x: site.relay.x, z: site.relay.z, yaw: 0, hl: 1, hw: 1 });
  for (const c of cargo) {
    if (c.phase !== 'ground' && c.phase !== 'berthed') continue;
    const T = CARGO_TYPES[c.type]!;
    out.push({ x: c.x, z: c.z, yaw: c.yaw, hl: T.length / 2, hw: T.width / 2 });
  }
  return out;
}
