// Habitat berthing ports. The carried module's leading tip meets a soft-capture bellows on the port collar; the bellows
// push back on the rover through the module (spring-damper on compression, never pulling). When the compression
// reaches the latch gap the capture window is checked: inside it the latches drive (soft capture), then the leak
// check, the hatch, and the module is handed to the port as a fixed body. Outside it the attempt is a miss and the
// executive backs out. Port centres sit at the carried module-axis height with the lift at its nominal trim travel.
import type { Bus } from '../core/bus.ts';
import type { SimEvents } from '../core/events.ts';
import { wrapPi } from '../core/vec.ts';
import { CARGO_TYPES } from '../params/cargo.ts';
import { MI } from '../params/mission.ts';
import { P as PT } from '../params/vehicle.ts';
import { PhysicsWorld } from '../physics/physworld.ts';
import type { Site } from '../physics/terrain.ts';

export const BERTH = ['free', 'contact', 'captured', 'latched', 'hatch', 'berthed', 'seal-failed'] as const;
export type BerthState = (typeof BERTH)[number];
const FREE = 0, CONTACT = 1, CAPTURED = 2, LATCHED = 3, HATCH = 4, BERTHED = 5, FAILED = 6;

// Isolated, constant-volume vestibule. Normalized differential pressure decays
// exponentially to vacuum. This is a sensitivity model, not seal qualification.
export function pressureLoss(dust: number, elapsed: number): number {
  if (!(dust >= 0 && dust <= 1 && elapsed >= 0 && Number.isFinite(elapsed))) return 1;
  const residual = dust * (1 - PT.wipeEfficiency);
  return -Math.expm1(-(PT.cleanDecay + PT.dustDecay * residual) * elapsed);
}

export class Ports {
  readonly n: number;
  /** Initial contamination per collar. Set before capture for a fault trial. */
  readonly dust: Float64Array;
  get sealFailed(): boolean { return this.state.includes(FAILED); }
  /** port centres on the habitat face (world) and their common height */
  readonly x: Float64Array; readonly z: Float64Array; readonly y: number;
  /** port axis into the habitat (unit, world xz), its left normal, and its yaw */
  readonly ax: number; readonly az: number; readonly lx: number; readonly lz: number; readonly yaw: number;
  readonly state: Uint8Array; readonly cargo: Int32Array; readonly timer: Float64Array;
  /** port the carried tip is nearest (-1 none), bellows compression (m), force (N), peak force since first contact */
  active = -1; comp = 0; force = 0; peak = 0;
  /** carried-tip offsets from the nearest port: lateral (left +), vertical, yaw, along the axis (m from the collar) */
  lat = 0; vert = 0; dyaw = 0; along = -Infinity;
  /** offsets when the latch gap was reached; miss flag for this contact */
  capLat = NaN; capVert = NaN; capYaw = NaN; missed = false; overForce = false;
  private readonly bus: Bus<SimEvents> | null;
  private readonly tip = { x: 0, y: 0, z: 0 };

  constructor(site: Site, bus: Bus<SimEvents> | null = null) {
    this.bus = bus;
    this.n = site.ports.length;
    this.dust = new Float64Array(this.n).fill(PT.sealDust);
    this.x = Float64Array.from(site.ports, (p) => p.x);
    this.z = Float64Array.from(site.ports, (p) => p.z);
    const hab = site.flat.find((f) => f.id === 'hab');
    this.y = (hab ? hab.h : 0) + PhysicsWorld.moduleAxisY(MI.portTrimS);
    this.ax = site.t.x; this.az = site.t.z; this.lx = site.l.x; this.lz = site.l.z; this.yaw = site.heading;
    this.state = new Uint8Array(this.n);
    this.cargo = new Int32Array(this.n).fill(-1);
    this.timer = new Float64Array(this.n);
  }

  stateOf(j: number): BerthState { return BERTH[this.state[j]!]!; }
  /** First free port in delivery order, or -1. */
  free(): number { for (let j = 0; j < this.n; j++) if (this.state[j] === FREE) return j; return -1; }
  berthed(): number { let n = 0; for (let j = 0; j < this.n; j++) if (this.state[j] === BERTHED) n++; return n; }

  private emit(j: number, k: number, kind: SimEvents['berth']['kind'], detail: string, phys: PhysicsWorld): void {
    this.bus?.emit('berth', { port: j, cargo: k >= 0 ? phys.cargo[k]!.id : '', kind, detail });
  }

  step(dt: number, phys: PhysicsWorld): void {
    // hard-capture sequence
    for (let j = 0; j < this.n; j++) {
      const s = this.state[j]!;
      if (s < CAPTURED || s >= BERTHED) continue;
      this.timer[j] = this.timer[j]! + dt;
      const k = phys.lift.carried;
      if (s === CAPTURED && this.timer[j]! >= PT.latchS) {
        this.state[j] = LATCHED; this.timer[j] = 0; this.emit(j, k, 'latched', 'hard-capture latches closed', phys);
      } else if (s === LATCHED) {
        const loss = pressureLoss(this.dust[j]!, Math.min(this.timer[j]!, PT.leakCheckS));
        const detail = `modeled pressure loss ${(100 * loss).toFixed(3)}% (limit ${100 * PT.maxLoss}%)`;
        if (!(loss <= PT.maxLoss) || k < 0) {
          this.state[j] = FAILED;
          this.emit(j, k, 'seal-failed', `hatch inhibited: ${k < 0 ? 'cargo missing' : detail}`, phys);
        } else if (this.timer[j]! >= PT.leakCheckS) {
          this.state[j] = HATCH; this.timer[j] = 0;
          this.emit(j, k, 'leak-ok', `${PT.leakCheckS} s hold: ${detail}`, phys);
        }
      } else if (s === HATCH && this.timer[j]! >= PT.hatchS) {
        this.emit(j, k, 'hatch-open', 'hatch open', phys);
        const got = phys.unmerge('berthed');
        this.state[j] = BERTHED; this.cargo[j] = got; this.timer[j] = 0;
        if (this.active === j) this.active = -1;
        this.emit(j, got, 'berthed', 'module handed to the port', phys);
      }
    }
    this.force = 0;
    const k = phys.lift.carried;
    if (k < 0) { this.release(); return; }
    const T = CARGO_TYPES[phys.cargo[k]!.type]!, tp = this.tip;
    phys.toWorld(T.length / 2, PhysicsWorld.moduleAxisY(phys.lift.s), 0, tp);
    let j = -1, best = Infinity;
    for (let i = 0; i < this.n; i++) {
      if (this.state[i] === BERTHED) continue;
      const lat = (tp.x - this.x[i]!) * this.lx + (tp.z - this.z[i]!) * this.lz;
      if (Math.abs(lat) < Math.abs(best)) { best = lat; j = i; }
    }
    if (j < 0) { this.release(); return; }
    this.lat = best; this.vert = tp.y - this.y;
    this.along = (tp.x - this.x[j]!) * this.ax + (tp.z - this.z[j]!) * this.az;
    let dy = wrapPi(phys.pose.yaw - this.yaw);
    if (dy > Math.PI / 2) dy -= Math.PI; else if (dy < -Math.PI / 2) dy += Math.PI;
    this.dyaw = dy;
    this.comp = this.along + PT.bellowsFree;
    const inside = Math.abs(this.lat) < PT.openingD / 2 && Math.abs(this.vert) < PT.openingD / 2;
    if (this.comp <= 0 || !inside) {
      if (this.state[j] === CONTACT) { this.state[j] = FREE; this.active = -1; }
      return;
    }
    const v = phys.pose.vx * this.ax + phys.pose.vz * this.az;
    const F = Math.max(0, PT.bellowsK * this.comp + PT.bellowsC * v);
    this.force = F;
    phys.addForce(-this.ax * F, 0, -this.az * F, tp.x, tp.y, tp.z);
    if (this.state[j] === FREE) {
      this.state[j] = CONTACT; this.active = j; this.peak = 0; this.missed = false; this.overForce = false;
      this.emit(j, k, 'contact', `tip on the bellows at ${(v * 1000).toFixed(0)} mm/s`, phys);
    }
    if (this.active !== j) return;
    this.peak = Math.max(this.peak, F);
    if (F > MI.dockContactLimit && !this.overForce) {
      this.overForce = true;
      this.emit(j, k, 'force-limit', `contact force ${(F / 1000).toFixed(2)} kN over ${(MI.dockContactLimit / 1000).toFixed(1)} kN`, phys);
    }
    if (this.state[j] === CONTACT && this.comp >= PT.captureGap && !this.missed) {
      this.capLat = this.lat; this.capVert = this.vert; this.capYaw = this.dyaw;
      const detail = `lat ${(this.lat * 1000).toFixed(1)} mm, vert ${(this.vert * 1000).toFixed(1)} mm, yaw ${(this.dyaw * 180 / Math.PI).toFixed(2)} deg`;
      if (Math.abs(this.lat) <= PT.captureLat && Math.abs(this.vert) <= PT.captureLat && Math.abs(this.dyaw) <= PT.captureYaw) {
        this.state[j] = CAPTURED; this.timer[j] = 0;
        this.emit(j, k, 'captured', `soft capture: ${detail}`, phys);
      } else {
        this.missed = true;
        this.emit(j, k, 'miss', `outside the capture window: ${detail}`, phys);
      }
    }
  }

  private release(): void {
    if (this.active >= 0 && this.state[this.active] === CONTACT) this.state[this.active] = FREE;
    this.active = -1; this.along = -Infinity; this.comp = 0;
  }

  snapshot(): number[] {
    return [...this.state, ...this.cargo, ...this.timer, this.active, this.comp, this.force, this.peak, this.lat, this.vert, this.dyaw, this.along,
      this.capLat, this.capVert, this.capYaw, +this.missed, +this.overForce,
      // Preserve the legacy snapshot for a nominal set of collars.
      ...(this.dust.every(d => d === PT.sealDust) ? [] : this.dust)];
  }

  restore(a: readonly number[]): void {
    let k = 0;
    const n = (): number => a[k++]!;
    for (let j = 0; j < this.n; j++) this.state[j] = n();
    for (let j = 0; j < this.n; j++) this.cargo[j] = n();
    for (let j = 0; j < this.n; j++) this.timer[j] = n();
    this.active = n(); this.comp = n(); this.force = n(); this.peak = n(); this.lat = n(); this.vert = n(); this.dyaw = n(); this.along = n();
    this.capLat = n(); this.capVert = n(); this.capYaw = n(); this.missed = !!n(); this.overForce = !!n();
    for (let j = 0; j < this.n; j++) this.dust[j] = a[k++] ?? PT.sealDust;
  }
}
