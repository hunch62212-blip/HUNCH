// SCOUT-1: a small tracked robot that runs ahead of the rover along its route and maps the rocks the rover should
// not drive over. Kinematic (24 kg against the rover's 5 t): it pivots at its turn rate, accelerates at its limit and
// probes the ground ahead for slopes past its limit and rock steps past its track height, trying headings either side
// of the goal when the way is blocked. Rocks it sees inside its LiDAR range go into a bounded hazard list the planner
// reads. Battery: hotel + traction power while it works, a sleep load parked; when it runs flat it is dead.
import { clamp, wrapPi } from '../core/vec.ts';
import { SC } from '../params/aux.ts';
import { D } from '../params/vehicle.ts';
import type { RoverPose } from '../physics/physworld.ts';
import type { Ground, XZ } from '../physics/terrain.ts';

export type ScoutMode = 'parked' | 'lead' | 'hold' | 'recall' | 'dead';
const MODES: readonly ScoutMode[] = ['parked', 'lead', 'hold', 'recall', 'dead'];
export const HAZ_MAX = 256;
const STEP = (20 * Math.PI) / 180;
/** rocks proud of the ground by more than this go on the hazard list (half the rover's climb limit) */
const HAZ_H = 0.5 * D.climbMax;

export class Scout {
  x = 0; y = 0; z = 0; yaw = 0; v = 0;
  mode: ScoutMode = 'parked';
  /** battery energy (J) and the power drawn last tick (W) */
  E = SC.batteryWh * 3600; powerW = 0;
  /** seconds with every heading blocked; odometer (m) */
  blocked = 0; odo = 0;
  /** hazard list: x, z, radius per entry (ring, oldest overwritten) */
  readonly haz = new Float64Array(HAZ_MAX * 3); nHaz = 0;
  private hazNext = 0; private nextScan = 0;
  private readonly buf = new Float64Array(4 * 128);

  /** Puts the scout on the ground at (x, z) facing yaw. */
  place(g: Ground, x: number, z: number, yaw: number): void { this.x = x; this.z = z; this.yaw = yaw; this.y = g.heightAt(x, z); this.v = 0; }

  soc(): number { return this.E / (SC.batteryWh * 3600); }

  command(mode: Exclude<ScoutMode, 'dead'>): { accepted: boolean; reason: string } {
    if (this.mode === 'dead') return { accepted: false, reason: 'scout battery is flat' };
    if (this.mode === mode) return { accepted: false, reason: `scout already ${mode}` };
    this.mode = mode; this.blocked = 0;
    return { accepted: true, reason: `scout ${mode}` };
  }

  /** True when the ground at (px, pz) is drivable for the scout. */
  private clear(g: Ground, px: number, pz: number): boolean {
    const h = g.heightAt(px, pz);
    if (g.rockTop(px, pz) - h > SC.stepMax) return false;
    const d = 0.5;
    const sx = (g.heightAt(px + d, pz) - g.heightAt(px - d, pz)) / (2 * d);
    const sz = (g.heightAt(px, pz + d) - g.heightAt(px, pz - d)) / (2 * d);
    return Math.atan(Math.sqrt(sx * sx + sz * sz)) <= SC.slopeMax;
  }

  private open(g: Ground, hd: number, rover: RoverPose): boolean {
    const c = Math.cos(hd), s = -Math.sin(hd);
    for (const f of [0.5, 1]) {
      const px = this.x + c * SC.probe * f, pz = this.z + s * SC.probe * f;
      if (!this.clear(g, px, pz)) return false;
      const rx = px - rover.x, rz = pz - rover.z;
      if (rx * rx + rz * rz < SC.avoid * SC.avoid && (px - this.x) * rx + (pz - this.z) * rz < 0) return false;
    }
    return true;
  }

  /**
   * One tick. `goal` is where the executive wants the scout (lead: a point ahead along the route); recall drives it
   * back beside the rover and parks it.
   */
  step(t: number, dt: number, g: Ground, rover: RoverPose, goal: XZ | null): void {
    let target: XZ | null = null;
    if (this.mode === 'lead') target = goal;
    else if (this.mode === 'recall') {
      const l = SC.avoid + 2; // beside the rover on its left
      target = { x: rover.x - Math.sin(rover.yaw) * l, z: rover.z - Math.cos(rover.yaw) * l };
    }
    let vt = 0;
    if (target && this.mode !== 'dead') {
      const dx = target.x - this.x, dz = target.z - this.z, dist = Math.sqrt(dx * dx + dz * dz);
      if (dist < 2) {
        if (this.mode === 'recall') this.mode = 'parked';
      } else {
        const want = Math.atan2(-dz, dx);
        let pick = NaN;
        for (let k = 0; k <= 12 && Number.isNaN(pick); k++) {
          const hd = want + (k % 2 ? 1 : -1) * Math.ceil(k / 2) * STEP;
          if (this.open(g, hd, rover)) pick = hd;
        }
        if (Number.isNaN(pick)) { this.blocked += dt; }
        else {
          this.blocked = 0;
          const err = wrapPi(pick - this.yaw);
          this.yaw = wrapPi(this.yaw + clamp(err, -SC.yawRate * dt, SC.yawRate * dt));
          vt = Math.abs(err) > Math.PI / 4 ? 0 : SC.vMax * Math.min(1, dist / 10) * Math.cos(err);
        }
      }
    }
    this.v += clamp(vt - this.v, -SC.accel * dt, SC.accel * dt);
    this.x += this.v * Math.cos(this.yaw) * dt;
    this.z -= this.v * Math.sin(this.yaw) * dt;
    this.y = g.heightAt(this.x, this.z);
    this.odo += Math.abs(this.v) * dt;
    // battery
    const working = this.mode === 'lead' || this.mode === 'recall' || this.mode === 'hold';
    this.powerW = this.mode === 'dead' ? 0 : working ? SC.hotelW + (SC.driveW * Math.abs(this.v)) / SC.vMax : SC.parkedW;
    this.E -= this.powerW * dt;
    if (this.E <= 0 && this.mode !== 'dead') { this.E = 0; this.mode = 'dead'; this.v = 0; }
    // hazard mapping
    if (working && t >= this.nextScan) {
      this.nextScan = t + 1 / SC.scanHz;
      this.scan(g);
    }
  }

  private scan(g: Ground): void {
    const n = g.rocksNear(this.x, this.z, SC.lidarRange, this.buf), b = this.buf;
    for (let i = 0; i < n; i++) {
      const rx = b[4 * i]!, ry = b[4 * i + 1]!, rz = b[4 * i + 2]!, rr = b[4 * i + 3]!;
      if (ry + rr - g.heightAt(rx, rz) < HAZ_H) continue;
      let dup = false;
      for (let j = 0; j < this.nHaz && !dup; j++) {
        const ex = this.haz[3 * j]! - rx, ez = this.haz[3 * j + 1]! - rz;
        dup = ex * ex + ez * ez < 0.25;
      }
      if (dup) continue;
      const k = this.hazNext;
      this.haz[3 * k] = rx; this.haz[3 * k + 1] = rz; this.haz[3 * k + 2] = rr;
      this.hazNext = (k + 1) % HAZ_MAX;
      this.nHaz = Math.min(HAZ_MAX, this.nHaz + 1);
    }
  }

  snapshot(): number[] {
    return [this.x, this.y, this.z, this.yaw, this.v, MODES.indexOf(this.mode), this.E, this.powerW, this.blocked, this.odo, this.nHaz, this.hazNext,
      this.nextScan, ...this.haz.subarray(0, this.nHaz * 3)];
  }

  restore(a: readonly number[]): void {
    let k = 0;
    const n = (): number => a[k++]!;
    this.x = n(); this.y = n(); this.z = n(); this.yaw = n(); this.v = n(); this.mode = MODES[n()]!; this.E = n(); this.powerW = n();
    this.blocked = n(); this.odo = n(); this.nHaz = n(); this.hazNext = n(); this.nextScan = n();
    this.haz.fill(0);
    for (let i = 0; i < this.nHaz * 3; i++) this.haz[i] = n();
  }
}
