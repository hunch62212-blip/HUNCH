// Arm kit for arm-handled cargo modules (ACM): two 2-link arms on deck towers lift an ACM from the ground in front
// of the rover onto the deck, latch it there, and set it down again. The arms move together in the body x-y plane
// (planar IK, elbow up, each joint slew-limited). A grasp needs the ACM inside the V1 tolerances (lateral, yaw,
// along) once the rover has parked; a miss retracts and asks for a re-park, up to `retries` times. The load cells
// stop the lift when the weight passes the rated mass x overload. Seating needs a level deck within seatTimeout,
// then the latches drive. The arm only moves while the rover stands still.
import type { Bus } from '../core/bus.ts';
import type { SimEvents } from '../core/events.ts';
import { clamp, wrapPi } from '../core/vec.ts';
import { AR } from '../params/aux.ts';
import { CARGO_TYPES } from '../params/cargo.ts';
import { ENV } from '../params/env.ts';
import { G } from '../params/vehicle.ts';
import type { PhysicsWorld } from '../physics/physworld.ts';

export const ARM_PHASES = ['stowed', 'reach', 'lower', 'grasp', 'raise', 'carry', 'seat', 'latch', 'unlatch', 'lift-off', 'out', 'set-down',
  'release', 'retract', 'fault'] as const;
export type ArmPhase = (typeof ARM_PHASES)[number];
export const ARM_RESULTS = ['', 'picked', 'placed', 'miss', 'overload', 'seat-timeout', 'aborted'] as const;
export type ArmResult = (typeof ARM_RESULTS)[number];

const STOW1 = 1.75, STOW2 = -2.8;
const L1 = AR.link1, L2 = AR.link2;

/** Wrist angles (elbow up) for a hook point in the body x-y plane, or null when out of reach. */
export function armIK(hx: number, hy: number): [number, number] | null {
  const dx = hx - AR.shoulderX, dy = hy + AR.hookDrop - AR.shoulderY, d2 = dx * dx + dy * dy, d = Math.sqrt(d2);
  if (d > L1 + L2 - 0.01 || d < Math.abs(L1 - L2) + 0.01) return null;
  const q2 = -Math.acos(clamp((d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2), -1, 1));
  const q1 = Math.atan2(dy, dx) - Math.atan2(L2 * Math.sin(q2), L1 + L2 * Math.cos(q2));
  return [q1, q2];
}

/** Hook point (body x, y) of joint angles q1, q2 into `out`; the elbow into `elbow` when given. */
export function armFK(q1: number, q2: number, out: { x: number; y: number }, elbow?: { x: number; y: number }): { x: number; y: number } {
  const ex = AR.shoulderX + L1 * Math.cos(q1), ey = AR.shoulderY + L1 * Math.sin(q1);
  if (elbow) { elbow.x = ex; elbow.y = ey; }
  out.x = ex + L2 * Math.cos(q1 + q2); out.y = ey + L2 * Math.sin(q1 + q2) - AR.hookDrop;
  return out;
}

export class Arm {
  q1 = STOW1; q2 = STOW2; t1 = STOW1; t2 = STOW2;
  phase: ArmPhase = 'stowed';
  /** cargo index the arm is working on (-1 none), ACM latched on the deck (-1 none) */
  cargo = -1; deck = -1;
  timer = 0; tries = 0;
  result: ArmResult = ''; reason = '';
  /** load-cell reading (N), drawing (W), paused because the rover moved */
  loadN = 0; powerW = 0; paused = false;
  /** last grasp check: offsets from the grasp pose (m, m, rad) */
  lat = 0; along = 0; dyaw = 0;
  private readonly p = { x: 0, y: 0, z: 0 };
  private readonly c = { x: 0, y: 0, z: 0, yaw: 0 };
  private readonly h = { x: 0, y: 0 };
  private readonly bus: Bus<SimEvents> | null;

  constructor(bus: Bus<SimEvents> | null = null) { this.bus = bus; }

  busy(): boolean { return this.phase !== 'stowed' && this.phase !== 'fault'; }

  /** Body x of an ACM centre parked at the standoff in front of the rover. */
  static graspX(type: string): number { return G.bodyLength / 2 + AR.standoff + CARGO_TYPES[type]!.length / 2; }

  pick(phys: PhysicsWorld, k: number): { accepted: boolean; reason: string } {
    const c = phys.cargo[k];
    if (!c) return { accepted: false, reason: `no cargo ${k}` };
    const T = CARGO_TYPES[c.type]!;
    if (T.handling !== 'arm') return { accepted: false, reason: `${c.id} is belly cargo, not an ACM` };
    if (this.busy()) return { accepted: false, reason: `arm busy (${this.phase})` };
    if (this.deck >= 0 || phys.armCargo() >= 0) return { accepted: false, reason: 'the arm kit already holds an ACM' };
    if (c.phase !== 'ground') return { accepted: false, reason: `${c.id} is not on the ground` };
    phys.cargoPose(k, this.c); phys.toBody(this.c.x, this.c.y, this.c.z, this.p);
    const top = this.p.y + T.height / 2;
    if (!armIK(this.p.x, top + 0.6) || !armIK(this.p.x, top)) return { accepted: false, reason: `${c.id} is out of the arms' reach` };
    this.cargo = k; this.result = ''; this.reason = '';
    this.go('reach', this.p.x, top + 0.6);
    return { accepted: true, reason: `picking ${c.id}` };
  }

  place(phys: PhysicsWorld): { accepted: boolean; reason: string } {
    const k = phys.armCargo();
    if (k < 0) return { accepted: false, reason: 'no ACM on the deck or in the hooks' };
    if (this.busy()) return { accepted: false, reason: `arm busy (${this.phase})` };
    this.cargo = k; this.result = ''; this.reason = '';
    if (this.phase === 'fault') { this.go('out', Arm.graspX(phys.cargo[k]!.type), Arm.clearY(phys.cargo[k]!.type)); return { accepted: true, reason: 'setting the ACM down' }; }
    const T = CARGO_TYPES[phys.cargo[k]!.type]!;
    this.go('reach', AR.deckX, AR.deckY + T.height + 0.6);
    return { accepted: true, reason: `placing ${phys.cargo[k]!.id}` };
  }

  /** Abort: stop where the arm is; a held load stays in the hooks (fault) until a place. */
  abort(phys: PhysicsWorld, why: string): void {
    if (!this.busy()) return;
    const held = phys.armCargo() >= 0 && phys.cargo[phys.armCargo()]!.phase === 'arm';
    this.finish(held ? 'fault' : 'retract', 'aborted', why);
    if (!held) this.stowTargets();
  }

  /** Hook height that carries an ACM of this type clear over the deck edge. */
  static clearY(type: string): number { return AR.deckY + CARGO_TYPES[type]!.height + AR.clearance; }

  private go(phase: ArmPhase, hx: number, hy: number): void {
    const q = armIK(hx, hy);
    this.phase = phase; this.timer = 0;
    if (q) { this.t1 = q[0]; this.t2 = q[1]; }
  }

  private stowTargets(): void { this.t1 = STOW1; this.t2 = STOW2; }

  private finish(phase: ArmPhase, result: ArmResult, reason: string): void {
    this.phase = phase; this.timer = 0; this.result = result; this.reason = reason;
  }

  private emit(k: number, kind: SimEvents['capture']['kind'], detail: string, phys: PhysicsWorld): void {
    this.bus?.emit('capture', { cargo: phys.cargo[k]?.id ?? '?', kind, detail });
  }

  /** Hook point now (body frame). */
  hook(): { x: number; y: number } { return armFK(this.q1, this.q2, this.h); }

  step(dt: number, phys: PhysicsWorld, stopped: boolean): void {
    this.paused = this.busy() && !stopped;
    const moving = Math.abs(this.t1 - this.q1) > 1e-4 || Math.abs(this.t2 - this.q2) > 1e-4;
    const held = phys.armCargo() >= 0 && phys.cargo[phys.armCargo()]!.phase === 'arm';
    this.powerW = this.paused ? (held ? AR.holdW : 0) : moving ? AR.powerW : held || this.phase === 'latch' || this.phase === 'unlatch' ? AR.holdW : 0;
    if (this.paused || this.phase === 'fault') return;
    const r = AR.jointRate * dt;
    this.q1 += clamp(this.t1 - this.q1, -r, r);
    this.q2 += clamp(this.t2 - this.q2, -r, r);
    this.timer += dt;
    const h = this.hook();
    const k = this.cargo;
    if (held) phys.armMove(h.x, h.y - CARGO_TYPES[phys.cargo[k]!.type]!.height / 2, 0);
    if (moving && this.phase !== 'seat') return;
    const T = k >= 0 ? CARGO_TYPES[phys.cargo[k]!.type]! : null;
    switch (this.phase) {
      case 'reach': {
        if (!T) { this.finish('retract', 'aborted', 'no cargo'); this.stowTargets(); break; }
        if (phys.cargo[k]!.phase === 'deck') { this.go('lower', AR.deckX, AR.deckY + T.height); break; }
        phys.cargoPose(k, this.c); phys.toBody(this.c.x, this.c.y, this.c.z, this.p);
        this.go('lower', this.p.x, this.p.y + T.height / 2);
        break;
      }
      case 'lower': {
        if (phys.cargo[k]!.phase === 'deck') { this.phase = 'unlatch'; this.timer = 0; break; }
        this.phase = 'grasp'; this.timer = 0;
        break;
      }
      case 'grasp': {
        phys.cargoPose(k, this.c); phys.toBody(this.c.x, this.c.y, this.c.z, this.p);
        this.lat = this.p.z; this.along = this.p.x - Arm.graspX(phys.cargo[k]!.type);
        this.dyaw = wrapPi(2 * (this.c.yaw - phys.pose.yaw)) / 2;
        if (Math.abs(this.lat) > AR.latTol || Math.abs(this.along) > AR.alongTol || Math.abs(this.dyaw) > AR.yawTol) {
          this.tries++;
          const why = `grasp miss ${this.tries}/${AR.retries + 1}: lateral ${(this.lat * 1000).toFixed(0)} mm, along ${(this.along * 1000).toFixed(0)} mm, yaw ${((this.dyaw * 180) / Math.PI).toFixed(1)} deg`;
          this.emit(k, 'miss', why, phys);
          this.finish('retract', this.tries > AR.retries ? 'aborted' : 'miss', why);
          this.stowTargets();
          break;
        }
        this.loadN = T!.mass * ENV.g;
        if (this.loadN > AR.rated * AR.overload * ENV.g) {
          const why = `load cells ${(this.loadN / ENV.g).toFixed(0)} kg over the ${(AR.rated * AR.overload).toFixed(0)} kg trip`;
          this.emit(k, 'miss', why, phys);
          this.loadN = 0;
          this.finish('retract', 'overload', why);
          this.stowTargets();
          break;
        }
        phys.armTake(k, this.p.x, this.p.y, 0);
        this.emit(k, 'lifted', `${(this.loadN / ENV.g).toFixed(0)} kg in the hooks`, phys);
        this.tries = 0;
        this.go('raise', h.x, Arm.clearY(T!.id));
        break;
      }
      case 'raise': this.go('carry', AR.deckX, Arm.clearY(T!.id)); break;
      case 'carry': this.go('seat', AR.deckX, AR.deckY + T!.height); break;
      case 'seat': {
        const level = Math.abs(phys.pose.pitch) < AR.seatTilt && Math.abs(phys.pose.roll) < AR.seatTilt;
        if (!moving && level) { this.phase = 'latch'; this.timer = 0; break; }
        if (this.timer > AR.seatTimeout) {
          const why = `ACM did not seat in ${AR.seatTimeout.toFixed(0)} s (deck tilt)`;
          this.emit(k, 'miss', why, phys);
          this.finish('fault', 'seat-timeout', why);
        }
        break;
      }
      case 'latch': {
        if (this.timer < AR.latchS) break;
        phys.armMove(AR.deckX, AR.deckY + T!.height / 2, 0, true);
        this.deck = k; this.loadN = 0;
        this.emit(k, 'pins', 'latched on the deck', phys);
        this.finish('retract', 'picked', `${phys.cargo[k]!.id} on the deck`);
        this.stowTargets();
        break;
      }
      case 'unlatch': {
        if (this.timer < AR.latchS) break;
        phys.armMove(AR.deckX, AR.deckY + T!.height / 2, 0, false);
        this.deck = -1; this.loadN = T!.mass * ENV.g;
        this.go('lift-off', AR.deckX, Arm.clearY(T!.id));
        break;
      }
      case 'lift-off': this.go('out', Arm.graspX(T!.id), Arm.clearY(T!.id)); break;
      case 'out': {
        // set down on the ground under the hooks
        const gx = Arm.graspX(phys.cargo[k]!.type);
        phys.toWorld(gx, 0, 0, this.p);
        const gy = phys.ground.heightAt(this.p.x, this.p.z);
        phys.toBody(this.p.x, gy, this.p.z, this.p);
        this.go('set-down', gx, this.p.y + T!.height);
        break;
      }
      case 'set-down': {
        phys.armRelease();
        this.loadN = 0;
        this.emit(k, 'lowered', 'set down in front of the rover', phys);
        this.phase = 'release'; this.timer = 0;
        break;
      }
      case 'release': {
        this.emit(k, 'released', 'hooks clear', phys);
        this.finish('retract', 'placed', `${phys.cargo[k]!.id} on the ground`);
        this.stowTargets();
        break;
      }
      case 'retract': { this.phase = 'stowed'; this.cargo = -1; break; }
      default: break;
    }
  }

  snapshot(): number[] {
    return [this.q1, this.q2, this.t1, this.t2, ARM_PHASES.indexOf(this.phase), this.cargo, this.deck, this.timer, this.tries, ARM_RESULTS.indexOf(this.result),
      this.loadN, this.powerW, +this.paused, this.lat, this.along, this.dyaw];
  }

  /** reason text is not part of the numeric snapshot; restore leaves it empty */
  restore(a: readonly number[]): void {
    let k = 0;
    const n = (): number => a[k++]!;
    this.q1 = n(); this.q2 = n(); this.t1 = n(); this.t2 = n(); this.phase = ARM_PHASES[n()]!; this.cargo = n(); this.deck = n(); this.timer = n();
    this.tries = n(); this.result = ARM_RESULTS[n()]!; this.loadN = n(); this.powerW = n(); this.paused = !!n(); this.lat = n(); this.along = n(); this.dyaw = n();
    this.reason = '';
  }
}
