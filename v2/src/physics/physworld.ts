// The physics world: Rapier rigid bodies (chassis, cargo, structures, a local terrain patch, nearby large rocks),
// the vehicle dynamics and the belly-carry lift. Deterministic: fixed 1/120 s steps, no wall clock; snapshot/restore
// covers Rapier and every state variable held here.
import type { RigidBody, World } from '@dimforge/rapier3d-compat';
import type { Bus } from '../core/bus.ts';
import { DT } from '../core/clock.ts';
import type { SimEvents } from '../core/events.ts';
import { Hasher } from '../core/hash.ts';
import { q4, qfromYPR, qpitch, qroll, qyaw, wrapPi } from '../core/vec.ts';
import { CARGO_TYPES } from '../params/cargo.ts';
import { ENV } from '../params/env.ts';
import { MASS_BASE } from '../params/mass.ts';
import { PH } from '../params/physics.ts';
import { BAL, G, L as LIFT, LIFT_DERIVED } from '../params/vehicle.ts';
import { W as WORLDP } from '../params/world.ts';
import { loadRapier, type Rapier } from './rapier.ts';
import { RoverDyn, type DriveCmd } from './rover.ts';
import { tipMargin } from './stability.ts';
import type { Ground } from './terrain.ts';

/** ground / carried (belly lift) / berthed (in a port) / arm (in the arm hooks) / deck (latched on the deck) */
export type CargoPhase = 'ground' | 'carried' | 'berthed' | 'arm' | 'deck';
export interface CargoState { id: string; type: string; x: number; y: number; z: number; yaw: number; body: number; phase: CargoPhase }
export interface CargoSpec { id: string; type: string; x: number; z: number; yaw: number }
export interface StructureSpec { id: string; x: number; y: number; z: number; yaw: number; hx: number; hy: number; hz: number }
export interface PhysOptions {
  start: { x: number; z: number; yaw: number };
  cargo?: readonly CargoSpec[];
  structures?: readonly StructureSpec[];
  /** build the Rapier terrain patch and rock colliders (off in some unit tests) */
  collide?: boolean;
}

/** Lift carriage: travel s below stowed (m); target; pinned / carried cargo index (-1 none). */
export interface LiftState {
  s: number; target: number; pinned: number; carried: number; unloading: boolean; miss: boolean;
  /** travel at which the carriage force on the module would be zero (pad contact, or touchdown + W/K) */
  sZero: number;
  /** carriage force on the module (N, + up) */
  force: number;
  /** last capture-window check: offsets in the body frame (m, rad) */
  dx: number; dz: number; dyaw: number;
}

/** Read-only pose and motion of the rover, refreshed after every step. */
export interface RoverPose {
  x: number; y: number; z: number; qx: number; qy: number; qz: number; qw: number;
  vx: number; vy: number; vz: number; wx: number; wy: number; wz: number;
  yaw: number; pitch: number; roll: number; speed: number; yawRate: number;
  /** force-angle tip margin (rad) */
  tip: number; mass: number;
}

export interface PhysSnapshot {
  tick: number; rapier: Uint8Array; rover: number[]; lift: LiftState; cargo: CargoState[];
  patch: [number, number, number]; rocks: [string, number][]; body: number; module: number; acc: [number, number, number];
  arm: [number, number, number, number];
  /** tip margin of the last step (computed from the filtered acceleration, not re-derivable from the pose) */
  tip: number;
  /** counterbalance: pack offset x, z (m), targets x, z, auto on, offset last applied x, z */
  ballast: [number, number, number, number, number, number, number];
}

/** Auto counterbalance state: battery packs on a cross-slide (params BALLAST). */
export interface BallastState {
  /** pack offset from the nominal station (body frame, m) and the controller target */
  x: number; z: number; tx: number; tz: number;
  /** controller on; off parks the packs at the centre */
  auto: boolean;
  /** offset last pushed to the Rapier mass properties */
  ax: number; az: number;
}

const PATCH_CELLS = PH.patchCells;
const ROCK_RANGE = PH.rockRange, ROCK_MIN_PROUD = PH.rockMinProud, REFRESH_TICKS = PH.refreshTicks;
const AXIS_PARKED = LIFT_DERIVED.axisParked.value, PAD_TOP = LIFT_DERIVED.padTop.value;
const MOD_R = AXIS_PARKED - LIFT.skidH; // 1.5 m: every belly cargo rides at the module axis height

export class PhysicsWorld {
  world: World;
  body: RigidBody;
  readonly rover: RoverDyn;
  readonly cargo: CargoState[] = [];
  readonly lift: LiftState = { s: 0, target: 0, pinned: -1, carried: -1, unloading: false, miss: false, sZero: 0, force: 0, dx: 0, dz: 0, dyaw: 0 };
  readonly pose: RoverPose = { x: 0, y: 0, z: 0, qx: 0, qy: 0, qz: 0, qw: 1, vx: 0, vy: 0, vz: 0, wx: 0, wy: 0, wz: 0, yaw: 0, pitch: 0, roll: 0, speed: 0, yawRate: 0, tip: 1, mass: 0 };
  tick = 0;
  readonly ballast: BallastState = { x: 0, z: 0, tx: 0, tz: 0, auto: true, ax: 0, az: 0 };
  /** CoM without the pack offset (body frame), from the last mass update */
  private readonly comNB: [number, number, number] = [0, 0, 0];
  /** rover + carried module (kg); set with the Rapier mass properties */
  mass = MASS_BASE.mass;
  private bodyH: number;
  private moduleH = -1;
  private patch: [number, number, number] = [0, 0, -1];
  private readonly rockCols = new Map<string, number>();
  private readonly rockBuf = new Float64Array(4 * 1024);
  private readonly acc: [number, number, number] = [0, 0, 0];
  private readonly ext: number[] = [];
  private readonly v3 = { x: 0, y: 0, z: 0 };
  private readonly p3 = { x: 0, y: 0, z: 0 };
  /** arm-handled cargo riding on the rover (hooks or deck): cargo index (-1 none) and its centre in the body frame */
  private readonly armLoad: [number, number, number, number] = [-1, 0, 0, 0];

  readonly R: Rapier;
  readonly ground: Ground;
  readonly bus: Bus<SimEvents> | null;
  readonly opts: PhysOptions;

  private constructor(R: Rapier, ground: Ground, bus: Bus<SimEvents> | null, opts: PhysOptions) {
    this.R = R; this.ground = ground; this.bus = bus; this.opts = opts;
    this.world = new R.World({ x: 0, y: -ENV.g, z: 0 });
    this.world.timestep = DT;
    const { x, z, yaw } = opts.start;
    // spawn on the local ground plane under the four corner wheels so no wheel starts buried
    const cy = Math.cos(yaw), sy = Math.sin(yaw);
    const hAt = (bx: number, bz: number): number => ground.heightAt(x + bx * cy + bz * sy, z - bx * sy + bz * cy);
    const hFL = hAt(G.xFront, -G.halfTrack), hFR = hAt(G.xFront, G.halfTrack), hRL = hAt(G.xRear, -G.halfTrack), hRR = hAt(G.xRear, G.halfTrack);
    const pitch = Math.atan((hFL + hFR - hRL - hRR) / (2 * (G.xFront - G.xRear)));
    const roll = Math.atan((hFL + hRL - hFR - hRR) / (4 * G.halfTrack));
    const q = qfromYPR(q4(), yaw, pitch, roll);
    const mb = MASS_BASE;
    const desc = R.RigidBodyDesc.dynamic().setTranslation(x, (hFL + hFR + hRL + hRR) / 4 + 0.01, z).setRotation(q).setCanSleep(false)
      .setAdditionalMassProperties(mb.mass, { x: mb.com[0], y: mb.com[1], z: mb.com[2] }, { x: mb.inertia[0], y: mb.inertia[1], z: mb.inertia[2] }, { x: 0, y: 0, z: 0, w: 1 });
    this.body = this.world.createRigidBody(desc);
    this.bodyH = this.body.handle;
    const deck = R.ColliderDesc.cuboid(G.bodyLength / 2, G.deckThick / 2, G.bodyWidth / 2).setDensity(0).setTranslation(0, G.deckUnderY + G.deckThick / 2, 0);
    this.world.createCollider(deck, this.body);
    for (const sz of [-G.sideFrameZ, G.sideFrameZ]) {
      const leg = R.ColliderDesc.cuboid(0.3, (G.deckUnderY - 1.0) / 2, 0.15).setDensity(0).setTranslation(0, (G.deckUnderY + 1.0) / 2, sz);
      this.world.createCollider(leg, this.body);
    }
    for (const s of opts.structures ?? []) {
      const b = this.world.createRigidBody(R.RigidBodyDesc.fixed().setTranslation(s.x, s.y, s.z).setRotation(qfromYPR(q4(), s.yaw, 0, 0)));
      this.world.createCollider(R.ColliderDesc.cuboid(s.hx, s.hy, s.hz), b);
    }
    for (const c of opts.cargo ?? []) {
      const st: CargoState = { id: c.id, type: c.type, x: c.x, y: ground.heightAt(c.x, c.z) + PhysicsWorld.restY(c.type), z: c.z, yaw: c.yaw, body: -1, phase: 'ground' };
      this.cargo.push(st);
      this.placeCargo(st);
    }
    this.rover = new RoverDyn(ground, mb.mass);
    this.comNB[0] = mb.com[0]; this.comNB[1] = mb.com[1]; this.comNB[2] = mb.com[2];
    this.readPose();
    if (opts.collide !== false) { this.buildPatch(x, z); this.refreshRocks(); }
    this.world.updateSceneQueries();
  }

  static async create(ground: Ground, opts: PhysOptions, bus: Bus<SimEvents> | null = null): Promise<PhysicsWorld> {
    return new PhysicsWorld(await loadRapier(), ground, bus, opts);
  }

  /** Adds an external force (world frame, N) at a world point for the next step only. */
  addForce(fx: number, fy: number, fz: number, px: number, py: number, pz: number): void { this.ext.push(fx, fy, fz, px, py, pz); }

  /** Commands the lift carriage travel (m below stowed); clamped to the stroke. */
  setLiftTarget(s: number): void { this.lift.target = Math.max(0, Math.min(LIFT.stroke, s)); }

  step(cmd: DriveCmd): void {
    const b = this.body;
    b.resetForces(true);
    b.resetTorques(true); // addForceAtPoint also adds torque, which resetForces leaves in place
    this.stepBallast();
    this.rover.step(b, cmd, DT);
    this.stepLift();
    const e = this.ext, v = this.v3, p = this.p3;
    for (let i = 0; i < e.length; i += 6) {
      v.x = e[i]!; v.y = e[i + 1]!; v.z = e[i + 2]!; p.x = e[i + 3]!; p.y = e[i + 4]!; p.z = e[i + 5]!;
      b.addForceAtPoint(v, p, true);
    }
    e.length = 0;
    this.world.step();
    this.tick++;
    const vx0 = this.pose.vx, vy0 = this.pose.vy, vz0 = this.pose.vz;
    this.readPose();
    const k = PH.accFilter; // low-pass on the measured acceleration used by the tip margin
    this.acc[0] += k * ((this.pose.vx - vx0) / DT - this.acc[0]);
    this.acc[1] += k * ((this.pose.vy - vy0) / DT - this.acc[1]);
    this.acc[2] += k * ((this.pose.vz - vz0) / DT - this.acc[2]);
    const com = b.worldCom();
    this.pose.tip = tipMargin(this.rover, com.x, com.y, com.z, -this.acc[0], -ENV.g - this.acc[1], -this.acc[2]);
    if (this.opts.collide !== false && this.tick % REFRESH_TICKS === 0) {
      if (Math.hypot(this.pose.x - this.patch[0], this.pose.z - this.patch[1]) > PH.patchRecentre) this.buildPatch(this.pose.x, this.pose.z);
      this.refreshRocks();
    }
  }

  /**
   * Auto counterbalance. The line of the net non-contact force (gravity minus m a, from the filtered acceleration)
   * through the CoM should meet the ground at the support-polygon centre (body x = z = 0); the packs slide to move the
   * CoM there as far as their stroke allows. Rate-limited like a ball screw; a deadband stops hunting.
   */
  private stepBallast(): void {
    const B = this.ballast, P = this.pose;
    if (B.auto) {
      const qx = P.qx, qy = P.qy, qz = P.qz, qw = P.qw;
      const fx = 1 - 2 * (qy * qy + qz * qz), fy = 2 * (qx * qy + qz * qw), fz = 2 * (qx * qz - qy * qw);
      const ux = 2 * (qx * qy - qz * qw), uy = 1 - 2 * (qx * qx + qz * qz), uz = 2 * (qy * qz + qx * qw);
      const rx = 2 * (qx * qz + qy * qw), ry = 2 * (qy * qz - qx * qw), rz = 1 - 2 * (qx * qx + qy * qy);
      const gx = -this.acc[0], gy = -ENV.g - this.acc[1], gz = -this.acc[2];
      const gf = gx * fx + gy * fy + gz * fz, gu = gx * ux + gy * uy + gz * uz, gr = gx * rx + gy * ry + gz * rz;
      const h = Math.max(0.5, this.comNB[1]), k = (this.mass / BAL.mass) * BAL.gain, den = Math.min(-0.2 * ENV.g, gu);
      // CoM target so the force line lands on the polygon centre: c + h g_f / (-g_u) = 0
      const cxT = (h * gf) / den, czT = (h * gr) / den;
      B.tx = Math.max(-BAL.travelX, Math.min(BAL.travelX, (cxT - this.comNB[0]) * k));
      B.tz = Math.max(-BAL.travelZ, Math.min(BAL.travelZ, (czT - this.comNB[2]) * k));
    } else { B.tx = 0; B.tz = 0; }
    const st = BAL.rate * DT;
    if (Math.abs(B.tx - B.x) > BAL.deadband || (B.tx === 0 && B.x !== 0)) B.x += Math.max(-st, Math.min(st, B.tx - B.x));
    if (Math.abs(B.tz - B.z) > BAL.deadband || (B.tz === 0 && B.z !== 0)) B.z += Math.max(-st, Math.min(st, B.tz - B.z));
    if (Math.abs(B.x - B.ax) > 2e-3 || Math.abs(B.z - B.az) > 2e-3) this.updateMass();
  }

  private readPose(): void {
    const b = this.body, P = this.pose;
    const t = b.translation(), q = b.rotation(), v = b.linvel(), w = b.angvel();
    P.x = t.x; P.y = t.y; P.z = t.z; P.qx = q.x; P.qy = q.y; P.qz = q.z; P.qw = q.w;
    P.vx = v.x; P.vy = v.y; P.vz = v.z; P.wx = w.x; P.wy = w.y; P.wz = w.z;
    P.yaw = qyaw(q); P.pitch = qpitch(q); P.roll = qroll(q);
    const fx = 1 - 2 * (q.y * q.y + q.z * q.z), fy = 2 * (q.x * q.y + q.z * q.w), fz = 2 * (q.x * q.z - q.y * q.w);
    const ux = 2 * (q.x * q.y - q.z * q.w), uy = 1 - 2 * (q.x * q.x + q.z * q.z), uz = 2 * (q.y * q.z + q.x * q.w);
    P.speed = v.x * fx + v.y * fy + v.z * fz;
    P.yawRate = w.x * ux + w.y * uy + w.z * uz;
    P.mass = this.mass; // body.mass() lags until Rapier's next step
  }

  /** World point of a body-frame point. */
  toWorld(bx: number, by: number, bz: number, out: { x: number; y: number; z: number }): void {
    const P = this.pose, qx = P.qx, qy = P.qy, qz = P.qz, qw = P.qw;
    const tx = 2 * (qy * bz - qz * by), ty = 2 * (qz * bx - qx * bz), tz = 2 * (qx * by - qy * bx);
    out.x = P.x + bx + qw * tx + (qy * tz - qz * ty);
    out.y = P.y + by + qw * ty + (qz * tx - qx * tz);
    out.z = P.z + bz + qw * tz + (qx * ty - qy * tx);
  }

  /** Body-frame coordinates of a world point. */
  toBody(wx: number, wy: number, wz: number, out: { x: number; y: number; z: number }): void {
    const P = this.pose, qx = -P.qx, qy = -P.qy, qz = -P.qz, qw = P.qw;
    const bx = wx - P.x, by = wy - P.y, bz = wz - P.z;
    const tx = 2 * (qy * bz - qz * by), ty = 2 * (qz * bx - qx * bz), tz = 2 * (qx * by - qy * bx);
    out.x = bx + qw * tx + (qy * tz - qz * ty);
    out.y = by + qw * ty + (qz * tx - qx * tz);
    out.z = bz + qw * tz + (qx * ty - qy * tx);
  }

  // ---- belly-carry lift -------------------------------------------------------------------------------------

  private emit(cargo: number, kind: SimEvents['capture']['kind'], detail: string): void {
    this.bus?.emit('capture', { cargo: cargo >= 0 ? this.cargo[cargo]!.id : '', kind, detail });
  }

  /** Module axis height in the body frame for carriage travel s. */
  static moduleAxisY(s: number): number { return G.deckUnderY - s - LIFT.padH - MOD_R; }

  /** Centre height of a cargo item resting on the ground (belly cargo on its skids, arm cargo on its base). */
  static restY(type: string): number { const T = CARGO_TYPES[type]!; return T.handling === 'arm' ? T.height / 2 : AXIS_PARKED; }

  // ---- arm kit: arm-handled cargo carried kinematically in the hooks or on the deck ---------------------------

  /** Takes ground cargo k into the arm hooks with its centre at body point (bx, by, bz); its collider goes. */
  armTake(k: number, bx: number, by: number, bz: number): void {
    const c = this.cargo[k]!, b = this.world.getRigidBody(c.body);
    if (b) this.world.removeRigidBody(b);
    c.body = -1; c.phase = 'arm';
    const a = this.armLoad; a[0] = k; a[1] = bx; a[2] = by; a[3] = bz;
    this.updateMass();
  }

  /** Moves the held cargo to body point (bx, by, bz); `deck` marks it latched on the deck. */
  armMove(bx: number, by: number, bz: number, deck = false): void {
    const a = this.armLoad;
    if (a[0] < 0) return;
    a[1] = bx; a[2] = by; a[3] = bz;
    this.cargo[a[0]]!.phase = deck ? 'deck' : 'arm';
    this.updateMass();
  }

  /** Sets the held cargo down on the ground under its current position; returns its index (-1 none). */
  armRelease(): number {
    const a = this.armLoad, k = a[0];
    if (k < 0) return -1;
    const c = this.cargo[k]!, p = this.p3;
    this.toWorld(a[1], a[2], a[3], p);
    c.x = p.x; c.z = p.z; c.yaw = this.pose.yaw; c.y = this.ground.heightAt(p.x, p.z) + PhysicsWorld.restY(c.type); c.phase = 'ground';
    a[0] = -1;
    this.placeCargo(c);
    this.updateMass();
    return k;
  }

  /** Index of the cargo held by the arm kit (-1 none). */
  armCargo(): number { return this.armLoad[0]; }

  private stepLift(): void {
    const lf = this.lift, sp = LIFT.speed * DT;
    const toward = (a: number, b: number): number => a + Math.max(-sp, Math.min(sp, b - a));
    if (lf.carried >= 0) {
      const s1 = toward(lf.s, lf.target), lowering = s1 > lf.s;
      if (s1 !== lf.s) { lf.s = s1; this.updateCarried(); }
      if (lowering) {
        const c = this.cargo[lf.carried]!, p = this.p3;
        // touchdown at whichever skid end meets the ground first (on a slope the low end lands before the centre)
        const ay = PhysicsWorld.moduleAxisY(lf.s), hl = CARGO_TYPES[c.type]!.length / 2;
        let clear = Infinity;
        for (const ex of [-hl, 0, hl]) { this.toWorld(ex, ay, 0, p); clear = Math.min(clear, p.y - MOD_R - LIFT.skidH - this.ground.heightAt(p.x, p.z)); }
        if (clear <= 0) {
          const k = lf.carried, Wm = CARGO_TYPES[c.type]!.mass * ENV.g;
          this.unmerge('ground');
          lf.pinned = k; lf.unloading = true; lf.sZero = lf.s + Wm / LIFT.liftK; lf.force = Wm;
          this.emit(k, 'contact', 'touchdown');
        }
      }
      return;
    }
    if (lf.pinned >= 0) {
      const c = this.cargo[lf.pinned]!, Wm = CARGO_TYPES[c.type]!.mass * ENV.g;
      let s1 = toward(lf.s, lf.target);
      if (!lf.unloading && s1 > lf.sZero) s1 = lf.sZero;
      lf.s = s1;
      lf.force = Math.max(0, Math.min(Wm, LIFT.liftK * (lf.sZero - s1)));
      if (!lf.unloading && lf.force >= Wm) {
        const k = lf.pinned;
        this.merge(k);
        this.emit(k, 'lifted', `${(Wm / 1000).toFixed(1)} kN on the carriage`);
      } else if (lf.unloading && lf.force <= 0) {
        const k = lf.pinned;
        lf.pinned = -1; lf.unloading = false; lf.target = lf.s;
        this.emit(k, 'lowered', 'module on its skids');
        this.emit(k, 'released', 'pins retracted');
      } else if (lf.force > 0) {
        const p = this.p3;
        this.toWorld(0, G.deckUnderY - lf.s, 0, p);
        this.ext.push(0, -lf.force, 0, p.x, p.y, p.z);
      }
      return;
    }
    let s1 = toward(lf.s, lf.target);
    if (s1 > lf.s) {
      const k = this.padUnder();
      if (k >= 0) {
        const sPad = G.deckUnderY - this.padTopBodyY(k);
        if (s1 >= sPad) {
          s1 = Math.max(lf.s, sPad);
          if (!lf.miss) {
            const ok = Math.abs(lf.dx) <= LIFT.captureAxial && Math.abs(lf.dz) <= LIFT.captureLat && Math.abs(lf.dyaw) <= LIFT.captureYaw;
            const detail = `dx ${(lf.dx * 1000).toFixed(0)} mm, dz ${(lf.dz * 1000).toFixed(0)} mm, dyaw ${(lf.dyaw * 180 / Math.PI).toFixed(2)} deg`;
            if (ok) { lf.pinned = k; lf.sZero = s1; lf.target = s1; lf.force = 0; this.emit(k, 'pins', detail); }
            else { lf.miss = true; lf.target = s1; this.emit(k, 'miss', detail); }
          }
        }
      }
    } else if (s1 < lf.s) lf.miss = false;
    lf.s = s1;
  }

  /** Index of the grounded belly cargo whose pad is under the carriage, or -1; sets the window offsets. */
  private padUnder(): number {
    const p = this.p3, lf = this.lift;
    for (let k = 0; k < this.cargo.length; k++) {
      const c = this.cargo[k]!, T = CARGO_TYPES[c.type]!;
      if (c.phase !== 'ground' || T.handling !== 'belly') continue;
      this.toBody(c.x, c.y, c.z, p);
      if (Math.abs(p.x) > T.length / 2 || Math.abs(p.z) > MOD_R) continue;
      let dy = wrapPi(c.yaw - this.pose.yaw);
      if (dy > Math.PI / 2) dy -= Math.PI; else if (dy < -Math.PI / 2) dy += Math.PI;
      lf.dx = p.x; lf.dz = p.z; lf.dyaw = dy;
      return k;
    }
    return -1;
  }

  private padTopBodyY(k: number): number {
    const c = this.cargo[k]!, p = this.p3;
    this.toBody(c.x, c.y - AXIS_PARKED + PAD_TOP, c.z, p);
    return p.y;
  }

  private placeCargo(c: CargoState): void {
    const R = this.R, T = CARGO_TYPES[c.type]!;
    const b = this.world.createRigidBody(R.RigidBodyDesc.fixed().setTranslation(c.x, c.y, c.z).setRotation(qfromYPR(q4(), c.yaw, 0, 0)));
    this.world.createCollider(R.ColliderDesc.cuboid(T.length / 2, T.handling === 'arm' ? T.height / 2 : MOD_R, T.width / 2), b);
    c.body = b.handle;
  }

  private merge(k: number): void {
    const c = this.cargo[k]!, T = CARGO_TYPES[c.type]!, lf = this.lift;
    const fixed = this.world.getRigidBody(c.body);
    if (fixed) this.world.removeRigidBody(fixed);
    c.body = -1; c.phase = 'carried';
    lf.carried = k; lf.pinned = -1; lf.unloading = false; lf.force = CARGO_TYPES[c.type]!.mass * ENV.g; // the carriage keeps going to the commanded target
    const col = this.R.ColliderDesc.cuboid(T.length / 2, MOD_R, T.width / 2).setDensity(0).setTranslation(0, PhysicsWorld.moduleAxisY(lf.s), 0);
    this.moduleH = this.world.createCollider(col, this.body).handle;
    this.updateCarried();
  }

  /** Detaches the carried module as a fixed body at its current pose (on the ground or held by a port). */
  unmerge(phase: CargoPhase): number {
    const lf = this.lift, k = lf.carried;
    if (k < 0) return -1;
    const c = this.cargo[k]!, p = this.p3;
    this.toWorld(0, PhysicsWorld.moduleAxisY(lf.s), 0, p);
    c.x = p.x; c.z = p.z; c.yaw = this.pose.yaw;
    c.y = phase === 'ground' ? this.ground.heightAt(p.x, p.z) + AXIS_PARKED : p.y;
    c.phase = phase;
    const col = this.world.getCollider(this.moduleH);
    if (col) this.world.removeCollider(col, true);
    this.moduleH = -1;
    lf.carried = -1;
    this.placeCargo(c);
    this.updateMass();
    return k;
  }

  private updateCarried(): void {
    const col = this.world.getCollider(this.moduleH);
    if (col) col.setTranslationWrtParent({ x: 0, y: PhysicsWorld.moduleAxisY(this.lift.s), z: 0 });
    this.updateMass();
  }

  private updateMass(apply = true): void {
    const mb = MASS_BASE, k = this.lift.carried;
    let m = mb.mass, cx = mb.com[0], cy = mb.com[1], cz = mb.com[2], ix = mb.inertia[0], iy = mb.inertia[1], iz = mb.inertia[2];
    if (k >= 0) {
      const T = CARGO_TYPES[this.cargo[k]!.type]!, M = T.mass, my = PhysicsWorld.moduleAxisY(this.lift.s);
      const tot = m + M, Cx = (m * cx) / tot, Cy = (m * cy + M * my) / tot, Cz = (m * cz) / tot;
      const r = MOD_R, l = T.length;
      const mix = T.shape === 'cylinder' ? (M * r * r) / 2 : (M * (T.width ** 2 + T.height ** 2)) / 12;
      const miy = T.shape === 'cylinder' ? (M * (3 * r * r + l * l)) / 12 : (M * (l * l + T.width ** 2)) / 12;
      const miz = T.shape === 'cylinder' ? (M * (3 * r * r + l * l)) / 12 : (M * (l * l + T.height ** 2)) / 12;
      ix = ix + m * ((cy - Cy) ** 2 + (cz - Cz) ** 2) + mix + M * ((my - Cy) ** 2 + Cz ** 2);
      iy = iy + m * ((cx - Cx) ** 2 + (cz - Cz) ** 2) + miy + M * (Cx ** 2 + Cz ** 2);
      iz = iz + m * ((cx - Cx) ** 2 + (cy - Cy) ** 2) + miz + M * (Cx ** 2 + (my - Cy) ** 2);
      m = tot; cx = Cx; cy = Cy; cz = Cz;
    }
    const a = this.armLoad;
    if (a[0] >= 0) {
      const T = CARGO_TYPES[this.cargo[a[0]]!.type]!, M = T.mass, px = a[1], py = a[2], pz = a[3];
      const tot = m + M, Cx = (m * cx + M * px) / tot, Cy = (m * cy + M * py) / tot, Cz = (m * cz + M * pz) / tot;
      const bx = (M * (T.height ** 2 + T.width ** 2)) / 12, by = (M * (T.length ** 2 + T.width ** 2)) / 12, bz = (M * (T.length ** 2 + T.height ** 2)) / 12;
      ix += m * ((cy - Cy) ** 2 + (cz - Cz) ** 2) + bx + M * ((py - Cy) ** 2 + (pz - Cz) ** 2);
      iy += m * ((cx - Cx) ** 2 + (cz - Cz) ** 2) + by + M * ((px - Cx) ** 2 + (pz - Cz) ** 2);
      iz += m * ((cx - Cx) ** 2 + (cy - Cy) ** 2) + bz + M * ((px - Cx) ** 2 + (py - Cy) ** 2);
      m = tot; cx = Cx; cy = Cy; cz = Cz;
    }
    this.comNB[0] = cx; this.comNB[1] = cy; this.comNB[2] = cz;
    // counterbalance packs: same mass, moved CoM (their own inertia change about the CoM is small and left out)
    const B = this.ballast;
    cx += (BAL.mass * B.x) / m; cz += (BAL.mass * B.z) / m; B.ax = B.x; B.az = B.z;
    if (apply) this.body.setAdditionalMassProperties(m, { x: cx, y: cy, z: cz }, { x: ix, y: iy, z: iz }, { x: 0, y: 0, z: 0, w: 1 }, true);
    this.mass = m;
    this.rover.setMass(m);
  }

  /** World pose of a cargo item (follows the rover while carried). */
  cargoPose(k: number, out: { x: number; y: number; z: number; yaw: number }): void {
    const c = this.cargo[k]!;
    if (c.phase === 'carried') {
      this.toWorld(0, PhysicsWorld.moduleAxisY(this.lift.s), 0, this.p3);
      out.x = this.p3.x; out.y = this.p3.y; out.z = this.p3.z; out.yaw = this.pose.yaw;
    } else if (c.phase === 'arm' || c.phase === 'deck') {
      const a = this.armLoad;
      this.toWorld(a[1], a[2], a[3], this.p3);
      out.x = this.p3.x; out.y = this.p3.y; out.z = this.p3.z; out.yaw = this.pose.yaw;
    } else { out.x = c.x; out.y = c.y; out.z = c.z; out.yaw = c.yaw; }
  }

  // ---- collision geometry near the rover --------------------------------------------------------------------

  private buildPatch(x: number, z: number): void {
    const sp = WORLDP.spacing, n = PATCH_CELLS, half = (n * sp) / 2;
    const cx = Math.round(x / sp) * sp, cz = Math.round(z / sp) * sp;
    const h = new Float32Array((n + 1) * (n + 1));
    for (let ix = 0; ix <= n; ix++) for (let iz = 0; iz <= n; iz++) h[iz + ix * (n + 1)] = this.ground.heightAt(cx - half + ix * sp, cz - half + iz * sp);
    const old = this.patch[2] >= 0 ? this.world.getCollider(this.patch[2]) : null;
    if (old) this.world.removeCollider(old, false);
    const desc = this.R.ColliderDesc.heightfield(n, n, h, { x: n * sp, y: 1, z: n * sp }).setTranslation(cx, 0, cz);
    this.patch = [cx, cz, this.world.createCollider(desc).handle];
  }

  private refreshRocks(): void {
    const P = this.pose, buf = this.rockBuf;
    const n = this.ground.rocksNear(P.x, P.z, ROCK_RANGE, buf);
    const keep = new Set<string>();
    for (let k = 0; k < n; k++) {
      const x = buf[4 * k]!, y = buf[4 * k + 1]!, z = buf[4 * k + 2]!, r = buf[4 * k + 3]!;
      if (y + r - this.ground.heightAt(x, z) < ROCK_MIN_PROUD) continue;
      const key = `${x.toFixed(2)},${z.toFixed(2)}`;
      keep.add(key);
      if (!this.rockCols.has(key)) this.rockCols.set(key, this.world.createCollider(this.R.ColliderDesc.ball(r).setTranslation(x, y, z)).handle);
    }
    for (const [key, h] of this.rockCols) {
      if (keep.has(key)) continue;
      const c = this.world.getCollider(h);
      if (c) this.world.removeCollider(c, false);
      this.rockCols.delete(key);
    }
  }

  /** Ray down onto the Rapier geometry (tests and LiDAR). Returns the hit height or NaN. */
  castDown(x: number, z: number, from = 1000): number {
    // a hair of tilt (1 mm per km): exactly vertical rays miss about 1 in 9 heightfield hits in this Rapier build
    const ray = new this.R.Ray({ x, y: from, z }, { x: 1e-6, y: -1, z: 1e-6 });
    const hit = this.world.castRay(ray, 2 * from, true, undefined, undefined, undefined, this.body);
    return hit ? from - hit.timeOfImpact : NaN;
  }

  // ---- determinism ------------------------------------------------------------------------------------------

  snapshot(): PhysSnapshot {
    return {
      tick: this.tick, rapier: this.world.takeSnapshot(), rover: this.rover.snapshot(), lift: { ...this.lift },
      cargo: this.cargo.map((c) => ({ ...c })), patch: [...this.patch], rocks: [...this.rockCols.entries()],
      body: this.bodyH, module: this.moduleH, acc: [...this.acc], arm: [...this.armLoad], tip: this.pose.tip,
      ballast: [this.ballast.x, this.ballast.z, this.ballast.tx, this.ballast.tz, +this.ballast.auto, this.ballast.ax, this.ballast.az],
    };
  }

  restore(s: PhysSnapshot): void {
    this.world.free();
    this.world = this.R.World.restoreSnapshot(s.rapier);
    this.world.timestep = DT;
    this.bodyH = s.body;
    this.body = this.world.getRigidBody(s.body);
    this.moduleH = s.module;
    this.tick = s.tick;
    this.rover.restore(s.rover);
    Object.assign(this.lift, s.lift);
    this.cargo.length = 0;
    for (const c of s.cargo) this.cargo.push({ ...c });
    this.patch = [...s.patch];
    this.rockCols.clear();
    for (const [k, h] of s.rocks) this.rockCols.set(k, h);
    this.acc[0] = s.acc[0]; this.acc[1] = s.acc[1]; this.acc[2] = s.acc[2];
    for (let i = 0; i < 4; i++) this.armLoad[i] = s.arm[i]!;
    const B = this.ballast, sb = s.ballast;
    B.x = sb[0]; B.z = sb[1]; B.tx = sb[2]; B.tz = sb[3]; B.auto = sb[4] === 1;
    this.updateMass(false); // the snapshot already holds the body's mass properties
    B.ax = sb[5]; B.az = sb[6]; // the offset the body actually carries (updateMass(false) reset it)
    this.readPose();
    this.pose.tip = s.tip;
  }

  hash(h: Hasher = new Hasher()): Hasher {
    const P = this.pose;
    h.f64(P.x).f64(P.y).f64(P.z).f64(P.qx).f64(P.qy).f64(P.qz).f64(P.qw).f64(P.vx).f64(P.vy).f64(P.vz).f64(P.wx).f64(P.wy).f64(P.wz);
    h.arr(this.rover.W).arr(this.rover.omega).f64(this.rover.link.rho).f64(this.lift.s).u32(this.tick).arr(this.armLoad).f64(this.ballast.x).f64(this.ballast.z);
    return h;
  }
}
