// Systems: everything that runs beside the vehicle dynamics, stepped in a fixed order each tick: sun, health (faults
// and their effects), comms, electrical loads, power dock, rover power, thermal, sensors, scout, arm. Faults reach
// the physics and the subsystems only through the Health effects, so an injected fault and its detection read the
// same everywhere. Every step takes any dt: the executive runs parked periods (night park) as 60 s macro-steps with
// the physics frozen.
import type { Bus } from '../core/bus.ts';
import type { SimEvents } from '../core/events.ts';
import { Hasher } from '../core/hash.ts';
import type { RngStreams } from '../core/rng.ts';
import { CM } from '../params/comms.ts';
import { LOAD } from '../params/power.ts';
import { TH } from '../params/thermal.ts';
import { DOCKP } from '../params/power.ts';
import { L as LIFT } from '../params/vehicle.ts';
import type { PhysicsWorld } from '../physics/physworld.ts';
import type { Site, XZ } from '../physics/terrain.ts';
import { Arm } from './arm.ts';
import { Comms } from './comms.ts';
import { PowerDock } from './dock.ts';
import { Ports } from './port.ts';
import { Health } from './health.ts';
import { LD, PowerSystem } from './power.ts';
import { Scout } from './scout.ts';
import { Sensors } from './sensors.ts';
import { Sun } from './sun.ts';
import { NB, NH, NL, NV, Thermal } from './thermal.ts';

/** Wheel index of each hub-motor thermal node (FL, FR, RL, RR). */
export const HUB_WHEEL = [0, 1, 4, 5] as const;

/** What the executive sets for the systems each tick. */
export interface SystemsInput {
  /** avionics in low-power sleep (parked on the dock at night) */
  sleep: boolean;
  lidarOn: boolean;
  cameraOn: boolean;
  /** where the scout should head in lead mode */
  scoutGoal: XZ | null;
}

export class Systems<C> {
  readonly sun: Sun;
  readonly health: Health;
  readonly comms: Comms<C>;
  readonly power: PowerSystem;
  readonly dock: PowerDock;
  readonly thermal: Thermal;
  readonly sensors: Sensors;
  readonly scout: Scout;
  readonly arm: Arm;
  readonly ports: Ports;
  readonly input: SystemsInput = { sleep: false, lidarOn: true, cameraOn: true, scoutGoal: null };
  /** operator commands the link delivered this tick; E-stops that arrived (local radio or watchdog) */
  readonly delivered: C[] = [];
  estops = 0;
  /** rover coupler offset from the dock pad coupler (m; Infinity off the pad) */
  dockOffset = Infinity;
  /** lift drive power (W) */
  liftW = 0;
  readonly mast = { x: 0, y: 0, z: 0 };
  private liftS = 0;
  private readonly phys: PhysicsWorld;
  private readonly site: Site;

  constructor(phys: PhysicsWorld, site: Site, streams: RngStreams, bus: Bus<SimEvents> | null = null, dayS?: number) {
    this.phys = phys; this.site = site;
    this.sun = new Sun(dayS);
    this.health = new Health(streams.get('faults'), bus);
    this.comms = new Comms<C>(streams.get('comms'), bus);
    this.power = new PowerSystem(bus);
    this.dock = new PowerDock(bus);
    this.thermal = new Thermal(bus);
    this.sensors = new Sensors(streams.get('sensors'));
    this.scout = new Scout();
    this.arm = new Arm(bus);
    this.ports = new Ports(site, bus);
    const p = phys.pose;
    this.sensors.fix(p.x, p.z, p.yaw);
    this.liftS = phys.lift.s;
  }

  /** Rover is standing (for docking, the arm and fault symptoms). */
  stopped(): boolean { return Math.abs(this.phys.pose.speed) < 0.05 && Math.abs(this.phys.pose.yawRate) < 0.02; }

  step(t: number, dt: number): void {
    const phys = this.phys, pose = phys.pose, rover = phys.rover, inp = this.input;
    const sun = this.sun.update(t);
    const stopped = this.stopped();
    // health and effects
    const fx = this.health.step(t, dt, {
      moving: !stopped, lifting: Math.abs(phys.lift.target - phys.lift.s) > 1e-3, docked: this.dock.coupled, carrying: phys.lift.carried >= 0,
    });
    rover.wheelState.set(fx.wheelState);
    for (let i = 0; i < 6; i++) rover.torqueScale[i] = fx.torqueScale[i]!;
    for (let h = 0; h < 4; h++) {
      const w = HUB_WHEEL[h];
      rover.torqueScale[w] = rover.torqueScale[w]! * this.thermal.hubDerate(h);
      this.thermal.louverStuck[NH + h] = fx.hubCoolFail[h] ? TH.hubEmisCold : NaN;
    }
    const bat = this.power.bat;
    for (let s = 0; s < 4; s++) {
      const want = fx.stringOpen[s] ? 0 : 1;
      if (bat.closed[s] !== want) this.power.setContactor(s, !!want, want ? 'string fault cleared' : 'string fault: contactors opened');
    }
    this.thermal.heaterOk.fill(fx.heatersOk ? 1 : 0);
    this.thermal.louverStuck[NV] = fx.vaultLouverStuck;
    this.thermal.louverStuck[NB] = fx.batLouverOpen ? 1 : NaN;
    this.thermal.coverStuck = fx.coverStuck;
    this.comms.radioOk = fx.radioOk; this.comms.hbOk = fx.hbOk; this.comms.eslOk = fx.eslOk;
    this.dock.couplerOk = fx.couplerOk;
    this.sensors.imuOk = fx.imuOk; this.sensors.sunOk = fx.sunOk; this.sensors.encOk.set(fx.encOk);
    // comms (antenna mast over the rover)
    const g = phys.ground;
    this.mast.x = pose.x; this.mast.z = pose.z; this.mast.y = g.heightAt(pose.x, pose.z) + CM.mastHeight;
    this.delivered.length = 0;
    this.estops = this.comms.step(t, dt, g, this.mast, this.site.relay, this.delivered);
    // electrical loads
    const surv = this.power.survival, lw = this.power.loadW;
    const ds = Math.abs(phys.lift.s - this.liftS);
    this.liftS = phys.lift.s;
    this.liftW = fx.busDown ? 0 : LIFT.hotelW + (Math.abs(phys.lift.force) * ds) / dt / LIFT.eff;
    lw[LD.drive] = fx.busDown ? 0 : rover.elecW + 4 * LOAD.driveIdlePerHub;
    lw[LD.avionics] = surv ? LOAD.survivalVault : inp.sleep ? LOAD.sleepAvionics : LOAD.avionics;
    lw[LD.lidar] = inp.lidarOn && fx.lidarOk && !surv ? LOAD.lidar : 0;
    lw[LD.camera] = inp.cameraOn && fx.camOk && !surv ? LOAD.camera : 0;
    lw[LD.comms] = LOAD.comms;
    lw[LD.lift] = this.liftW;
    lw[LD.arm] = fx.busDown ? 0 : this.arm.powerW;
    lw[LD.heaters] = this.thermal.heaterTotal() + this.thermal.edsPower();
    // power dock (coupler under the rover centre when it stands on the pad) and the rover pack
    const dx = pose.x - this.site.dock.x, dz = pose.z - this.site.dock.z, off = Math.sqrt(dx * dx + dz * dz);
    this.dockOffset = stopped && off <= DOCKP.couplerTol * 3 ? off : Infinity;
    let busW = 0;
    for (let i = 0; i < lw.length; i++) busW += Math.max(0, lw[i]!);
    const dockW = this.dock.step(dt, sun, this.dockOffset, this.power.room(), busW);
    const solarW = this.power.solarAvail(dt, sun.fluxVert);
    this.power.step(dt, dockW, solarW);
    // thermal: electronics heat in the vault, pack heat, hub losses, camera / vision box
    const th = this.thermal;
    th.survival = this.power.survival;
    th.Q[NV] = lw[LD.avionics]! + lw[LD.comms]! + lw[LD.camera]!;
    th.Q[NB] = bat.heatW;
    for (let h = 0; h < 4; h++) th.Q[NH + h] = rover.heatW[HUB_WHEEL[h]]!;
    th.Q[NL] = lw[LD.lidar]!;
    th.motion(Math.abs(pose.speed) * dt, !stopped);
    th.step(dt, sun, this.sun.dayS);
    // navigation sensors, scout, arm
    this.sensors.step(t, dt, pose, rover, sun.day);
    this.scout.step(t, dt, g, pose, inp.scoutGoal);
    this.arm.step(dt, phys, stopped);
    this.ports.step(dt, phys);
  }

  snapshot(): SystemsSnapshot {
    return {
      health: this.health.snapshot(), comms: this.comms.snapshot(), power: this.power.snapshot(), dock: this.dock.snapshot(),
      thermal: this.thermal.snapshot(), sensors: this.sensors.snapshot(), scout: this.scout.snapshot(), arm: this.arm.snapshot(), ports: this.ports.snapshot(),
      misc: [this.estops, this.dockOffset, this.liftW, this.liftS, +this.input.sleep, +this.input.lidarOn, +this.input.cameraOn],
      scoutGoal: this.input.scoutGoal ? { ...this.input.scoutGoal } : null, delivered: this.delivered.slice() as unknown[],
    };
  }

  restore(s: SystemsSnapshot): void {
    this.health.restore(s.health); this.comms.restore(s.comms as ReturnType<Comms<C>['snapshot']>); this.power.restore(s.power);
    this.dock.restore(s.dock); this.thermal.restore(s.thermal); this.sensors.restore(s.sensors); this.scout.restore(s.scout); this.arm.restore(s.arm); this.ports.restore(s.ports);
    const m = s.misc;
    this.estops = m[0]!; this.dockOffset = m[1]!; this.liftW = m[2]!; this.liftS = m[3]!;
    this.input.sleep = !!m[4]; this.input.lidarOn = !!m[5]; this.input.cameraOn = !!m[6];
    this.input.scoutGoal = s.scoutGoal ? { ...s.scoutGoal } : null;
    this.delivered.length = 0; this.delivered.push(...(s.delivered as C[]));
  }

  hash(h: Hasher = new Hasher()): Hasher {
    return h.arr(this.power.snapshot()).arr(this.thermal.snapshot()).arr(this.dock.snapshot()).arr(this.health.snapshot())
      .arr(this.sensors.snapshot()).arr(this.scout.snapshot())
      .arr(this.arm.snapshot()).arr(this.ports.snapshot()).arr(this.comms.snapshot().s);
  }
}

export interface SystemsSnapshot {
  health: number[]; comms: ReturnType<Comms<unknown>['snapshot']>; power: number[]; dock: number[]; thermal: number[]; sensors: number[];
  scout: number[]; arm: number[]; ports: number[]; misc: number[]; scoutGoal: XZ | null; delivered: unknown[];
}
