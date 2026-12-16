// The executive: one command bus, one mode lattice, one mission state machine. Each tick it takes the commands that
// arrived over the link, refreshes the read-only World, resolves the mode, runs the mission HSM when the mode lets
// it, senses (camera hazards, scan-match, fiducials) and writes one DriveCmd. Nothing else commands the actuators.
import type { Bus } from '../core/bus.ts';
import type { SimEvents } from '../core/events.ts';
import { Hasher } from '../core/hash.ts';
import type { Rng } from '../core/rng.ts';
import { clamp, wrapPi } from '../core/vec.ts';
import { CARGO_TYPES } from '../params/cargo.ts';
import { MI } from '../params/mission.ts';
import { BAT, POWER_DERIVED } from '../params/power.ts';
import { D, G, L as LIFT, P as PT } from '../params/vehicle.ts';
import type { PhysicsWorld } from '../physics/physworld.ts';
import type { DriveCmd } from '../physics/rover.ts';
import type { Site } from '../physics/terrain.ts';
import type { Systems } from '../systems/index.ts';
import { inLens } from '../systems/optics.ts';
import { nightPlan } from '../systems/power.ts';
import { type Command, type MissionId, type Source, check, describe, missionDef, preOf } from './commands.ts';
import { Hsm, type StateDef } from './hsm.ts';
import { haul, nextCargo, program, toDock, type Task, rechargeAndResume } from './missions.ts';
import { type ModeId, resolveMode } from './modes.ts';
import {
  type Box, Frame, type Follow, followLine, followPath, governSpeed, guardAhead, HazardMap, type Line, type LineErr, Mixer, pathBlocked, planPath, siteBoxes, TargetFilter,
} from './nav.ts';
import { newWorld, type World } from './world.ts';
import { W } from '../params/world.ts';

export interface Result { accepted: boolean; reason: string }

type Target = 'cargo' | 'port' | 'dock';

/** Mission run data: plain values only, so the whole thing snapshots as JSON. */
interface Run {
  startTime: number; initialLoadJ: number; pathM: number; lastX: number; lastZ: number;
  prog: Task[]; pc: number;
  k: number; j: number;
  path: number[]; pathI: number; gx: number; gz: number; legDist: number; legTurn: number; leadLen: number; legV: number; legOdo: number; injected: boolean; replans: number;
  retries: number; stuck: number; backS: number;
  target: Target; lx: number; lz: number; ux: number; uz: number; sGoal: number;
  timer: number; nightSeen: boolean; minSoc: number;
  markX: number; markZ: number; odo: number;
}

const newRun = (): Run => ({
  startTime: 0, initialLoadJ: 0, pathM: 0, lastX: 0, lastZ: 0,
  prog: [], pc: -1, k: -1, j: -1, path: [], pathI: 0, gx: 0, gz: 0, legDist: 0, legTurn: 0, leadLen: 0, legV: 1, legOdo: 0, injected: false, replans: 0,
  retries: 0, stuck: 0, backS: 0, target: 'cargo', lx: 0, lz: 0, ux: 1, uz: 0, sGoal: 0, timer: 0, nightSeen: false, minSoc: 1,
  markX: 0, markZ: 0, odo: 0,
});

export class Executive {
  readonly world: World;
  readonly hsm: Hsm<Executive>;
  readonly hazards = new HazardMap();
  readonly tf = new TargetFilter();
  readonly mixer = new Mixer();
  readonly frame = new Frame();
  readonly drive: DriveCmd = { vL: 0, vR: 0, accel: D.accelLon, brake: true, estop: false };
  /** the last report a mission wrote (M7 dead-reckoning error, NP minimum SoC, ...) */
  report: Record<string, number | string | boolean> = {};
  mission = ''; note = '';
  estop = false; safeReason = ''; held = false;
  manualV = 0; manualW = 0; manualUntil = -Infinity;
  mode: ModeId = 'idle'; modeReason = '';
  scanMatch = true;
  /** low-passed tip margin (rad) */
  tipF = 1;
  /** real sun: the executive starts night park on its own when the sunset clock says so */
  autoNight = false;
  run: Run = newRun();
  /** this tick's request from the mission HSM */
  v = 0; w = 0;
  /** the scripted follower's (v, w) from the last followPath call and the exec time it was computed at (read by ai/expert) */
  expertV = 0; expertW = 0; expertT = -1;
  /** learned-driver action (speed fraction, curvature fraction) that replaces the scripted follower's (v, w) while set; null = scripted */
  actionOverride: ArrayLike<number> | null = null;
  /** obstacle guard: free distance (m) ahead of the front wheels on the arc being driven (Infinity = clear) */
  guardFree = Infinity;
  t = 0;
  private nextScan = 0; private nextMatch = 0; private nextCheck = 0;
  readonly fol: Follow = { kappa: 0, remain: 0, i: 0, cte: 0 };
  private readonly le: LineErr = { s: 0, lat: 0, dyaw: 0, kappa: 0 };
  private readonly tmp = { a: 0, b: 0 };
  private readonly boxes: Box[] = [];

  readonly phys: PhysicsWorld; readonly sys: Systems<Command>; readonly site: Site;
  readonly bus: Bus<SimEvents> | null; private readonly rng: Rng;

  constructor(phys: PhysicsWorld, sys: Systems<Command>, site: Site, rng: Rng, bus: Bus<SimEvents> | null = null) {
    this.phys = phys; this.sys = sys; this.site = site; this.rng = rng; this.bus = bus;
    this.world = newWorld(sys.health.fx);
    this.hsm = new Hsm<Executive>('mission', missionStates(), 'idle', 'failed', bus);
    this.fill();
  }

  // ---------------------------------------------------------------- commands

  /** The one command entry point. */
  submit(c: Command, source: Source = 'operator'): Result {
    const sys = this.sys, t = this.t;
    if (c.kind === 'estop') {
      if (source === 'operator' || source === 'local') { sys.comms.sendEstop(t); return this.answer(c, source, true, 'E-stop sent on the dedicated radio'); }
      this.latchEstop(source); return this.answer(c, source, true, 'E-stop latched');
    }
    if (c.kind === 'fault') {
      if (source !== 'judge' && source !== 'local') return this.answer(c, source, false, 'faults are injected from the judge console only');
      const r = c.op === 'inject' ? sys.health.inject(c.id, c.inst) : sys.health.repair(c.id, c.inst);
      return this.answer(c, source, r.accepted, r.reason);
    }
    this.fill();
    const bad = check(preOf(c), this.world);
    if (bad) return this.answer(c, source, false, bad.text);
    if (source === 'operator') {
      const r = sys.comms.send(t, c);
      if (c.kind !== 'drive') this.bus?.emit('command', { name: describe(c), source, accepted: r.accepted, reason: r.reason });
      return r;
    }
    return this.apply(c, source);
  }

  private answer(c: Command, source: string, accepted: boolean, reason: string): Result {
    if (!accepted || c.kind !== 'drive') this.bus?.emit('command', { name: describe(c), source, accepted, reason });
    return { accepted, reason };
  }

  /** A command arriving over the link: preconditions are checked again against the rover's own world. */
  private arrive(c: Command): void {
    this.fill();
    const bad = check(preOf(c), this.world);
    if (bad) { this.answer(c, 'link', false, `refused on arrival: ${bad.text}`); return; }
    this.apply(c, 'link');
  }

  private apply(c: Command, source: string): Result {
    const sys = this.sys, phys = this.phys, t = this.t;
    switch (c.kind) {
      case 'drive': {
        const vmax = phys.lift.carried >= 0 ? D.speedLoaded : D.speedEmpty;
        this.manualV = clamp(c.v, -vmax, vmax); this.manualW = clamp(c.w, -1, 1); this.manualUntil = t + MI.manualTimeout;
        return this.answer(c, source, true, 'drive');
      }
      case 'stop':
        this.manualUntil = -Infinity; this.manualV = 0; this.manualW = 0;
        if (this.mission) this.endMission('abort', 'stopped by the operator');
        return this.answer(c, source, true, 'stopping');
      case 'reset':
        this.estop = false; this.safeReason = ''; sys.comms.resetWatchdog(t);
        this.bus?.emit('estop', { latched: false, source });
        return this.answer(c, source, true, 'reset: E-stop and safe stop cleared');
      case 'mission': return this.startMission(c.id, source);
      case 'abort': this.endMission('abort', `aborted by ${source}`); return this.answer(c, source, true, 'mission aborted');
      case 'hold': this.held = true; return this.answer(c, source, true, 'mission on hold');
      case 'resume': this.held = false; return this.answer(c, source, true, 'mission resumed');
      case 'lift': phys.setLiftTarget(c.s); return this.answer(c, source, true, `lift to ${phys.lift.target.toFixed(2)} m`);
      case 'arm': {
        const r = c.op === 'pick' ? sys.arm.pick(phys, this.nearestArmCargo()) : sys.arm.place(phys);
        return this.answer(c, source, r.accepted, r.reason);
      }
      case 'survival': sys.power.survivalCmd = c.mode; return this.answer(c, source, true, `survival ${c.mode}`);
      case 'maint': {
        if (c.op === 'cancel') { const r = sys.health.cancelSwap(); return this.answer(c, source, r.accepted, r.reason); }
        if (this.mission && !this.held) return this.answer(c, source, false, 'a mission is running: hold or abort it first');
        const r = sys.health.startSwap(c.key ?? '', sys.stopped(), sys.dock.coupled);
        return this.answer(c, source, r.accepted, r.reason);
      }
      case 'covers': { const r = sys.thermal.setCovers(c.mode); return this.answer(c, source, r.accepted, r.reason); }
      case 'eds': { const r = sys.thermal.startEds(); return this.answer(c, source, r.accepted, r.reason); }
      default: return this.answer(c, source, false, 'unhandled');
    }
  }

  private nearestArmCargo(): number {
    let best = -1, d = Infinity;
    this.phys.cargo.forEach((c, k) => {
      if (CARGO_TYPES[c.type]!.handling !== 'arm' || c.phase !== 'ground') return;
      const e = Math.hypot(c.x - this.phys.pose.x, c.z - this.phys.pose.z);
      if (e < d) { d = e; best = k; }
    });
    return best;
  }

  private latchEstop(source: string): void {
    if (!this.estop) this.bus?.emit('estop', { latched: true, source });
    this.estop = true;
    if (this.mission) this.endMission('abort', `E-stop (${source})`);
  }

  // ---------------------------------------------------------------- missions

  groundCargo(): string[] {
    return this.phys.cargo.filter((c) => c.phase === 'ground' && CARGO_TYPES[c.type]!.handling === 'belly').map((c) => c.id);
  }

  private startMission(id: MissionId, source: string): Result {
    const def = missionDef(id)!;
    const s = this.sys, w = this.world;
    let stranded = false;
    if (id === 'NP') {
      const plan = this.nightPlan();
      stranded = w.day ? plan.action === 'stranded-survival' : w.soc < MI.nightParkMinSoc;
    }
    this.run = newRun();
    this.run.prog = program(id, { site: this.site, x: s.sensors.x, z: s.sensors.z, ground: this.groundCargo(), stranded, docked: s.dock.coupled });
    this.run.minSoc = w.soc;
    this.run.startTime = this.t;
    this.run.initialLoadJ = s.power.outJ.reduce((a, b) => a + b, 0);
    this.run.lastX = this.phys.pose.x;
    this.run.lastZ = this.phys.pose.z;
    this.mission = id; this.held = false; this.note = def.title; this.report = { mission: id };
    this.bus?.emit('mission', { id, kind: 'start', reason: `${def.title} (${source})` });
    this.hsm.go(this, 'next', `start ${id}`, this.t);
    return { accepted: true, reason: `${id} started: ${def.title}` };
  }

  endMission(kind: 'done' | 'abort', reason: string): void {
    if (!this.mission) return;
    const id = this.mission;
    this.mission = ''; this.held = false; this.note = reason;
    this.sys.input.sleep = false;
    if (this.sys.power.survivalCmd === 'on' && this.hsm.state === 'strand') this.sys.power.survivalCmd = 'auto';
    this.v = 0; this.w = 0;
    this.report.elapsedS = this.t - this.run.startTime;
    this.report.pathM = this.run.pathM;
    this.report.loadKWh = (this.sys.power.outJ.reduce((a, b) => a + b, 0) - this.run.initialLoadJ) / 3.6e6;
    this.report.result = kind; this.report.reason = reason;
    this.bus?.emit('mission', { id, kind, reason });
    if (this.hsm.state !== 'idle') this.hsm.go(this, 'idle', reason, this.t);
  }

  nightPlan(): ReturnType<typeof nightPlan> {
    const s = this.sys, p = this.phys.pose, b = s.power.bat;
    const dist = Math.hypot(p.x - this.site.dock.x, p.z - this.site.dock.z) * 1.3;
    return nightPlan({
      energyJ: b.available(), capJ: Math.max(1, b.nClosed()) * POWER_DERIVED.stringCapacity.value,
      distToDock: dist, speed: (p.mass > 10000 ? D.speedLoaded : D.speedEmpty) * 0.6,
      toSunset: s.sun.timeToSunset(this.t), nightS: s.sun.nightLength(), marginS: MI.sunsetMargin,
    });
  }

  // ---------------------------------------------------------------- tick

  fill(): World {
    const w = this.world, s = this.sys, p = this.phys.pose, lf = this.phys.lift;
    w.t = this.t; w.mode = this.mode; w.modeReason = this.modeReason;
    w.mission = this.mission; w.state = this.hsm.state; w.note = this.note;
    w.estop = this.estop; w.safeReason = this.safeReason; w.held = this.held;
    w.x = s.sensors.x; w.z = s.sensors.z; w.yaw = s.sensors.yaw; w.speed = p.speed; w.tip = p.tip; w.pitch = p.pitch; w.roll = p.roll;
    w.stopped = s.stopped();
    w.carrying = lf.carried; w.pinned = lf.pinned; w.liftS = lf.s;
    w.soc = s.power.bat.soc(); w.survival = s.power.survival;
    w.day = s.sun.s.day; w.toSunset = s.sun.timeToSunset(this.t); w.toSunrise = s.sun.timeToSunrise(this.t);
    w.linked = s.comms.linked(); w.commsLost = s.comms.lost; w.docked = s.dock.coupled; w.dockOffset = s.dockOffset;
    w.armBusy = s.arm.busy(); w.armCargo = s.arm.cargo;
    const ground = this.phys.cargo.findIndex((c) => c.phase === 'ground' && CARGO_TYPES[c.type]!.handling === 'belly');
    w.nextCargo = ground; w.freePort = s.ports.free(); w.berthed = s.ports.berthed();
    return w;
  }

  /** One executive tick after the systems step. */
  step(t: number, dt: number): void {
    this.t = t;
    const s = this.sys, phys = this.phys, p = phys.pose;
    // Ground-truth XY path for review only. Include drift while stopped or held.
    if (this.mission) {
      this.run.pathM += Math.hypot(p.x - this.run.lastX, p.z - this.run.lastZ);
      this.run.lastX = p.x; this.run.lastZ = p.z;
    }
    if (s.estops > 0) this.latchEstop(s.comms.watchdog ? 'heartbeat watchdog' : 'E-stop radio');
    for (const c of s.delivered) this.arrive(c);
    this.frame.set(p.x, p.z, p.yaw, s.sensors.x, s.sensors.z, s.sensors.yaw);
    // tip margin for the speed governor, low-passed: braking hard on a momentary dip (a bump, a landing) is what tips it
    if (p.tip > -0.99) this.tipF += (p.tip - this.tipF) * Math.min(1, dt / MI.tipTau);
    const w = this.fill();
    const fx = w.fx;
    // safe-stop causes outside the mission machine
    if (s.ports.sealFailed) this.safeReason = 'port seal failed: hatch locked, inspect coupling before restart';
    if (!this.safeReason && fx.driveStop) this.safeReason = 'drive stopped by a fault response';
    if (!this.safeReason && Math.max(Math.abs(p.pitch), Math.abs(p.roll)) > MI.upsetTilt) this.safeReason = 'upset: tilt beyond the limit';
    // mode
    const strand = this.hsm.state === 'strand';
    const mode = resolveMode({
      estop: this.estop, safe: this.safeReason !== '', survival: s.power.survival,
      commsLost: s.comms.lost, manual: t < this.manualUntil, hold: this.held || fx.holdStop,
      nightpark: this.hsm.state === 'sleep' || strand, mission: this.mission !== '',
    });
    if (mode !== this.mode) {
      const why = mode === 'estop' ? 'E-stop latched' : mode === 'safe' ? this.safeReason : mode === 'survival' ? (s.power.survivalCmd === 'on' ? 'survival commanded (stranded or operator)' : 'pack below the survival threshold')
        : mode === 'hold' ? (this.held ? 'operator hold' : s.health.maint ? `maintenance: ${s.health.maint.lru} swap` : 'hold-stop fault response') : mode === 'commsloss' ? 'link lost while driving' : `${this.mode} -> ${mode}`;
      this.bus?.emit('mode', { from: this.mode, to: mode, reason: why });
      this.mode = mode; this.modeReason = why; w.mode = mode;
    }
    if (this.mission && (mode === 'estop' || mode === 'safe' || (mode === 'survival' && !strand))) this.endMission('abort', this.modeReason);
    if (mode === 'manual' || mode === 'idle' || mode === 'estop' || mode === 'safe') { this.v = 0; this.w = 0; }
    // mission
    if (this.mission) {
      this.run.odo += Math.abs(p.speed) * dt;
      if (mode === 'hold') this.hsm.since += dt;
      else if (mode === 'auto' || mode === 'nightpark' || (mode === 'survival' && strand)) { this.v = 0; this.w = 0; this.hsm.step(this, t, dt); }
    }
    this.sense(t, dt);
    if (t >= this.nextCheck) { this.nextCheck = t + 10; this.globalChecks(); }
    this.command(mode, dt);
  }

  private sense(t: number, dt: number): void {
    const s = this.sys, fx = s.health.fx, f = this.frame, g = this.phys.ground;
    const powered = !s.input.sleep && !s.power.survival && !fx.busDown;
    const camera = powered && s.input.cameraOn && fx.camOk;
    const depth = camera && s.input.lidarOn && fx.lidarOk;
    if (t >= this.nextScan) {
      this.nextScan = t + 0.1;
      const p = this.phys.pose;
      this.hazards.scan(g, f, depth ? fx.lidarRange / fx.fiducialScale : 0, !s.sun.s.day, powered, p.y, p.pitch, p.roll);
    }
    // camera landmark match against surveyed structures (habitat, dock masts, pad cargo)
    // (not while a fiducial target is tracked: the target lives in the estimate frame, a jump there would move the line)
    const tracking = this.mission !== '' && this.tf.valid && this.tf.age < 1;
    if (this.scanMatch && t >= this.nextMatch && depth && s.sun.s.day && !tracking) {
      this.nextMatch = t + 1;
      const p = this.phys.pose, site = this.site;
      const c = Math.cos(p.yaw), sn = Math.sin(p.yaw);
      const near = (q: { x: number; z: number }): boolean => {
        const dx = q.x - p.x, dz = q.z - p.z;
        return inLens(dx * c - dz * sn, G.deckUnderY, dx * sn + dz * c, MI.scanMatchRange * fx.lidarRange, false);
      };
      if (near(site.hab) || near(site.dock) || site.cargo.some(near)) {
        const r = this.rng, sg = MI.scanMatchSigma;
        const se = s.sensors;
        se.x += (p.x + sg * r.normal() - se.x) * 0.5;
        se.z += (p.z + sg * r.normal() - se.z) * 0.5;
        se.yaw += (p.yaw + MI.scanMatchYawSigma * r.normal() - se.yaw) * 0.5;
      } else { this.rng.normal(); this.rng.normal(); this.rng.normal(); }
    }
    if (this.mission && this.tf.seen >= 0) {
      const tp = this.targetTruth();
      if (tp) {
        const dx = tp[0] - f.tx, dz = tp[1] - f.tz, c = Math.cos(f.tyaw), sn = Math.sin(f.tyaw);
        const a = dx * c - dz * sn, l = dx * sn + dz * c;
        // The down-looking alignment imager takes over inside the belly.
        const under = Math.abs(a) <= G.bodyLength / 2 && Math.abs(l) <= G.tunnelHalf;
        const visible = under || inLens(a, G.deckUnderY, l, MI.scanMatchRange, !s.sun.s.day);
        this.tf.step(t, dt, f, tp[0], tp[1], tp[2], camera && visible, fx.fiducialScale, this.rng);
      }
    }
  }

  private globalChecks(): void {
    const w = this.world, id = this.mission;
    if (!id || id === 'RTD' || id === 'NP') {
      if (!id && this.autoNight && this.mode === 'idle') this.maybeNight();
      return;
    }
    if (this.hsm.state === 'charge') { if (this.autoNight) this.maybeNight(); return; } // already on the dock
    if (w.soc <= MI.reserveSoc) { this.endMission('abort', `pack at the ${MI.reserveSoc * 100} % reserve: returning to the dock`); this.startMission('RTD', 'exec'); return; }
    if (w.fx.returnRequest) { this.endMission('abort', 'fault response asks for a return to the dock'); this.startMission('RTD', 'exec'); return; }
    if (this.autoNight) this.maybeNight();
  }

  private maybeNight(): void {
    const plan = this.nightPlan();
    if (plan.action === 'continue') return;
    if (this.mission) this.endMission('abort', `sunset: ${plan.action}`);
    this.startMission('NP', 'exec');
  }

  /** The DriveCmd for this tick from whoever owns the drive in this mode. */
  private command(mode: ModeId, dt: number): void {
    const d = this.drive, s = this.sys, loaded = this.phys.lift.carried >= 0;
    const acc = loaded ? D.accelLonLoaded : D.accelLon;
    if (mode === 'estop') { d.vL = 0; d.vR = 0; d.accel = D.brakeCap; d.brake = false; d.estop = true; this.mixer.reset(); return; }
    let v = 0, w = 0;
    if (mode === 'auto' || (mode === 'nightpark' && this.v !== 0)) { v = this.v; w = this.w; }
    else if (mode === 'manual') { v = this.manualV; w = this.manualW; }
    if (v === 0 && w === 0) {
      d.vL = 0; d.vR = 0; d.accel = acc; d.estop = false; d.brake = s.stopped(); this.mixer.reset();
      return;
    }
    // never ask for much less than the ground speed: after a bump the wheels would land far below it and the brake
    // force at the front contacts, under a high centre of mass, pitches the rover over its front wheels
    const sp = this.phys.pose.speed;
    if (v >= 0 && v < sp - MI.decelLead) v = sp - MI.decelLead;
    else if (v < 0 && v > sp + MI.decelLead) v = sp + MI.decelLead;
    this.mixer.mix(v, w, s.sensors.gyro, dt, loaded ? D.speedLoaded : D.speedEmpty, acc, d, 1 / (loaded ? MI.turnRadiusLoaded : MI.minTurnRadius));
  }

  // ---------------------------------------------------------------- mission helpers (used by the states)

  task(): Task | undefined { return this.run.prog[this.run.pc]; }

  /** True pose of the current fiducial target. */
  targetTruth(): [number, number, number] | null {
    const r = this.run;
    if (r.target === 'cargo') { const c = this.phys.cargo[r.k]; return c ? [c.x, c.z, this.site.heading] : null; }
    if (r.target === 'port') { const P = this.sys.ports; return r.j >= 0 ? [P.x[r.j]!, P.z[r.j]!, P.yaw] : null; }
    return [this.site.dock.x, this.site.dock.z, this.site.heading];
  }

  /** Map (surveyed) pose of a target: where the rover believes it is before any fiducial is seen. */
  aim(target: Target): void {
    const r = this.run;
    r.target = target;
    const tp = this.targetTruth();
    if (!tp) return;
    this.tf.init(tp[0], tp[1], tp[2]);
  }

  /** Goal of a goto task in map coordinates. */
  goalOf(t: Extract<Task, { k: 'goto' }>): [number, number] {
    const g = t.goal, s = this.site, r = this.run;
    if (g.at === 'point') return [g.x, g.z];
    if (g.at === 'cargo') {
      const c = this.phys.cargo[r.k]!, back = CARGO_TYPES[c.type]!.length / 2 + MI.lineUpStandoff + MI.preLineUp;
      return [c.x - s.t.x * back, c.z - s.t.z * back];
    }
    if (g.at === 'drop') return [s.drop.x, s.drop.z];
    if (g.at === 'start') return [s.start.x, s.start.z];
    if (g.at === 'port') { if (r.j < 0) r.j = this.sys.ports.free(); const a = s.portApproaches[Math.max(0, r.j)]!; return [a.x, a.z]; }
    return [s.dock.x - s.t.x * MI.preLineUp, s.dock.z - s.t.z * MI.preLineUp];
  }

  /** Rover position in the dock frame (m): along the approach axis, across it. */
  shedPos(): [number, number] {
    const s = this.site, se = this.sys.sensors, dx = se.x - s.dock.x, dz = se.z - s.dock.z;
    return [dx * s.t.x + dz * s.t.z, dx * s.l.x + dz * s.l.z];
  }

  /** Standing in the bay, roughly square to it: it must back out before any turn. */
  inShed(): boolean {
    const [al, lat] = this.shedPos(), dy = this.sys.sensors.yaw - this.site.heading;
    return Math.abs(al) < W.shedHalfL + 5 && Math.abs(lat) < W.shedHalfW && Math.cos(dy) > 0.9;
  }

  plan(): string {
    const r = this.run, se = this.sys.sensors, loaded = this.phys.lift.carried >= 0;
    const terr = this.phys.ground as { slopeAt?: (x: number, z: number) => number };
    siteBoxes(this.site, this.phys.cargo, this.boxes);
    // from outside, the shed is solid: no route cuts through the charging bay
    const [al, lat] = this.shedPos(), s = this.site;
    if (Math.abs(al) > W.shedHalfL + 5 || Math.abs(lat) > W.shedHalfW) this.boxes.push({ x: s.dock.x, z: s.dock.z, yaw: s.heading, hl: W.shedHalfL, hw: W.shedHalfW });
    const res = planPath({
      sx: se.x, sz: se.z, gx: r.gx, gz: r.gz, loaded, hazards: this.hazards, boxes: this.boxes,
      slope: terr.slopeAt ? (x, z) => terr.slopeAt!(x, z) : null,
      lead: r.leadLen > 0 ? { ux: this.site.t.x, uz: this.site.t.z, len: r.leadLen } : null,
    });
    this.hazards.fresh = 0;
    if (!res.ok) return res.reason;
    r.path = res.path; r.pathI = 0; r.replans++;
    return '';
  }

  /**
   * Anti-slip / anti-slide speed factor (0.3..1): slow down while the traction control is cutting torque on the
   * driven wheels or the loaded wheels slide sideways (side slopes, loose soil), so the rover never skates.
   */
  grip(): number {
    const rv = this.phys.rover, p = this.phys.pose, A = rv.ax;
    let tc = 0;
    for (const i of [0, 1, 4, 5]) tc += rv.tcs[i]!;
    // side slide = the body's own lateral velocity (skid-steer turning slides the wheels sideways by design; the body
    // drifting sideways is what a slope or loose soil does)
    const tcs = tc / 4, slide = Math.abs(p.vx * A[6]! + p.vy * A[7]! + p.vz * A[8]!);
    let g = 0.4 + 0.6 * tcs;
    if (slide > D.slideVy) g = Math.min(g, D.slideVy / slide);
    return Math.max(0.3, Math.min(1, g));
  }

  /** Drive along the planned path; returns remaining distance. */
  followPath(): number {
    const r = this.run, se = this.sys.sensors, p = this.phys.pose, fx = this.sys.health.fx, loaded = this.phys.lift.carried >= 0;
    const look = Math.max(MI.lookaheadMin, MI.lookaheadSpeedS * Math.abs(p.speed)) * (loaded ? MI.lookaheadLoadedK : 1);
    // slip-compensated pursuit: aim the ground track (heading + VO crab angle), not the nose, at the lookahead point,
    // so a side-slope slide is steered out instead of leaving a steady cross-track offset
    const course = se.yaw + (Math.abs(se.speed) > 0.1 ? se.beta : 0);
    const f = followPath(r.path, r.pathI, se.x, se.z, course, look, this.fol, this.tmp);
    r.pathI = f.i;
    const kMax = 1 / (loaded ? MI.turnRadiusLoaded : MI.minTurnRadius);
    const kappa = clamp(f.kappa, -kMax, kMax);
    const v = governSpeed({
      task: r.legV, fxLimit: fx.speedLimit, fxFactor: fx.speedFactor, loaded, kappa: f.kappa, tip: this.tipF, remain: f.remain,
      decel: (loaded ? D.accelLonLoaded : D.accelLon) * 0.5, rough: this.hazards.rough, grip: this.grip(),
    });
    // obstacle guard: never drive into a mapped rock, whatever the plan says; stop guardMargin short of it
    const dec = (loaded ? D.accelLonLoaded : D.accelLon) * 0.5, vmax = loaded ? D.speedLoaded : D.speedEmpty;
    const guard = (k: number): number => guardAhead(se.x, se.z, course, k, G.bodyLength / 2 + G.wheelR, G.halfTrack + G.wheelW / 2 + 0.1,
      (se.speed * se.speed) / (2 * dec) + MI.guardMargin + 2, this.hazards);
    const stopV = (free: number): number => (free < Infinity ? Math.sqrt(2 * dec * Math.max(0, free - MI.guardMargin)) : Infinity);
    this.guardFree = guard(kappa);
    const vS = Math.min(Math.max(v, f.remain > MI.goalTol ? 0.3 : 0), stopV(this.guardFree));
    this.expertV = vS; this.expertW = vS * kappa; this.expertT = this.t;
    const ov = this.actionOverride;
    if (!ov) { this.v = vS; this.w = vS * kappa; return f.remain; }
    // a learned action sets curvature and a speed ceiling; the fx limit and the obstacle guard still apply. NaN = stop.
    const kp = Number.isFinite(ov[1]!) ? clamp(ov[1]!, -1, 1) * kMax : 0;
    this.guardFree = guard(kp);
    this.v = Math.min(Number.isFinite(ov[0]!) ? clamp(ov[0]!, 0, 1) * vmax : 0, fx.speedLimit, stopV(this.guardFree));
    this.w = this.v * kp;
    return f.remain;
  }

  /** Set the line (estimate frame) from the target filter: origin at the target, direction along its axis (+t). */
  setLine(): void {
    const r = this.run, tf = this.tf;
    let ux = Math.cos(tf.yaw), uz = -Math.sin(tf.yaw);
    if (ux * this.site.t.x + uz * this.site.t.z < 0) { ux = -ux; uz = -uz; }
    if (r.target === 'port') {
      // ports: lateral offset only from the fiducial, the axis is the habitat's surveyed axis
      ux = this.site.t.x; uz = this.site.t.z;
    }
    r.lx = tf.x; r.lz = tf.z; r.ux = ux; r.uz = uz;
  }

  /** Track the line forward (dir 1) or reversing (-1) toward s = sGoal at most `vmax`. Returns the line error. */
  trackLine(dir: number, vmax: number, sGoal: number, ahead = 0): LineErr {
    const r = this.run, se = this.sys.sensors, fx = this.sys.health.fx, loaded = this.phys.lift.carried >= 0;
    this.setLine();
    const ln: Line = { ox: r.lx, oz: r.lz, ux: r.ux, uz: r.uz };
    // shorter lookahead when creeping: skid scrub at low speed crabs the rover sideways and a 5 m lookahead is too soft
    const look = clamp(1.5 + 3.5 * vmax, 1.5, MI.lineLookahead);
    const e = followLine(ln, se.x, se.z, se.yaw, dir, look, this.le, this.tmp);
    const remain = dir > 0 ? sGoal - e.s : e.s - sGoal;
    const kMax = 1 / (loaded ? MI.turnRadiusLoaded : MI.minTurnRadius);
    const kappa = clamp(e.kappa, -kMax, kMax);
    let v = governSpeed({ task: vmax, fxLimit: fx.speedLimit, fxFactor: fx.speedFactor, loaded, kappa, tip: this.tipF, remain, decel: 0.15 });
    if (remain <= 0.02) v = 0; else v = Math.max(v, Math.min(0.03, vmax));
    this.v = dir * v; this.w = v * kappa;
    if (ahead > 0 && dir > 0) {
      // steer a point `ahead` of the centre (the carried module's tip) onto the line: its lateral rate is
      // v sin(dyaw) + ahead w, so w = (-k lat_p - v sin(dyaw)) / ahead closes it over the lookahead distance;
      // a centre-point pursuit lets the yaw swing and the tip, 6 m out, wander by a decimetre
      const latP = e.lat + ahead * Math.sin(e.dyaw);
      this.w = clamp((-(v / look) * latP - v * Math.sin(e.dyaw)) / ahead, -v * kMax, v * kMax);
    }
    return e;
  }

  /** Line error without driving. */
  lineErr(): LineErr {
    const r = this.run, se = this.sys.sensors;
    this.setLine();
    return followLine({ ox: r.lx, oz: r.lz, ux: r.ux, uz: r.uz }, se.x, se.z, se.yaw, 1, MI.lineLookahead, this.le, this.tmp);
  }

  liftTo(s: number): void { this.phys.setLiftTarget(s); }

  // ---------------------------------------------------------------- snapshot

  snapshot(): ExecSnapshot {
    return {
      hsm: this.hsm.snapshot(), run: JSON.parse(JSON.stringify(this.run)) as Run, report: { ...this.report },
      s: [+this.estop, +this.held, this.manualV, this.manualW, this.manualUntil, +this.scanMatch, +this.autoNight, this.v, this.w, this.t,
        this.nextScan, this.nextMatch, this.nextCheck, this.mixer.integ, this.tipF],
      str: [this.mission, this.note, this.safeReason, this.mode, this.modeReason],
      hz: this.hazards.snapshot(), seen: this.hazards.seen.slice(), tf: this.tf.snapshot(), rng: this.rng.state(),
    };
  }

  restore(s: ExecSnapshot): void {
    this.hsm.restore(s.hsm); this.run = JSON.parse(JSON.stringify(s.run)) as Run; this.report = { ...s.report };
    const a = s.s;
    this.estop = !!a[0]; this.held = !!a[1]; this.manualV = a[2]!; this.manualW = a[3]!; this.manualUntil = a[4]!; this.scanMatch = !!a[5];
    this.autoNight = !!a[6]; this.v = a[7]!; this.w = a[8]!; this.t = a[9]!; this.nextScan = a[10]!; this.nextMatch = a[11]!; this.nextCheck = a[12]!;
    this.mixer.integ = a[13]!; this.tipF = a[14]!;
    [this.mission, this.note, this.safeReason] = [s.str[0]!, s.str[1]!, s.str[2]!];
    this.mode = s.str[3] as ModeId; this.modeReason = s.str[4]!;
    this.hazards.restore(s.hz, s.seen); this.tf.restore(s.tf); this.rng.setState(s.rng);
    this.fill();
  }

  hash(h: Hasher = new Hasher()): Hasher {
    h.str(this.hsm.state).str(this.mission).str(this.mode).u32(this.run.pc).f64(this.v).f64(this.w).f64(this.mixer.integ);
    return h.arr(this.hazards.h.subarray(0, 3 * this.hazards.n)).arr(this.tf.snapshot());
  }
}

export interface ExecSnapshot {
  hsm: [string, number, string]; run: Run; report: Record<string, number | string | boolean>;
  s: number[]; str: string[]; hz: number[]; seen: Uint8Array; tf: number[]; rng: ReturnType<Rng['state']>;
}

// ------------------------------------------------------------------ the mission state machine

type S = StateDef<Executive>;
// rough ground slows the rover, so the time limit assumes no more than twice roughSpeed on average
// leg limit: V1's distance / speed x factor + margin, plus the time to swing onto the goal bearing on a tight arc
// (a leg that starts facing away, e.g. after backing out of a port, begins with a slow U-turn)
/** Leg time limit; the speed follows any fault derate live (a hub lost mid-leg halves the speed, so the limit grows). */
const legTime = (c: Executive): number => {
  const fx = c.sys.health.fx, v = Math.min(c.run.legV, 2 * MI.roughSpeed, fx.speedLimit, D.speedCap * fx.speedFactor);
  return MI.legTimeFactor * (c.run.legDist + 2 * (c.run.leadLen || 0)) / Math.max(0.1, v) + MI.legTimeAdd + c.run.legTurn;
};

/** Mission states: one table, docs/MODES.md lists it. */
export function missionStates(): S[] {
  return [
    { id: 'idle', parent: null, text: 'No mission: the brakes hold.' },
    {
      id: 'mission', parent: null, text: 'Root of every mission state: upset and drive-stop guards.',
      guard: (c) => {
        const p = c.phys.pose;
        if (Math.max(Math.abs(p.pitch), Math.abs(p.roll)) > MI.upsetTilt) return 'upset: tilt beyond the limit';
        if (c.sys.health.fx.driveStop && c.hsm.state !== 'sleep' && c.hsm.state !== 'strand') return 'drive stopped by a fault response';
        return null;
      },
    },
    {
      id: 'next', parent: 'mission', text: 'Advance to the next task of the program and dispatch it.',
      run: (c) => {
        const r = c.run;
        r.pc++;
        const t = c.task();
        if (!t) return 'done';
        c.note = t.k;
        switch (t.k) {
          case 'goto': {
            const [gx, gz] = c.goalOf(t);
            r.gx = gx; r.gz = gz; r.legV = t.speed ?? (c.phys.lift.carried >= 0 ? D.speedLoaded : D.speedEmpty);
            r.legDist = Math.hypot(gx - c.sys.sensors.x, gz - c.sys.sensors.z); r.legOdo = 0; r.injected = false; r.retries = 0;
            // a port is berthed straight off the approach point: arrive on the port axis, not across it
            r.leadLen = t.goal.at === 'port' ? MI.preLineUp : 0;
            const turn = Math.abs(wrapPi(Math.atan2(-(gz - c.sys.sensors.z), gx - c.sys.sensors.x) - c.sys.sensors.yaw));
            r.legTurn = MI.legTimeFactor * turn * (c.phys.lift.carried >= 0 ? MI.turnRadiusLoaded : MI.minTurnRadius) / MI.turnSpeed;
            if (r.legDist < MI.goalTol) return 'next';
            return 'go.plan';
          }
          case 'select': {
            const k = t.cargo === 'next'
              ? c.phys.cargo.findIndex((q) => q.phase === 'ground' && CARGO_TYPES[q.type]!.handling === 'belly')
              : c.phys.cargo.findIndex((q) => q.id === t.cargo && q.phase === 'ground');
            if (k < 0) { c.hsm.why = `cargo ${t.cargo} is not on the ground`; return 'failed'; }
            r.k = k; c.aim('cargo'); r.retries = 0;
            return 'next';
          }
          case 'line': c.aim('cargo'); r.retries = 0; return 'line.approach';
          case 'straddle': return 'straddle';
          case 'pick': return 'pick.lower';
          case 'exit': r.backS = NaN; return 'exit';
          case 'place': return 'place.lower';
          case 'clear': r.backS = NaN; return 'clear';
          case 'berth': if (r.j < 0) r.j = c.sys.ports.free(); c.aim('port'); r.retries = 0; return 'berth.approach';
          case 'park': c.aim('dock'); r.retries = 0; return 'park.approach';
          case 'sleep': r.nightSeen = false; return 'sleep';
          case 'strand': r.nightSeen = false; return 'strand';
          case 'act': return 'act';
          case 'wait': r.timer = 0; return 'wait';
          case 'charge': return 'charge';
        }
      },
    },
    // ---- goto
    { id: 'go', parent: 'mission', text: 'Drive to a point on a planned path.' },
    {
      id: 'go.plan', parent: 'go', text: 'Plan an A* path over slope, hazards and structures to the goal.',
      run: (c) => {
        if (c.inShed()) { c.aim('dock'); c.hsm.why = 'in the charging bay: backing out first'; return 'go.depart'; }
        const why = c.plan();
        if (why) { c.hsm.why = why; return 'failed'; }
        c.run.stuck = 0;
        return 'go.follow';
      },
    },
    {
      id: 'go.depart', parent: 'go', text: 'Back straight out of the dust shed on the dock axis, then plan.', timeout: () => 120,
      run: (c) => {
        const e = c.trackLine(-1, 0.5, -W.shedExitS);
        return e.s + W.shedExitS <= 0.1 && c.sys.stopped() ? 'go.plan' : '';
      },
    },
    {
      id: 'go.follow', parent: 'go', text: 'Pure pursuit along the path with the speed governor; replan when a new hazard blocks it.', timeout: legTime,
      run: (c, dt) => {
        const r = c.run, t = c.task() as Extract<Task, { k: 'goto' }>, p = c.phys.pose;
        r.legOdo += Math.abs(p.speed) * dt;
        if (t.inject && !r.injected && r.legOdo >= t.inject.atM) {
          r.injected = true;
          const res = c.sys.health.inject(t.inject.id, t.inject.inst);
          c.bus?.emit('log', { level: 'info', text: `scenario: ${res.reason} at ${r.legOdo.toFixed(0)} m` });
        }
        if (c.hazards.fresh > 0) {
          if (pathBlocked(r.path, 2 * r.pathI, c.hazards, c.phys.lift.carried >= 0)) { c.hsm.why = 'new hazard on the path'; return 'go.plan'; }
          c.hazards.fresh = 0;
        }
        const remain = c.followPath();
        if (remain < MI.goalTol) { c.v = 0; c.w = 0; if (c.sys.stopped()) { c.hsm.why = 'arrived'; return 'next'; } return ''; }
        if (c.guardFree <= MI.guardMargin + 0.25 && c.sys.stopped()) {
          if (++r.retries > MI.legRetries) { c.hsm.why = `rock in the way ${MI.legRetries + 1} times`; return 'failed'; }
          r.backS = r.legOdo; c.hsm.why = `obstacle guard: rock ${c.guardFree.toFixed(1)} m ahead, backing off to replan`; return 'go.backup';
        }
        r.stuck = Math.abs(c.sys.sensors.speed) < 0.05 && Math.abs(c.v) > 0.2 ? r.stuck + dt : 0;
        if (r.stuck > MI.stuckTime) {
          if (++r.retries > MI.legRetries) { c.hsm.why = `stuck ${MI.legRetries + 1} times`; return 'failed'; }
          // mark the spot that stopped the rover (soft soil, a sill, a pit) as a keep-out so the replan goes around it,
          // unless the goal itself is there
          const se = c.sys.sensors, ahead = G.bodyLength / 2 + G.wheelR + MI.stuckMark;
          const mx = se.x + Math.cos(se.yaw) * ahead, mz = se.z - Math.sin(se.yaw) * ahead;
          if (Math.hypot(mx - r.gx, mz - r.gz) > 3 * MI.stuckMark + MI.goalTol) c.hazards.add(mx, mz, MI.stuckMark);
          r.backS = r.legOdo; c.hsm.why = 'stuck: marking the spot, backing up'; return 'go.backup';
        }
        return '';
      },
    },
    {
      id: 'go.backup', parent: 'go', text: 'Reverse straight for backupDist, then replan.', timeout: () => MI.backupDist / 0.3 + 20,
      run: (c, dt) => {
        const r = c.run;
        r.legOdo += Math.abs(c.phys.pose.speed) * dt;
        if (r.legOdo - r.backS >= MI.backupDist) { c.v = 0; return c.sys.stopped() ? 'go.plan' : ''; }
        c.v = -0.5; c.w = 0;
        return '';
      },
    },
    // ---- line up on cargo
    { id: 'line', parent: 'mission', text: 'Line up on the cargo axis with fiducials.' },
    {
      id: 'line.approach', parent: 'line', text: 'Track the cargo axis to the line-up point (standoff behind the module end).',
      timeout: () => (MI.preLineUp + 20) / 0.3 + 60,
      run: (c) => {
        const r = c.run, L = CARGO_TYPES[c.phys.cargo[r.k]!.type]!.length;
        r.sGoal = -(L / 2 + MI.lineUpStandoff);
        const e = c.trackLine(1, 1.0, r.sGoal);
        if (r.sGoal - e.s <= 0.05 && c.sys.stopped()) { r.timer = 0; return 'line.check'; }
        return '';
      },
    },
    {
      id: 'line.check', parent: 'line', text: 'Settle 2 s on the fiducials and check lateral and yaw against the line-up tolerance.', timeout: () => 10,
      run: (c, dt) => {
        const r = c.run;
        r.timer += dt;
        if (r.timer < 2) return '';
        const e = c.lineErr();
        c.report.lineLat = e.lat; c.report.lineYaw = e.dyaw;
        if (Math.abs(e.lat) <= MI.lineUpLatTol && Math.abs(e.dyaw) <= MI.lineUpYawTol) { c.hsm.why = `lined up: lat ${(e.lat * 1000).toFixed(0)} mm, yaw ${(e.dyaw * 57.3).toFixed(2)} deg`; return 'next'; }
        if (++r.retries > MI.legRetries) { c.hsm.why = `line-up out of tolerance after ${r.retries} tries`; return 'failed'; }
        c.hsm.why = `line-up off: lat ${(e.lat * 1000).toFixed(0)} mm, yaw ${(e.dyaw * 57.3).toFixed(2)} deg; retreat`;
        return 'line.retreat';
      },
    },
    {
      id: 'line.retreat', parent: 'line', text: 'Reverse along the axis 15 m and try the line-up again.', timeout: () => 200,
      run: (c) => {
        const r = c.run, e = c.trackLine(-1, 0.8, r.sGoal - 15);
        if (e.s - (r.sGoal - 15) <= 0.1 && c.sys.stopped()) return 'line.approach';
        return '';
      },
    },
    {
      id: 'straddle', parent: 'mission', text: 'Creep over the module on the axis until it is centred under the carriage.', timeout: () => 400,
      run: (c) => {
        const r = c.run;
        r.sGoal = 0;
        const vmax = clamp(0.1 * -c.lineErr().s, MI.creepSpeed, 3 * MI.creepSpeed); // faster while far from the centre
        const e = c.trackLine(1, vmax, 0);
        if (Math.abs(e.lat) > 0.09) {
          if (++r.retries > MI.legRetries) { c.hsm.why = 'could not hold the axis while straddling'; return 'failed'; }
          c.hsm.why = `off the axis by ${(e.lat * 1000).toFixed(0)} mm while straddling`;
          r.sGoal = -(CARGO_TYPES[c.phys.cargo[r.k]!.type]!.length / 2 + MI.lineUpStandoff); r.pc -= 1;
          return 'line.retreat';
        }
        if (-e.s <= 0.03 && c.sys.stopped()) { c.hsm.why = 'centred over the module'; return 'next'; }
        return '';
      },
    },
    // ---- pick
    { id: 'pick', parent: 'mission', text: 'Belly lift: lower onto the pins, lift, hold.' },
    {
      id: 'pick.lower', parent: 'pick', text: 'Lower the carriage until the pins seat in the spine pad.', timeout: () => LIFT.stroke / LIFT.speed + 15,
      guard: (c) => (c.sys.health.fx.liftInhibit ? 'lift inhibited by a fault' : null),
      enter: (c) => c.liftTo(LIFT.stroke),
      run: (c) => {
        const lf = c.phys.lift;
        if (lf.pinned >= 0) { c.hsm.why = 'pins seated'; return 'pick.raise'; }
        if (lf.miss) { c.hsm.why = 'pins missed the sockets'; return 'pick.retract'; }
        return '';
      },
    },
    {
      id: 'pick.raise', parent: 'pick', text: 'Raise the carriage with the module to the stowed travel.', timeout: () => LIFT.stroke / LIFT.speed + 15,
      enter: (c) => c.liftTo(0),
      run: (c) => {
        const lf = c.phys.lift;
        if (lf.carried >= 0 && lf.s < 0.01) { c.run.timer = 0; return 'pick.hold'; }
        return '';
      },
    },
    {
      id: 'pick.hold', parent: 'pick', text: 'Stability hold: watch the tip margin before driving loaded.', timeout: () => MI.stabilityHold + 10,
      run: (c, dt) => {
        c.run.timer += dt;
        if (c.phys.pose.tip < MI.minTipMargin) { c.hsm.why = `tip margin ${(c.phys.pose.tip * 57.3).toFixed(1)} deg below the floor`; return 'failed'; }
        return c.run.timer >= MI.stabilityHold ? 'next' : '';
      },
    },
    {
      id: 'pick.retract', parent: 'pick', text: 'Missed: raise the carriage, back off and line up again.', timeout: () => LIFT.stroke / LIFT.speed + 15,
      enter: (c) => c.liftTo(0),
      run: (c) => {
        if (c.phys.lift.s > 0.01) return '';
        const r = c.run;
        if (++r.retries > MI.legRetries) { c.hsm.why = 'pick missed too often'; return 'failed'; }
        r.sGoal = -(CARGO_TYPES[c.phys.cargo[r.k]!.type]!.length / 2 + MI.lineUpStandoff);
        r.pc -= 2; // straddle again after the line-up
        return 'line.retreat';
      },
    },
    {
      id: 'exit', parent: 'mission', text: 'Drive straight ahead off the pad row before turning loaded.', timeout: () => MI.exitStraight / MI.exitSpeed + 30,
      run: (c, dt) => {
        const r = c.run;
        if (Number.isNaN(r.backS)) r.backS = 0;
        r.backS += Math.abs(c.phys.pose.speed) * dt;
        if (r.backS >= MI.exitStraight) { c.v = 0; return c.sys.stopped() ? 'next' : ''; }
        c.v = MI.exitSpeed; c.w = 0;
        return '';
      },
    },
    // ---- place (container haul): set the carried module down on its skids at the drop-off, then reverse off it
    { id: 'place', parent: 'mission', text: 'Lower the carried module onto the ground and release the pins.' },
    {
      id: 'place.lower', parent: 'place', text: 'Lower the carriage until the module sits on its skids and the pins unload.', timeout: () => LIFT.stroke / LIFT.speed + 15,
      guard: (c) => (c.sys.health.fx.liftInhibit ? 'lift inhibited by a fault' : null),
      enter: (c) => c.liftTo(LIFT.stroke),
      run: (c) => {
        const lf = c.phys.lift;
        if (lf.carried < 0 && lf.pinned < 0) { c.hsm.why = 'module on its skids, pins released'; return 'place.raise'; }
        if (lf.carried >= 0 && lf.s >= LIFT.stroke - 1e-3) { c.hsm.why = 'carriage at full stroke before touchdown'; return 'failed'; }
        return '';
      },
    },
    {
      id: 'place.raise', parent: 'place', text: 'Raise the empty carriage to the stowed travel.', timeout: () => LIFT.stroke / LIFT.speed + 15,
      enter: (c) => c.liftTo(0),
      run: (c) => (c.phys.lift.s < 0.01 ? 'next' : ''),
    },
    {
      id: 'clear', parent: 'mission', text: 'Reverse straight back off the set-down module before turning.', timeout: () => MI.exitStraight / MI.exitSpeed + 30,
      run: (c, dt) => {
        const r = c.run;
        if (Number.isNaN(r.backS)) r.backS = 0;
        r.backS += Math.abs(c.phys.pose.speed) * dt;
        if (r.backS >= MI.exitStraight) { c.v = 0; return c.sys.stopped() ? 'next' : ''; }
        c.v = -MI.exitSpeed; c.w = 0;
        return '';
      },
    },
    // ---- berth
    { id: 'berth', parent: 'mission', text: 'Berth the carried module at a habitat port.' },
    {
      id: 'berth.approach', parent: 'berth', text: 'Track the port axis, trim the lift to the collar height, crawl into the bellows until soft capture.',
      timeout: () => (PT.vestibuleLen + MI.crawlDock) / MI.dockApproachSpeed + 600,
      guard: (c) => (c.phys.lift.carried < 0 && c.sys.ports.stateOf(c.run.j) === 'free' ? 'no module on the lift' : null),
      enter: (c) => { c.run.timer = 0; },
      run: (c, dt) => {
        const r = c.run, P = c.sys.ports, k = c.phys.lift.carried;
        const st = P.stateOf(r.j);
        if (st === 'captured' || st === 'latched' || st === 'hatch') { c.hsm.why = 'soft capture'; return 'berth.hold'; }
        if (P.missed || P.overForce) { c.hsm.why = P.missed ? 'missed the capture window' : 'contact force over the limit'; return 'berth.retreat'; }
        // standing still without capture, pushing on the bellows (a corner on the collar) or at the end of the axis run
        // beside the port (arrived off the axis): back off and try again
        if (r.timer > MI.contactStallS) {
          c.hsm.why = st === 'contact' ? 'stalled on the bellows short of capture' : 'end of the port axis without capture';
          return 'berth.retreat';
        }
        const L = CARGO_TYPES[c.phys.cargo[k]!.type]!.length;
        const e = c.lineErr(), gap = -(e.s + L / 2) - PT.bellowsFree; // tip to the bellows face
        const v = gap > MI.crawlDock ? 1.0 : gap > MI.dockFinalGap ? MI.crawlSpeed : MI.dockApproachSpeed;
        if (gap < MI.crawlDock + 10 && Math.abs(P.vert) > 0.005 && P.along > -40) c.liftTo(c.phys.lift.s + P.vert);
        else if (gap >= MI.crawlDock + 10) c.liftTo(MI.portTrimS);
        const sEnd = -L / 2 - PT.bellowsFree + PT.captureGap + 0.1;
        const e2 = c.trackLine(1, v, sEnd, L / 2);
        r.timer = (st === 'contact' || e2.s >= sEnd - 0.05) && c.sys.stopped() ? r.timer + dt : 0;
        return '';
      },
    },
    {
      id: 'berth.hold', parent: 'berth', text: 'Brakes on while the latches close, the vestibule is leak-checked and the hatch opens.',
      timeout: () => PT.latchS + PT.leakCheckS + PT.hatchS + 30,
      run: (c) => {
        const port = c.sys.ports, j = c.run.j;
        if (port.stateOf(j) !== 'berthed') return '';
        const key = c.phys.cargo[port.cargo[j]!]!.id;
        c.report[key + '.port'] = j + 1;
        c.report[key + '.lateralMm'] = port.capLat * 1000;
        c.report[key + '.verticalMm'] = port.capVert * 1000;
        c.report[key + '.yawDeg'] = port.capYaw * 180 / Math.PI;
        c.report[key + '.peakN'] = port.peak;
        return 'berth.retract';
      },
    },
    {
      id: 'berth.retract', parent: 'berth', text: 'Module handed to the port: raise the carriage clear.', timeout: () => LIFT.stroke / LIFT.speed + 15,
      enter: (c) => c.liftTo(0),
      run: (c) => (c.phys.lift.s < 0.01 ? 'berth.backout' : ''),
    },
    {
      id: 'berth.backout', parent: 'berth', text: 'Reverse along the port axis, clear of the berthed module, to most of the approach distance.', timeout: () => 300,
      enter: (c) => { c.run.sGoal = NaN; },
      run: (c) => {
        const r = c.run, L = CARGO_TYPES[c.phys.cargo[c.sys.ports.cargo[r.j]!]!.type]!.length;
        const e = c.lineErr();
        // back out to most of the approach distance: the next leg starts with a U-turn and needs room in front of the face
        if (Number.isNaN(r.sGoal)) r.sGoal = Math.min(e.s - Math.max(12, L / 2 + 4.5), -0.75 * W.portStandoff);
        const e2 = c.trackLine(-1, e.s > -(L + 3) ? 0.5 : 1.0, r.sGoal);
        if (e2.s - r.sGoal <= 0.1 && c.sys.stopped()) { c.report.berthPort = r.j; c.run.j = -1; return 'next'; }
        return '';
      },
    },
    {
      id: 'berth.retreat', parent: 'berth', text: 'Capture missed or force limit: reverse 15 m and try again.', timeout: () => 300,
      enter: (c) => { c.run.sGoal = NaN; },
      run: (c) => {
        const r = c.run, P = c.sys.ports;
        const e = c.lineErr();
        // 15 m, more when well off the axis so the rover has room to turn back onto it
        if (Number.isNaN(r.sGoal)) r.sGoal = e.s - 15 - Math.max(0, 2 * (Math.abs(e.lat) - 1));
        const e2 = c.trackLine(-1, 0.5, r.sGoal);
        if (e2.s - r.sGoal <= 0.1 && c.sys.stopped()) {
          if (++r.retries > MI.legRetries) { c.hsm.why = 'berthing failed too often'; return 'failed'; }
          P.missed = false; P.overForce = false;
          return 'berth.approach';
        }
        return '';
      },
    },
    // ---- park on the dock
    { id: 'park', parent: 'mission', text: 'Park on the power dock and couple.' },
    {
      id: 'park.approach', parent: 'park', text: 'Track the dock axis and stop with the coupler over the pad.', timeout: () => (MI.preLineUp + 10) / 0.3 + 60,
      run: (c) => {
        const e = c.trackLine(1, 1.0, 0);
        if (-e.s <= 0.05 && c.sys.stopped()) { c.run.timer = 0; return 'park.couple'; }
        return '';
      },
    },
    {
      id: 'park.couple', parent: 'park', text: 'Wait for the coupler to latch; retreat and retry when off the pad.', timeout: () => 60,
      run: (c, dt) => {
        const r = c.run;
        r.timer += dt;
        if (c.sys.dock.coupled) { c.report.dockOffset = c.sys.dockOffset; c.hsm.why = 'coupled to the dock'; return 'next'; }
        if (r.timer > 10 && !(c.sys.dockOffset <= MI.parkTol)) {
          if (++r.retries > MI.legRetries) { c.hsm.why = 'could not couple to the dock'; return 'failed'; }
          r.sGoal = NaN; return 'park.retreat';
        }
        return '';
      },
    },
    {
      id: 'park.retreat', parent: 'park', text: 'Reverse 10 m along the dock axis and try again.', timeout: () => 200,
      run: (c) => {
        const r = c.run, e = c.lineErr();
        if (Number.isNaN(r.sGoal)) r.sGoal = e.s - 10;
        const e2 = c.trackLine(-1, 0.5, r.sGoal);
        return e2.s - r.sGoal <= 0.1 && c.sys.stopped() ? 'park.approach' : '';
      },
    },
    {
      id: 'sleep', parent: 'mission', text: 'Asleep on the dock (avionics low power, macro-steps) until the sun rises after a night.',
      enter: (c) => { c.sys.input.sleep = true; },
      run: (c) => {
        const r = c.run, w = c.world;
        r.minSoc = Math.min(r.minSoc, w.soc);
        if (!w.day) r.nightSeen = true;
        if (r.nightSeen && w.day) {
          c.sys.input.sleep = false;
          c.report.minSoc = r.minSoc; c.report.nightParkOk = r.minSoc >= MI.nightParkMinSoc;
          c.hsm.why = `sunrise: minimum SoC ${(r.minSoc * 100).toFixed(1)} %`;
          return 'next';
        }
        return '';
      },
    },
    {
      id: 'strand', parent: 'mission', text: 'Cannot reach the dock before sunset: stop, force survival mode and wait for sunrise.',
      enter: (c) => { c.sys.power.survivalCmd = 'on'; c.sys.input.sleep = true; },
      run: (c) => {
        const r = c.run, w = c.world;
        r.minSoc = Math.min(r.minSoc, w.soc);
        if (!w.day) r.nightSeen = true;
        if (r.nightSeen && w.day) {
          c.sys.power.survivalCmd = 'auto'; c.sys.input.sleep = false;
          c.report.minSoc = r.minSoc; c.report.survived = !c.sys.power.depleted && r.minSoc > 0;
          return 'next';
        }
        return '';
      },
    },
    {
      id: 'act', parent: 'mission', text: 'One-shot scenario action (scan-match switch, mark, report, next haul).',
      run: (c) => {
        const t = c.task() as Extract<Task, { k: 'act' }>, r = c.run, s = c.sys, p = c.phys.pose;
        switch (t.op) {
          case 'next-haul': {
            // another module unless the pack is down to the dock's charging level or nothing can be carried
            const cid = nextCargo(c.groundCargo());
            const more = cid !== undefined && s.power.bat.soc() > BAT.chargeStartSoc && s.ports.free() >= 0;
            c.hsm.why = more ? `carrying on with ${cid}` : cid === undefined ? 'no cargo left: to the dock' : s.ports.free() < 0 ? 'no free port: to the dock' : 'charge due: to the dock';
            // a charge stop resumes the haul; with nothing left to carry the rover just parks
            const due = !more && cid !== undefined && s.ports.free() >= 0;
            r.prog.push(...(more ? haul(cid) : due ? rechargeAndResume() : toDock()));
            break;
          }
          case 'scan-off': c.scanMatch = false; break;
          case 'scan-on': c.scanMatch = true; break;
          case 'mark': r.markX = p.x; r.markZ = p.z; r.odo = 0; break;
          case 'report': {
            const id = c.mission;
            const err = Math.hypot(s.sensors.x - p.x, s.sensors.z - p.z);
            c.report.distance = r.odo; c.report.estError = err;
            if (id === 'M7') { c.report.drPct = (100 * err) / Math.max(1, r.odo); c.report.drOk = (c.report.drPct as number) <= 5; }
            if (id === 'M10') { const f = s.health.find('mc', 'FL'); c.report.faultDetected = !!f?.detected; c.report.arrived = true; }
            break;
          }
        }
        return 'next';
      },
    },
    {
      id: 'wait', parent: 'mission', text: 'Wait a fixed time.',
      run: (c, dt) => { c.run.timer += dt; return c.run.timer >= (c.task() as Extract<Task, { k: 'wait' }>).s ? 'next' : ''; },
    },
    {
      id: 'charge', parent: 'mission', text: 'On the dock until the pack reaches the charge limit, then the haul resumes.',
      run: (c) => (c.sys.power.bat.soc() >= BAT.chargeTargetSoc - 0.001 ? 'next' : ''),
    },
    { id: 'done', parent: null, text: 'Program complete.', enter: (c) => c.endMission('done', `${c.mission} complete`) },
    { id: 'failed', parent: null, text: 'Exit-to-safe: latch safe mode with the reason and stop.', enter: (c) => { c.safeReason = c.hsm.reason; c.endMission('abort', c.hsm.reason); } },
  ];
}

/** SoC thresholds re-exported for the HUD legend. */
export const SOC_MARKS = { reserve: MI.reserveSoc, survival: BAT.survivalEnter, nightPark: MI.nightParkMinSoc } as const;
