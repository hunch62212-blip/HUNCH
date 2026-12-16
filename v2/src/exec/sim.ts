// The whole simulator behind one object: terrain, physics, systems and the executive, stepped at a fixed 120 Hz.
// Every command goes through submit() and is logged by tick, so a run is (options, command log) and replays to the
// same state hash. While the rover sleeps through a night the sim takes 60 s macro-steps with the physics frozen;
// the switch depends only on sim state, so replays and warp make the same choice.
import { Bus } from '../core/bus.ts';
import { DT, HZ } from '../core/clock.ts';
import type { SimEvents } from '../core/events.ts';
import { Hasher } from '../core/hash.ts';
import { RngStreams } from '../core/rng.ts';
import { CARGO_MANIFEST } from '../params/cargo.ts';
import { SUNV, ENV } from '../params/env.ts';
import { MI } from '../params/mission.ts';
import { W } from '../params/world.ts';
import { type CargoSpec, PhysicsWorld, type PhysSnapshot, type StructureSpec } from '../physics/physworld.ts';
import { generateTerrain, type Ground, type Site, type Terrain, type XZ } from '../physics/terrain.ts';
import { Systems, type SystemsSnapshot } from '../systems/index.ts';
import type { Command, Source } from './commands.ts';
import { Executive, type ExecSnapshot, type Result } from './executive.ts';
import { OBS_DIM, buildObs } from './ai/obs.ts';
import type { Policy } from './ai/policy.ts';
import type { World } from './world.ts';

export type SunMode = 'real' | 'demo';

/** Learned-driver decision period in ticks (120 Hz / 12 = 10 Hz); matches the env server's action hold. */
export const POLICY_TICKS = 12;

export interface SimOptions {
  seed?: number;
  singlePod?: boolean;
  dirtySeal?: boolean;
  /** real lunar day (708 h, starts at local noon) or the 900 s demo cycle */
  sun?: SunMode;
  /** day phase at t = 0 (0.25 = highest sun) */
  phase0?: number;
  /** terrain grid samples per side (default the full map) */
  n?: number;
  rocks?: boolean;
  /** custom ground and site (tests); the default is generated terrain */
  ground?: Ground; site?: Site;
  start?: { x: number; z: number; yaw: number };
  /** 'manifest' (default): the three belly cargo items on the pad row plus an ACM near staging */
  cargo?: 'manifest' | 'none' | readonly CargoSpec[];
  collide?: boolean;
}

export interface LoggedCommand { tick: number; source: Source; cmd: Command }

export interface SimSnapshot {
  tick: number; phys: PhysSnapshot; sys: SystemsSnapshot; exec: ExecSnapshot; rng: ReturnType<RngStreams['snapshot']>;
  bus: ReturnType<Bus<SimEvents>['snapshot']>; macro: number;
}

/** Real lunar day length (s): one synodic month. */
export const REAL_DAY_S = ENV.synodicS;

export function manifestCargo(site: Site): CargoSpec[] {
  const c: CargoSpec[] = CARGO_MANIFEST.map((m) => ({ id: m.id, type: m.type, x: site.cargo[m.slot + 1]!.x, z: site.cargo[m.slot + 1]!.z, yaw: site.heading }));
  const a: XZ = { x: site.staging.x + site.l.x * 20, z: site.staging.z + site.l.z * 20 };
  c.push({ id: 'ACM-1', type: 'acm', x: a.x, z: a.z, yaw: site.heading });
  return c;
}

export function siteStructures(site: Site, g: Ground): StructureSpec[] {
  const h = g.heightAt(site.hab.x, site.hab.z);
  const s: StructureSpec[] = [{ id: 'hab', x: site.hab.x, y: h + W.habHeight / 2, z: site.hab.z, yaw: site.heading, hx: W.habDepth / 2, hy: W.habHeight / 2, hz: W.habWidth / 2 }];
  site.dockMasts.forEach((m, i) => s.push({ id: `mast${i}`, x: m.x, y: g.heightAt(m.x, m.z) + 3, z: m.z, yaw: 0, hx: 0.3, hy: 3, hz: 0.3 }));
  // dust shed side walls over the dock pad (ends open on the approach axis)
  for (const side of [-1, 1]) {
    const x = site.dock.x + site.l.x * side * W.shedHalfW, z = site.dock.z + site.l.z * side * W.shedHalfW;
    s.push({ id: `shed${side}`, x, y: g.heightAt(x, z) + W.shedWallH / 2, z, yaw: site.heading, hx: W.shedHalfL, hy: W.shedWallH / 2, hz: W.shedWallT / 2 });
  }
  return s;
}

export class Sim {
  readonly bus = new Bus<SimEvents>();
  readonly streams: RngStreams;
  readonly ground: Ground; readonly site: Site; readonly terrain: Terrain | null;
  readonly phys: PhysicsWorld; readonly sys: Systems<Command>; readonly exec: Executive;
  readonly opts: SimOptions;
  private policy: Policy | null = null;
  private readonly polObs = new Float32Array(OBS_DIM);
  private readonly polAct = new Float32Array(2);
  tick = 0;
  /** command log for replay */
  readonly log: LoggedCommand[] = [];
  /** macro-steps taken (physics frozen) */
  macro = 0;
  private replayLog: readonly LoggedCommand[] = []; private replayI = 0;

  private constructor(o: SimOptions, ground: Ground, site: Site, terrain: Terrain | null, phys: PhysicsWorld, streams: RngStreams, bus: Bus<SimEvents>) {
    this.opts = o; this.ground = ground; this.site = site; this.terrain = terrain; this.phys = phys; this.streams = streams;
    this.bus = bus;
    const real = (o.sun ?? 'real') === 'real';
    this.sys = new Systems<Command>(phys, site, streams, bus, real ? REAL_DAY_S : SUNV.demoDayS);
    if (o.dirtySeal) this.sys.ports.dust.fill(1);
    if (o.phase0 !== undefined) this.sys.sun.phase0 = o.phase0;
    this.exec = new Executive(phys, this.sys, site, streams.get('exec'), bus);
    this.exec.autoNight = real;
    this.sys.sun.update(0);
    this.exec.fill();
  }

  static async create(o: SimOptions = {}): Promise<Sim> {
    const seed = (o.seed ?? W.seed) >>> 0;
    let terrain: Terrain | null = null, ground: Ground, site: Site;
    if (o.ground) {
      ground = o.ground;
      if (!o.site) throw new Error('a custom ground needs a site');
      site = o.site;
    } else {
      terrain = generateTerrain({ seed, n: o.n, rocks: o.rocks });
      ground = terrain; site = terrain.site!;
    }
    if (o.site) site = o.site;
    const bus = new Bus<SimEvents>();
    const streams = new RngStreams(seed);
    const start = o.start ?? { x: site.start.x, z: site.start.z, yaw: site.heading };
    const cargo = o.singlePod ? [{ ...manifestCargo(site)[0]!, id: 'CP-01', type: 'single' }]
      : o.cargo === 'none' ? [] : o.cargo === undefined || o.cargo === 'manifest' ? manifestCargo(site) : o.cargo;
    const phys = await PhysicsWorld.create(ground, { start, cargo, structures: siteStructures(site, ground), collide: o.collide }, bus);
    return new Sim(o, ground, site, terrain, phys, streams, bus);
  }

  get t(): number { return this.tick * DT; }

  /** Submit a command now (logged for replay). */
  submit(cmd: Command, source: Source = 'operator'): Result {
    this.log.push({ tick: this.tick, source, cmd: JSON.parse(JSON.stringify(cmd)) as Command });
    return this.exec.submit(cmd, source);
  }

  /** Replays a command log as the sim steps (call before stepping a fresh sim with the same options). */
  replay(log: readonly LoggedCommand[]): void { this.replayLog = log; this.replayI = 0; }

  private feedReplay(): void {
    const L = this.replayLog;
    while (this.replayI < L.length && L[this.replayI]!.tick <= this.tick) { const e = L[this.replayI++]!; this.submit(e.cmd, e.source); }
  }

  /** Can the next step be a macro-step? Only asleep on the dock (or stranded), standing, with nothing in flight. */
  canMacro(): boolean {
    const st = this.exec.hsm.state;
    if (st !== 'sleep' && st !== 'strand') return false;
    if (!this.sys.stopped() || this.sys.comms.pending() > 0 || this.sys.arm.busy()) return false;
    const lf = this.phys.lift;
    if (Math.abs(lf.target - lf.s) > 1e-6) return false;
    const next = this.replayI < this.replayLog.length ? this.replayLog[this.replayI]!.tick : Infinity;
    return next >= this.tick + MI.macroStep * HZ;
  }

  /**
   * Learned driver: every POLICY_TICKS (10 Hz) the policy reads the observation and sets the executive's action override
   * (speed fraction, curvature fraction). It only replaces the follower's (v, w); the obstacle guard, speed limits, E-stop,
   * safe mode and the heartbeat watchdog still apply. null returns to scripted driving.
   */
  setPolicy(p: Policy | null): void {
    this.policy = p;
    if (!p) this.exec.actionOverride = null;
  }

  /** One step: a 120 Hz tick, or a macro-step when parked asleep. Returns the seconds advanced. */
  step(): number {
    this.feedReplay();
    if (this.canMacro()) {
      const dt = MI.macroStep, t = this.t;
      this.bus.now = t;
      this.sys.step(t, dt);
      this.exec.step(t, dt);
      this.tick += Math.round(dt * HZ); this.macro++;
      return dt;
    }
    const t = this.t;
    this.bus.now = t;
    if (this.policy && this.tick % POLICY_TICKS === 0) {
      buildObs(this, this.polObs);
      this.policy.act(this.polObs, this.polAct);
      this.exec.actionOverride = this.polAct;
    }
    this.sys.step(t, DT);
    this.exec.step(t, DT);
    this.phys.step(this.exec.drive);
    this.tick++;
    return DT;
  }

  /** Step until `seconds` of sim time have passed. */
  advance(seconds: number): void {
    const end = this.tick + Math.round(seconds * HZ);
    while (this.tick < end) this.step();
  }

  /** Step until pred() holds or `maxS` passes; returns whether pred held. */
  runUntil(pred: (s: Sim) => boolean, maxS: number): boolean {
    const end = this.tick + Math.round(maxS * HZ);
    while (this.tick < end) { if (pred(this)) return true; this.step(); }
    return pred(this);
  }

  world(): World { return this.exec.fill(); }

  snapshot(): SimSnapshot {
    return {
      tick: this.tick, phys: this.phys.snapshot(), sys: this.sys.snapshot(), exec: this.exec.snapshot(), rng: this.streams.snapshot(),
      bus: this.bus.snapshot(), macro: this.macro,
    };
  }

  restore(s: SimSnapshot): void {
    this.tick = s.tick; this.macro = s.macro;
    this.phys.restore(s.phys); this.sys.restore(s.sys); this.streams.restore(s.rng); this.exec.restore(s.exec); this.bus.restore(s.bus);
    this.bus.now = this.t;
  }

  hash(): string {
    const h = new Hasher().u32(this.tick);
    this.phys.hash(h); this.sys.hash(h); this.exec.hash(h);
    return h.hex();
  }
}
