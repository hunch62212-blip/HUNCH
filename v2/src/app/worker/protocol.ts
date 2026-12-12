// Messages between the page and the sim worker. Plain data only (structured clone).
import type { Command, Source } from '../../exec/commands.ts';
import type { Result } from '../../exec/executive.ts';
import type { World } from '../../exec/world.ts';
import type { Site } from '../../physics/terrain.ts';
import type { SimEventType } from '../../core/events.ts';

export interface StartOptions { singlePod?: boolean; dirtySeal?: boolean; seed: number; sun: 'real' | 'demo'; phase0?: number; rocks?: boolean }

export type ToWorker =
  | { type: 'init'; opts: StartOptions; sab: SharedArrayBuffer | null }
  | { type: 'restart'; opts: StartOptions }
  | { type: 'cmd'; id: number; cmd: Command; source: Source }
  | { type: 'warp'; warp: number }
  | { type: 'pause'; paused: boolean }
  | { type: 'frameAck' }
  | { type: 'hash'; id: number };

export interface TerrainData {
  n: number; spacing: number; half: number; seed: number;
  h: Float32Array; minH: number; maxH: number;
  rocks: { x: Float32Array; y: Float32Array; z: Float32Array; r: Float32Array; yaw: Float32Array; shape: Float32Array; cell: number; cells: number; half: number; start: Int32Array } | null;
}

export interface StaticScene {
  site: Site;
  ports: { x: number[]; z: number[]; y: number; ax: number; az: number; yaw: number };
  cargo: { id: string; type: string }[];
  structures: { id: string; x: number; y: number; z: number; yaw: number; hx: number; hy: number; hz: number }[];
  armPhases: string[];
}

export interface LedgerRow { name: string; kwh: number }
export interface UiState {
  world: Omit<World, 'fx'>;
  fx: Record<string, number | boolean>;
  report: Record<string, number | string | boolean>;
  warp: number; achieved: number; paused: boolean; macro: number;
  sun: { elev: number; az: number; phase: number; day: boolean; frac: number };
  power: { loads: LedgerRow[]; sources: LedgerRow[]; lossKwh: number; clampKwh: number; storedKwh: number; stored0Kwh: number; balanceJ: number; soc: number; survival: boolean; packW: number;
    /** this tick (W): sources into the bus, total load, and regeneration burned in the hub brakes */
    dockW: number; solarW: number; regenW: number; outW: number; dumpW: number };
  dock: { bankKwh: number; bankCapKwh: number; solarW: number; deliveredW: number; coupled: boolean; night: boolean };
  faults: { key: string; id: string; inst: string; title: string; severity: string; active: boolean; detected: boolean }[];
  comms: { pending: number; linked: boolean };
  tip: number; speed: number; lift: number; slip: number[]; loads: number[];
  /** drive and stability readouts: measured accel (m/s^2), effort -1 (full brake) .. +1 (full drive), setpoint and
   *  cap (m/s), pitch/roll (deg), counterbalance offset (m), traction-control share and hub torque per wheel, slide */
  drive: {
    accel: number; effort: number; cmdV: number; cap: number; accelCap: number; pitch: number; roll: number;
    ballastX: number; ballastZ: number; ballastTx: number; ballastTz: number; ballastAuto: boolean;
    tcs: number[]; torque: number[]; holding: boolean; slide: number; grip: number; yawRate: number; mass: number;
  };
  /** mission progress and navigation: task step of steps, task text, replans, rocks mapped, free distance to the
   *  nearest rock ahead on the driven arc (-1 = clear), visual-odometry crab angle (rad) */
  nav: { step: number; steps: number; task: string; replans: number; nHaz: number; guard: number; crab: number };
  thermal: { name: string; c: number }[];
  /** radiators: vault and battery temperature (C), louver opening and dust-cover position (0..1), cover mode, dust
   *  cover fraction, wax melted fraction, heater and dust shield power (W), shield seconds left and cycles run */
  rad: {
    vaultC: number; batC: number; louverV: number; louverB: number; cover: number; coverMode: string; coverFail: boolean; dustV: number; dustB: number;
    wax: number; heaterW: number; edsW: number; eds: number; edsRuns: number;
  };
  /** maintenance: the swap under way, a swap option per detected fault (unit, where it is fixed, minutes, spares on the
   *  rover and at the depot, refusal text or ''), the spares list, field kit mass and swaps done */
  maint: {
    swap: { key: string; lru: string; name: string; inst: string; left: number; total: number; src: string } | null;
    faults: { key: string; title: string; severity: string; lru: string; name: string; where: string; minutes: number; kit: number; depot: number; clean: boolean; why: string }[];
    spares: { id: string; name: string; kit: number; depot: number }[];
    kitKg: number; kitFullKg: number; swaps: number;
  };
  hazards: Float32Array; nHaz: number;
  path: Float32Array | null; pathVersion: number;
}

export interface EventRec { t: number; type: SimEventType; data: Record<string, unknown> }

export type FromWorker =
  | { type: 'ready'; terrain: TerrainData; scene: StaticScene; opts: StartOptions; paramsHash: string }
  | { type: 'frame'; buf: Float64Array }
  | { type: 'ui'; ui: UiState; events: EventRec[] }
  | { type: 'result'; id: number; result: Result }
  | { type: 'error'; message: string }
  | { type: 'progress'; text: string }
  | { type: 'hash'; id: number; hash: string; tick: number; t: number; log: unknown[] };
