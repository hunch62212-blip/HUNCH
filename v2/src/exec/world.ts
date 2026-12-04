// Read-only view of the sim for preconditions, the HUD and the judge view. The executive refills one object every
// tick (no allocation); consumers must not write to it.
import type { Effects } from '../systems/health.ts';
import type { ModeId } from './modes.ts';

export interface World {
  t: number;
  mode: ModeId; modeReason: string;
  /** running mission id ('' none), its state and the last note */
  mission: string; state: string; note: string;
  estop: boolean; safeReason: string; held: boolean;
  /** onboard estimate of the pose, and the true speed and stability */
  x: number; z: number; yaw: number; speed: number; tip: number; pitch: number; roll: number;
  stopped: boolean;
  /** belly lift: carried / pinned cargo index (-1 none), travel */
  carrying: number; pinned: number; liftS: number;
  soc: number; survival: boolean; day: boolean; toSunset: number; toSunrise: number;
  linked: boolean; commsLost: boolean; docked: boolean; dockOffset: number;
  armBusy: boolean; armCargo: number; scoutMode: string;
  /** next cargo in manifest order still on the ground (-1 none), first free port (-1 none), modules berthed */
  nextCargo: number; freePort: number; berthed: number;
  fx: Effects;
}

export function newWorld(fx: Effects): World {
  return {
    t: 0, mode: 'idle', modeReason: '', mission: '', state: 'idle', note: '', estop: false, safeReason: '', held: false,
    x: 0, z: 0, yaw: 0, speed: 0, tip: 1, pitch: 0, roll: 0, stopped: true, carrying: -1, pinned: -1, liftS: 0,
    soc: 1, survival: false, day: true, toSunset: Infinity, toSunrise: 0, linked: true, commsLost: false, docked: false, dockOffset: Infinity,
    armBusy: false, armCargo: -1, scoutMode: 'parked', nextCargo: -1, freePort: -1, berthed: 0, fx,
  };
}
