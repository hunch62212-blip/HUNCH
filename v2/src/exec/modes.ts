// The one mode lattice: operator, autonomy, E-stop, comms loss, survival and night park are ranks of a single
// ordered list. The active mode is the highest-ranked one whose condition holds, so two conditions can never fight
// over the actuators. docs/MODES.md is generated from MODES and TRANSITIONS below.

export const MODE_IDS = ['estop', 'safe', 'survival', 'commsloss', 'hold', 'nightpark', 'auto', 'manual', 'idle'] as const;
export type ModeId = (typeof MODE_IDS)[number];

/** Who commands the drive in a mode. */
export type Owner = 'estop-ramp' | 'brakes' | 'executive' | 'operator';

export interface ModeDef {
  readonly id: ModeId; readonly owner: Owner;
  readonly text: string; readonly enter: string; readonly exit: string;
}

export const MODES: readonly ModeDef[] = [
  { id: 'estop', owner: 'estop-ramp', text: 'Wheel setpoints ramp to zero at the brake cap, then the brakes hold; lift and arm freeze; any mission is aborted.',
    enter: 'E-stop on the dedicated radio, the E-stop button, or the 250 ms heartbeat watchdog', exit: 'operator reset with the rover standing' },
  { id: 'safe', owner: 'brakes', text: 'Stopped and holding after a failed mission state, an upset or a drive-stop fault response; waits for the operator.',
    enter: 'exit-to-safe from any mission state (precondition, guard or timeout), tilt past upsetTilt, fault response driveStop', exit: 'operator reset once the cause has cleared' },
  { id: 'survival', owner: 'brakes', text: 'Pack below the survival threshold: loads shed to vault heaters and radio, drive inhibited.',
    enter: 'state of charge below survivalEnter (6 %), or a stranded night', exit: 'state of charge above survivalExit (30 %)' },
  { id: 'commsloss', owner: 'brakes', text: 'Operator driving and the link has been down for lossTimeout: the rover stops and holds.',
    enter: 'link lost while in manual', exit: 'link restored' },
  { id: 'hold', owner: 'brakes', text: 'Mission paused: the rover stops, the mission state is kept and resumes.',
    enter: 'operator hold, or a hold-stop fault response (flight computer, upset)', exit: 'operator resume, or the fault clears' },
  { id: 'nightpark', owner: 'brakes', text: 'Parked on the power dock (or stranded) through the night with the avionics asleep; the sim runs macro-steps.',
    enter: 'night-park mission reaches its sleep or stranded state', exit: 'sunrise' },
  { id: 'auto', owner: 'executive', text: 'A mission program drives the rover through its state machine.',
    enter: 'mission command accepted', exit: 'mission done, aborted, or failed (exit-to-safe)' },
  { id: 'manual', owner: 'operator', text: 'Operator drive commands (keyboard, gamepad) arrive over the link and expire after manualTimeout.',
    enter: 'drive command accepted', exit: 'no drive command for manualTimeout, or stop' },
  { id: 'idle', owner: 'brakes', text: 'Standing with the brakes on, waiting for a command.', enter: 'nothing else active', exit: 'any of the above' },
];

export const TRANSITIONS: readonly (readonly [ModeId | '*', ModeId, string])[] = [
  ['*', 'estop', 'E-stop radio / button / watchdog'],
  ['estop', 'idle', 'reset (standing)'],
  ['*', 'safe', 'exit-to-safe, upset, drive-stop fault'],
  ['safe', 'idle', 'reset (cause cleared)'],
  ['*', 'survival', 'SoC < 6 %'],
  ['survival', 'idle', 'SoC > 30 %'],
  ['manual', 'commsloss', 'link down 10 s'],
  ['commsloss', 'idle', 'link restored'],
  ['auto', 'hold', 'hold command, hold-stop fault'],
  ['hold', 'auto', 'resume, fault cleared'],
  ['idle', 'auto', 'mission accepted'],
  ['auto', 'idle', 'mission done / abort'],
  ['auto', 'nightpark', 'night park: asleep on the dock'],
  ['nightpark', 'idle', 'sunrise'],
  ['idle', 'manual', 'drive command'],
  ['manual', 'idle', 'drive timeout / stop'],
];

export interface ModeFlags {
  estop: boolean; safe: boolean; survival: boolean; commsLost: boolean; manual: boolean;
  hold: boolean; nightpark: boolean; mission: boolean;
}

/** Highest-ranked mode whose condition holds. */
export function resolveMode(f: ModeFlags): ModeId {
  if (f.estop) return 'estop';
  if (f.safe) return 'safe';
  if (f.survival) return 'survival';
  if (f.manual && f.commsLost) return 'commsloss';
  if (f.mission && f.hold) return 'hold';
  if (f.mission && f.nightpark) return 'nightpark';
  if (f.mission) return 'auto';
  if (f.manual) return 'manual';
  return 'idle';
}

export const rankOf = (m: ModeId): number => MODE_IDS.indexOf(m);
