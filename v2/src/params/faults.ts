// Fault catalogue: 21 line-replaceable units and their failure modes, with detection, automatic response and the
// operator procedure. docs/FAULT_PROCEDURES.md is generated from this file; systems/health.ts implements each mode
// and tests/fast/faults.test.ts injects every one. V1 source: src/sim/health.js (STRUT -> LFT and CLD -> PIN for
// the belly carry).

export interface Lru {
  readonly id: string; readonly name: string; readonly bay: string; readonly qty: number; readonly kg: number;
  readonly repair: 'field' | 'dock'; readonly minutes: number; readonly proto: string; readonly mtbfH: number;
}

export type Severity = 'caution' | 'warning' | 'critical';

export interface FaultMode {
  readonly id: string; readonly lru: string; readonly title: string; readonly instances: readonly string[];
  readonly severity: Severity; readonly detectS: number;
  readonly detect: string; readonly response: string; readonly operator: readonly string[];
}

const L = (id: string, name: string, bay: string, qty: number, kg: number, repair: 'field' | 'dock', minutes: number, proto: string,
  mtbfH: number): Lru => Object.freeze({ id, name, bay, qty, kg, repair, minutes, proto, mtbfH });

// MTBF values are [assumed] order-of-magnitude figures for the random-failure generator.
export const LRUS: readonly Lru[] = [
  L('FC', 'Flight computer, A/B hot standby', 'AV', 2, 6, 'field', 20, 'Raspberry Pi 5', 20000),
  L('PDU', 'Power distribution unit 400 V -> 28 V, A/B', 'AV', 2, 9, 'field', 25, 'buck converter', 30000),
  L('MC', 'Hub motor controller drawer', 'MC', 4, 11, 'field', 15, 'VEX V5 Smart Motor electronics', 15000),
  L('WHL', 'Wheel-end assembly (hub motor, gearbox, brake, resolver)', 'WHL', 6, 290, 'dock', 90, 'V5 motor + 4 in wheel', 25000),
  L('ENC', 'Wheel resolver cartridge', 'WHL', 6, 1.2, 'field', 20, 'V5 integrated encoder', 40000),
  L('LFT', 'Belly-lift roller-screw actuator', 'LFT', 4, 35, 'dock', 60, 'T8x2 lead screw + motor', 20000),
  L('BAT', 'Battery string drawer 37.5 kWh', 'BT', 4, 225, 'dock', 45, 'V5 battery', 50000),
  L('HAR', '400 V / data harness branch', 'AV', 8, 3, 'field', 40, 'harness', 80000),
  L('IMU', 'Inertial measurement unit, A/B', 'AV', 2, 4, 'field', 15, 'V5 inertial sensor', 30000),
  L('SUN', 'Sun sensor head', 'SNS', 1, 0.5, 'field', 10, 'n/a', 60000),
  L('LID', 'Hazard vision computer (depth from the nose camera)', 'SNS', 1, 2, 'field', 10, 'Raspberry Pi 4', 20000),
  L('CAM', 'Nose camera head with dust shield', 'SNS', 1, 1.5, 'field', 10, 'Pi camera', 30000),
  L('WIN', 'Sensor window electrodynamic dust shield', 'SNS', 0, 0, 'field', 10, '-', 5000),
  L('COM', 'Radio: surface network primary / UHF backup', 'AV', 2, 3, 'field', 15, 'Wi-Fi', 30000),
  L('HTR', 'Heater zone controller A/B', 'AV', 2, 2, 'field', 20, 'n/a', 50000),
  L('LOUV', 'Radiator louver actuator', 'RAD', 2, 5, 'field', 25, 'n/a', 40000),
  L('DCV', 'Radiator dust cover drive with spring release', 'RAD', 1, 4, 'field', 20, 'n/a', 40000),
  L('PIN', 'Belly-carry pin drive + detent', 'LFT', 2, 14, 'dock', 40, '8 mm pin + ball detent', 40000),
  L('LDC', 'Lift load cell', 'LFT', 4, 1, 'field', 20, 'load cell', 50000),
  L('ESL', 'E-stop hard-wired loop', 'AV', 1, 1, 'field', 20, 'V5 E-stop loop / 250 ms watchdog', 100000),
  L('CPL', 'Dock charge coupler (rover side)', 'BLY', 1, 18, 'dock', 30, 'dock charge pad', 30000),
];

const F = (m: FaultMode): FaultMode => Object.freeze(m);
const DRIVEN_WHEELS = ['FL', 'FR', 'RL', 'RR'] as const;
const ALL_WHEELS = ['FL', 'FR', 'ML', 'MR', 'RL', 'RR'] as const;

export const FAULT_MODES: readonly FaultMode[] = [
  F({ id: 'mc', lru: 'MC', title: 'Hub motor controller dropout', instances: DRIVEN_WHEELS, severity: 'warning', detectS: 0.5,
    detect: 'Controller heartbeat missing or phase current zero while torque is commanded.',
    response: 'Wheel declutched to free-roll; 3-wheel degraded skid steer with yaw-rate integral; speed limit 50 %.',
    operator: ['Confirm which hub dropped on the drive panel.', 'Continue to the dock at reduced speed.', 'Swap the MC drawer (field, 15 min).'] }),
  F({ id: 'seize', lru: 'WHL', title: 'Wheel-end seized (gearbox / bearing / brake)', instances: DRIVEN_WHEELS, severity: 'critical', detectS: 2,
    detect: 'Current at limit with zero resolver speed while the other wheels turn.',
    response: 'Stop; three brake-release jogs; if still locked the wheel drags: speed limit 0.3 m/s, no loaded pivots.',
    operator: ['Check the jog log.', 'Drive to the dock at crawl or request recovery.', 'Replace the wheel end at the dock (90 min).'] }),
  F({ id: 'idler_seize', lru: 'WHL', title: 'Idler wheel bearing seized (skids)', instances: ['ML', 'MR'], severity: 'caution', detectS: 3,
    detect: 'Idler resolver reads zero while the body moves faster than 0.2 m/s.',
    response: 'Speed limit 1.0 m/s; yaw bias compensated by the heading loop.', operator: ['Plan a dock visit; replace the wheel end.'] }),
  F({ id: 'cool', lru: 'WHL', title: 'Hub motor cooling path degraded', instances: DRIVEN_WHEELS, severity: 'caution', detectS: 30,
    detect: 'Winding temperature above the thermal model by more than 15 K.',
    response: 'Torque on that hub derated 50 %; others pick up the share.', operator: ['Inspect the hub thermal switch at the next dock visit.'] }),
  F({ id: 'enc', lru: 'ENC', title: 'Wheel resolver failure', instances: ALL_WHEELS, severity: 'caution', detectS: 0.5,
    detect: 'Resolver signal invalid or implausible against the neighbouring wheels.',
    response: 'Sensorless speed from back-EMF; odometry and slip estimate drop that wheel.', operator: ['Swap the resolver cartridge (field, 20 min).'] }),
  F({ id: 'lift', lru: 'LFT', title: 'Lift actuator jam / winding open', instances: ['1', '2', '3', '4'], severity: 'warning', detectS: 2,
    detect: 'Carriage position error above 2 cm for 2 s, or screw current at limit.',
    response: 'Lift stopped; self-locking screws hold the load. Carrying: continue at loaded limits. Not carrying: pickup aborted.',
    operator: ['Do not cycle the lift under load.', 'Deliver or set down at the dock; replace the actuator (60 min).'] }),
  F({ id: 'bat', lru: 'BAT', title: 'Battery string fault (cell short / BMS trip)', instances: ['1', '2', '3', '4'], severity: 'warning', detectS: 0.2,
    detect: 'String BMS trip or cell voltage spread above 50 mV.',
    response: 'String contactors open: capacity and power limit -25 %; range and reserve recomputed.',
    operator: ['Review the new range estimate.', 'Swap the string drawer at the dock (45 min).'] }),
  F({ id: 'runaway', lru: 'BAT', title: 'Battery cell thermal-runaway precursor', instances: ['1', '2', '3', '4'], severity: 'critical', detectS: 5,
    detect: 'String temperature rising faster than 1 K/min with no load cause.',
    response: 'Isolate the string, battery louvers forced open, drive stopped, heaters off on that string.',
    operator: ['Keep crew away; monitor the string temperature.', 'Replace the string at the dock once it is below 30 C.'] }),
  F({ id: 'pdu', lru: 'PDU', title: 'PDU converter failure', instances: ['A', 'B'], severity: 'warning', detectS: 0.1,
    detect: '28 V bus under-voltage on the active PDU.', response: 'Switch to the standby PDU; no redundancy left.',
    operator: ['Replace the failed PDU at the next stop (25 min).'] }),
  F({ id: 'imd', lru: 'HAR', title: '400 V insulation fault (bus to chassis)', instances: ['-'], severity: 'warning', detectS: 1,
    detect: 'Insulation monitor below 500 ohm/V.', response: 'Continue (IT-grounded bus tolerates one fault); return planned; a second fault shuts the bus.',
    operator: ['Return to the dock.', 'Locate the fault by branch isolation; replace the harness branch.'] }),
  F({ id: 'fc', lru: 'FC', title: 'Flight computer failure', instances: ['A', 'B'], severity: 'warning', detectS: 1,
    detect: 'Cross-strap heartbeat lost from the active computer.', response: 'Standby takes over within 1 s; rover held stopped during switchover.',
    operator: ['Power-cycle the failed computer.', 'Replace it if it does not return (20 min).'] }),
  F({ id: 'seu', lru: 'FC', title: 'Single-event upset, uncorrectable memory error', instances: ['-'], severity: 'caution', detectS: 0.1,
    detect: 'ECC uncorrectable error flag.', response: 'Computer reset to the standby; state restored from the last checkpoint; rover stopped.',
    operator: ['Resume the mission from the fault console.'] }),
  F({ id: 'imu', lru: 'IMU', title: 'IMU gyro failure (bias jump)', instances: ['A', 'B'], severity: 'caution', detectS: 3,
    detect: 'A/B gyro disagreement above 3 sigma, confirmed by the sun-sensor heading.', response: 'Bad IMU voted out; navigation on the other.',
    operator: ['Recalibrate at the next stop; replace the IMU (15 min).'] }),
  F({ id: 'sun', lru: 'SUN', title: 'Sun sensor failure', instances: ['-'], severity: 'caution', detectS: 5,
    detect: 'No valid sun vector while the sun is above 2 deg.', response: 'Heading by gyro only; heading drift budget tracked.',
    operator: ['Replace the head (10 min).'] }),
  F({ id: 'lidar', lru: 'LID', title: 'Hazard vision failure', instances: ['-'], severity: 'warning', detectS: 0.5,
    detect: 'No depth frames or every frame invalid.', response: 'Range sensors (left, right, rear) and the stored map only; speed limit 1.0 m/s.',
    operator: ['Restart the vision process; if it stays down, swap the vision computer (10 min).'] }),
  F({ id: 'ldust', lru: 'WIN', title: 'Dust on the camera lens', instances: ['-'], severity: 'caution', detectS: 2,
    detect: 'Depth confidence range below 60 % of nominal on open ground.', response: 'Dust-shield cycle; speed limited to the stopping distance inside the reduced range.',
    operator: ['If it does not clear, wipe the lens at the next stop.'] }),
  F({ id: 'cam', lru: 'CAM', title: 'Camera failure', instances: ['-'], severity: 'warning', detectS: 0.5,
    detect: 'No frames.', response: 'One camera feeds hazards and fiducials, so both are lost: range sensors and the stored map only, speed limit 1.0 m/s; fiducial line-up falls back to the range-sensor edge fit (wider tolerance).',
    operator: ['Swap the camera head (10 min).'] }),
  F({ id: 'cdust', lru: 'WIN', title: 'Dust on the camera window', instances: ['-'], severity: 'caution', detectS: 2,
    detect: 'Image contrast below threshold.', response: 'Dust-shield cycle; fiducial sigma doubled until clear.', operator: ['Wipe at the next stop.'] }),
  F({ id: 'com', lru: 'COM', title: 'Radio failure', instances: ['P', 'B'], severity: 'caution', detectS: 1,
    detect: 'Link heartbeat lost on the active radio.', response: 'Switch to the backup radio.', operator: ['Replace the radio (15 min).'] }),
  F({ id: 'htr', lru: 'HTR', title: 'Heater zone controller fails off', instances: ['A', 'B'], severity: 'warning', detectS: 60,
    detect: 'Zone temperature 5 K under its set point while heat is commanded.', response: 'Other zone controller takes the heaters.',
    operator: ['Replace the controller before the night (20 min).'] }),
  F({ id: 'louver', lru: 'LOUV', title: 'Radiator louver actuator stuck', instances: ['L', 'R'], severity: 'caution', detectS: 30,
    detect: 'Louver position does not follow its command.', response: 'Stuck open: heaters compensate, night margin recomputed. Stuck shut: avionics power derated.',
    operator: ['Replace the actuator (25 min).'] }),
  F({ id: 'cover', lru: 'DCV', title: 'Radiator dust cover drive stuck shut', instances: ['-'], severity: 'warning', detectS: 60,
    detect: 'Cover position switch reads shut while the covers are commanded open.',
    response: 'Spring release fires: the covers latch open (fail-safe: dust over heat). Dust now builds up while driving.',
    operator: ['Check the vault temperature and radiator dust on the thermal panel.', 'Run the dust shield at each stop.',
      'Swap the cover drive and re-stow the spring release (field, 20 min).'] }),
  F({ id: 'pin', lru: 'PIN', title: 'Pin drive / detent fault', instances: ['1', '2'], severity: 'warning', detectS: 0.5,
    detect: 'Pin-seated switches disagree with the pin drive position.', response: 'Carrying: detents hold, decel limit halved. Pickup: capture aborted.',
    operator: ['Set the cargo down at the dock; service the pin drive (40 min).'] }),
  F({ id: 'lcell', lru: 'LDC', title: 'Lift load cell failure', instances: ['1', '2', '3', '4'], severity: 'caution', detectS: 1,
    detect: 'Reading differs from the other three and the screw current model by more than 20 %.', response: 'Voted out; load from the other cells.',
    operator: ['Replace the load cell (20 min).'] }),
  F({ id: 'estop', lru: 'ESL', title: 'E-stop loop open circuit', instances: ['-'], severity: 'critical', detectS: 0.05,
    detect: 'Loop current lost.', response: 'Hard stop (fail-safe): drive disabled until the loop is restored and reset.',
    operator: ['Inspect the loop and connectors.', 'Reset the E-stop from the fault console.'] }),
  F({ id: 'hb', lru: 'ESL', title: 'Drive link heartbeat lost (250 ms watchdog)', instances: ['-'], severity: 'critical', detectS: 0.25,
    detect: 'No heartbeat packet for 250 ms on the drive link.', response: 'Watchdog kills drive power; E-stop latched until reset.',
    operator: ['Check the drive link harness.', 'Reset the latched stop from the fault console.'] }),
  F({ id: 'coupler', lru: 'CPL', title: 'Dock charge coupler will not mate', instances: ['-'], severity: 'warning', detectS: 30,
    detect: 'No pilot handshake within 30 s of parking.', response: 'Re-park: back out 3 m and re-approach, twice.',
    operator: ['Inspect the coupler for dust.', 'Replace the coupler at the dock (30 min).'] }),
];

export const FAULT_IDS = FAULT_MODES.map((f) => f.id);

/**
 * Spares (assumed): a field kit carried on the rover (light units a crew member or the arm kit can swap in the field)
 * and the depot at the power dock. Docking tops the kit up from the depot. Each swap of a failed unit uses one spare;
 * cleaning the sensor window (WIN, no hardware) needs none.
 */
export const SPARES: Readonly<Record<string, { readonly kit: number; readonly depot: number }>> = {
  FC: { kit: 1, depot: 1 }, PDU: { kit: 1, depot: 1 }, MC: { kit: 1, depot: 2 }, WHL: { kit: 0, depot: 2 }, ENC: { kit: 2, depot: 2 },
  LFT: { kit: 0, depot: 1 }, BAT: { kit: 0, depot: 1 }, HAR: { kit: 1, depot: 2 }, IMU: { kit: 1, depot: 1 }, SUN: { kit: 1, depot: 1 },
  LID: { kit: 1, depot: 1 }, CAM: { kit: 1, depot: 1 }, WIN: { kit: 0, depot: 0 }, COM: { kit: 1, depot: 1 }, HTR: { kit: 1, depot: 1 },
  LOUV: { kit: 1, depot: 1 }, DCV: { kit: 1, depot: 1 }, PIN: { kit: 0, depot: 1 }, LDC: { kit: 2, depot: 2 }, ESL: { kit: 1, depot: 1 },
  CPL: { kit: 0, depot: 1 },
};

/** Mass of the rover's field spares kit (kg). */
export const KIT_KG = LRUS.reduce((m, l) => m + (SPARES[l.id]?.kit ?? 0) * l.kg, 0);
