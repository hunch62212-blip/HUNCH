// AEGIS-V2 vehicle: the AEGIS-V1 design at 1:1 of the 1:8.16 prototype. Body frame: origin on the ground under the
// rover centre at nominal (undeflected) ride, +X forward, +Y up, +Z right. Wheel order everywhere: FL FR ML MR RL RR.
import { assumed, cited, derived, SRC, vals } from './types.ts';
import { DEG } from './units.ts';

const K = 8.16;
const k = (v: number): number => +(v * K).toFixed(3);
const BC_SCALE = 12192 / 560; // belly-carry CAD module print scale (V1 BELLY_CARRY)

export const GEOM = {
  xFront: cited(k(0.24), 'm', SRC.CAD, 'front wheel station'),
  xMid: cited(0, 'm', SRC.CAD, 'middle (idler) wheel station'),
  xRear: cited(-k(0.24), 'm', SRC.CAD, 'rear wheel station'),
  halfTrack: cited(k(0.235), 'm', SRC.CAD, 'wheel plane |z|; track 3.835 m'),
  wheelR: cited(k(0.065), 'm', SRC.CAD, '1.06 m woven steel hoop tyre'),
  wheelW: cited(k(0.075), 'm', SRC.CAD),
  rockerPivotX: derived(0, 'm', '(xFront + 2 xBogie) / 3', 'equal static wheel loads'),
  rockerPivotY: cited(1.5, 'm', SRC.V1, 'V1 bogie hardpoint ks(3.0)'),
  bogiePivotX: derived(-k(0.24) / 2, 'm', '(xMid + xRear) / 2'),
  bogiePivotY: assumed(0.95, 'm', 'bogie pivot height'),
  linkZ: assumed(2.35, 'm', 'rocker/bogie beams run outboard of the tyres so the module passes between the wheel rows'),
  rockerLimit: assumed(25 * DEG, 'rad', 'rocker travel each way'),
  bogieLimit: assumed(35 * DEG, 'rad', 'bogie travel each way'),
  jointRegK: assumed(400, 'N m/rad', 'tiny centring spring so an unloaded massless link has a defined pose'),
  bodyLength: cited(2 * k(0.3), 'm', SRC.CAD, 'frame length'),
  bodyWidth: cited(2 * k(0.302), 'm', SRC.CAD, 'frame width'),
  deckUnderY: derived(4.0, 'm', 'module top on skids 3.318 m + 0.682 m drive-over clearance', 'carriage plate retracted'),
  deckThick: assumed(0.5, 'm', 'deck box depth'),
  sideFrameZ: assumed(2.35, 'm', 'gantry side frames, outboard of the tyres'),
  tunnelHalf: derived(k(0.235) - k(0.075) / 2, 'm', 'halfTrack - wheelW / 2', 'inner tyre face; module half-width 1.5 m'),
} as const;

export const DRIVE = {
  peakTorque: cited(8400, 'N m', SRC.SPEC, 'hub motor peak at the wheel (traction-limited in use)'),
  brakeTorque: cited(13500, 'N m', SRC.SPEC, 'hub brake'),
  noLoadSpeed: cited(300 / Math.sqrt(K) * 2 * Math.PI / 60, 'rad/s', SRC.V1, '300 rpm prototype / sqrt(K) (V1 scaling)'),
  kp: cited(2812, 'N m s/rad', SRC.V1, 'wheel speed PI'),
  ki: cited(1562, 'N m/rad', SRC.V1),
  efficiency: assumed(0.86, '-', 'motor + gearbox efficiency'),
  motorThermalR: assumed(0.05, 'K/W', 'winding to hub'),
  motorThermalC: assumed(30000, 'J/K', 'winding heat capacity'),
  idlerDrag: assumed(15, 'N m', 'idler bearing Coulomb drag (V1 DRIVE)'),
  idlerViscous: assumed(4, 'N m s/rad', 'idler bearing viscous drag (V1 DRIVE)'),
  tractionMu: assumed(0.79, '-', 'regolith traction coefficient (tan 35 + cohesion share), V1'),
  tractionMargin: assumed(1.1, '-', 'torque cap = margin x mu x Fz x r on each driven wheel'),
  speedCap: assumed(1.0, 'm/s', 'operator hard cap 2026-12-06: no setpoint, mission or manual drive exceeds it'),
  speedEmpty: assumed(1.0, 'm/s', 'operator cap 2026-12-06 (was 5.0 m/s, V1 LRV class)'),
  speedLoaded: assumed(0.8, 'm/s', 'operator cap 2026-12-06 (was 2.5 m/s, V1)'),
  accelCap: assumed(0.3, 'm/s^2', 'operator hard cap 2026-12-06 on the setpoint ramp (E-stop excepted)'),
  accelLon: assumed(0.3, 'm/s^2', 'operator cap 2026-12-06 (was 0.75, V1)'),
  accelLonLoaded: cited(0.2, 'm/s^2', SRC.V1, 'nose-over limit loaded'),
  accelLat: cited(0.8, 'm/s^2', SRC.V1),
  accelLatLoaded: cited(0.35, 'm/s^2', SRC.V1),
  yawAccel: cited(0.14, 'rad/s^2', SRC.V1),
  brakeCap: derived(+(0.79 * 4 / 6 * 1.62).toFixed(3), 'm/s^2', 'mu x 4/6 x g', 'only the 4 driven wheels brake; E-stop decel'),
  climbMax: derived(+(0.85 * k(0.065)).toFixed(3), 'm', '0.85 x wheelR', 'edge a driven wheel can roll up'),
  tyreK: assumed(210000, 'N/m', 'hoop tyre radial stiffness (V1 x unsprung ratio)'),
  tyreC: assumed(3500, 'N s/m', 'hoop tyre radial damping'),
  wheelMass: assumed(90, 'kg', 'wheel + hub rotating mass'),
  wheelInertia: assumed(15, 'kg m^2', 'wheel spin inertia'),
  copperK: assumed(4.25e-5, 'W/(N m)^2', 'hub winding loss = k tau^2 (about 3 kW per hub at peak torque)'),
  regenEff: assumed(0.6, '-', 'share of braking power returned to the pack'),
  tcsSlip: assumed(0.4, '-', 'traction control: per-wheel slip ratio above which the hub torque limit is cut (Janosi thrust is near its peak by then; more slip only digs in)'),
  tcsCut: assumed(4, '1/s', 'traction control: torque-limit cut rate per unit excess slip'),
  tcsRecover: assumed(0.8, '1/s', 'traction control: torque-limit recovery rate once the wheel grips'),
  tcsMinSpeed: assumed(0.25, 'm/s', 'traction control acts only above this ground speed (slip ratio meaningless at a crawl)'),
  tcsFloor: assumed(0.25, '-', 'traction control: lowest torque-limit share (keeps the rover able to climb out)'),
  slideVy: assumed(0.08, 'm/s', 'anti-slide: mean lateral wheel slide above which the governor slows the rover'),
  slipTarget: assumed(0.3, '-', 'slip limiter: a driven rim may turn at most this fraction faster than the ground (middle idler wheel speed); Janosi thrust is about 80 % mobilised there and slip sinkage stays small; swept 0.12-0.4 on 15-20 deg climbs'),
  slipV0: assumed(0.06, 'm/s', 'slip limiter: rim-speed allowance over the ground speed at a standstill (lets the rover break away from rest)'),
} as const;

/** Auto counterbalance: the two battery packs (900 kg) ride on a cross-slide (fore-aft ball screws on a lateral rail)
 *  and are driven toward the uphill side / against the acceleration so the CoM stays over the support polygon centre. */
export const BALLAST = {
  mass: derived(900, 'kg', 'battery_L + battery_R (params/mass.ts)'),
  travelX: assumed(0.9, 'm', 'fore-aft stroke each way of the pack rails'),
  travelZ: assumed(0.45, 'm', 'lateral stroke each way of the cross-slide'),
  rate: assumed(0.12, 'm/s', 'ball-screw slide speed'),
  gain: assumed(1.0, '-', 'share of the ideal CoM correction commanded (1 = put the CoM over the polygon centre if stroke allows)'),
  deadband: assumed(0.01, 'm', 'no move for smaller errors (saves the screw and the pack harness)'),
} as const;

export const LIFT = {
  bcScale: cited(+BC_SCALE.toFixed(3), '-', SRC.BC, 'module print 560 mm (differs from K = 8.16; see DECISIONS.md)'),
  stroke: derived(+(0.0404 * BC_SCALE).toFixed(3), 'm', '40.4 mm x bcScale'),
  pinPitch: derived(+(0.2 * BC_SCALE).toFixed(3), 'm', '200 mm x bcScale', 'two pins along x'),
  pinDia: derived(+(0.008 * BC_SCALE).toFixed(3), 'm', '8 mm x bcScale'),
  captureLat: derived(+((0.0077 - 0.004) * BC_SCALE).toFixed(4), 'm', '(lead-in radius - pin radius) x bcScale'),
  captureAxial: derived(+((0.0077 - 0.004) * BC_SCALE).toFixed(4), 'm', 'same cone: front-to-back window'),
  captureYaw: derived(+((0.0077 - 0.004) / 0.1).toFixed(4), 'rad', 'window / half pin pitch'),
  padH: derived(+(0.01 * BC_SCALE).toFixed(3), 'm', '10 mm x bcScale', 'spine pad on the module top'),
  skidH: assumed(0.1, 'm', 'module skids: bottom of the module above ground when parked'),
  speed: assumed(0.06, 'm/s', 'roller-screw carriage speed'),
  screws: cited(4, '-', SRC.BC, '4 self-locking lead screws'),
  screwRatingN: assumed(25000, 'N', 'axial rating per full-scale screw'),
  detentHoldN: assumed(30000, 'N', 'ball-detent hold per pin before it pulls out'),
  eff: cited(0.6, '-', SRC.V1, 'electro-mechanical lift efficiency (V1 strut eff)'),
  hotelW: assumed(40, 'W', 'lift controller idle'),
  liftK: assumed(2e6, 'N/m', 'screw + carriage stiffness: the module weight moves onto the rover over about 12 mm of travel'),
} as const;

export const PORT = {
  openingD: cited(2.0, 'm', SRC.V1),
  vestibuleLen: cited(2.4, 'm', SRC.V1),
  vestibuleW: cited(6.0, 'm', SRC.V1),
  maxPushN: cited(6000, 'N', SRC.V1),
  softCaptureN: cited(750, 'N', SRC.V1),
  bellowsFree: assumed(0.06, 'm', 'soft-capture bellows proud of the collar (V1)'),
  bellowsK: assumed(31000, 'N/m', 'bellows stiffness (V1)'),
  bellowsC: assumed(20000, 'N s/m', 'bellows damping (V1)'),
  captureGap: assumed(0.036, 'm', 'latches fire at this bellows compression (V1)'),
  captureLat: assumed(0.05, 'm', 'guide-collar capture window, lateral and vertical, at the module tip'),
  captureYaw: assumed(2 * DEG, 'rad', 'guide-collar capture window, yaw'),
  latchS: assumed(2.0, 's', 'hard-capture latch drive time'),
  sealDust: assumed(0.1, '-', 'fraction of seal track contaminated before the outer wiper passes'),
  wipeEfficiency: assumed(0.9, '-', 'fraction of contamination removed by sacrificial outer wiper'),
  cleanDecay: assumed(0.00001, '1/s', 'clean inner seal pressure decay constant'),
  dustDecay: assumed(0.01, '1/s', 'added decay constant per unit residual contamination'),
  maxLoss: assumed(0.005, '-', 'maximum fractional pressure loss during isolated hold, demo criterion'),
  leakCheckS: assumed(30, 's', 'vestibule leak check'),
  hatchS: assumed(12, 's', 'hatch open time'),
} as const;

export const G = vals(GEOM);
export const D = vals(DRIVE);
export const L = vals(LIFT);
export const BAL = vals(BALLAST);
export const P = vals(PORT);

export const WHEELS = ['FL', 'FR', 'ML', 'MR', 'RL', 'RR'] as const;
export type WheelId = (typeof WHEELS)[number];
export const DRIVEN: readonly boolean[] = [true, true, false, false, true, true];

/** Nominal wheel-centre positions in the body frame (undeflected, on flat ground). */
export function wheelStations(): { x: number; y: number; z: number }[] {
  const xs = [G.xFront, G.xFront, G.xMid, G.xMid, G.xRear, G.xRear];
  return xs.map((x, i) => ({ x, y: G.wheelR, z: i % 2 === 0 ? -G.halfTrack : G.halfTrack }));
}

export const LIFT_DERIVED = (() => {
  const moduleR = 1.5;
  const axisParked = L.skidH + moduleR;
  const padTop = axisParked + moduleR + L.padH;
  const engage = G.deckUnderY - padTop;
  return {
    axisParked: derived(axisParked, 'm', 'skidH + module radius'),
    padTop: derived(+padTop.toFixed(3), 'm', 'parked module top + spine pad'),
    engageTravel: derived(+engage.toFixed(3), 'm', 'deckUnderY - padTop', 'carriage travel down to the pad (<= stroke)'),
    axisCarried: derived(+(axisParked + engage).toFixed(3), 'm', 'axisParked + engageTravel', 'module axis when carried = habitat port centre height'),
  } as const;
})();
