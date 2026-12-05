// Scout robot (SCOUT-1) and the optional arm kit for arm-handled cargo modules (ACM). V1 sources: src/sim/scout.js
// (3x scale of the team's tracked rover) and config.js ARM / ACM tolerances (prototype values x K, times x sqrt K).
import { assumed, vals } from './types.ts';
import { DEG } from './units.ts';

export const SCOUT = {
  length: assumed(1.05, 'm', 'SCOUT-1 track length (V1 scout.js)'),
  width: assumed(0.88, 'm', 'SCOUT-1 width (V1)'),
  height: assumed(0.8, 'm', 'SCOUT-1 height (V1)'),
  mass: assumed(24, 'kg', 'SCOUT-1 mass (V1)'),
  vMax: assumed(3.6, 'm/s', 'SCOUT-1 top speed (V1)'),
  accel: assumed(0.8, 'm/s^2', 'SCOUT-1 acceleration'),
  yawRate: assumed(1.2, 'rad/s', 'SCOUT-1 pivot rate'),
  stepMax: assumed(0.13, 'm', 'largest rock step the tracks climb (V1)'),
  slopeMax: assumed(25 * DEG, 'rad', 'steepest slope the scout drives (V1)'),
  lidarRange: assumed(14, 'm', 'scout hazard-mapping range (V1; the scout keeps its own small LiDAR, the rover has none)'),
  lead: assumed(70, 'm', 'distance the scout runs ahead along the route (V1)'),
  separation: assumed(22, 'm', 'minimum distance kept from the rover (V1)'),
  batteryWh: assumed(1500, 'Wh', 'scout pack'),
  driveW: assumed(260, 'W', 'scout traction power at top speed'),
  hotelW: assumed(45, 'W', 'scout avionics, LiDAR and radio'),
  parkedW: assumed(12, 'W', 'scout parked: radio and avionics asleep'),
  probe: assumed(2.0, 'm', 'look-ahead distance of the scout hazard check'),
  scanHz: assumed(1, 'Hz', 'scout hazard map update rate'),
  avoid: assumed(7, 'm', 'clearance the scout keeps from the rover centre when it passes'),
} as const;

export const ARM = {
  shoulderX: assumed(1.2, 'm', 'arm tower position, body x (mass item arm_L / arm_R)'),
  shoulderY: assumed(4.8, 'm', 'shoulder height above the ground at ride height (mass item arm_L / arm_R)'),
  shoulderZ: assumed(1.43, 'm', 'arm tower half spacing, body z'),
  link1: assumed(2.2, 'm', 'upper arm; V1 200 mm x K = 1.63 m cannot reach an ACM in front of the full-scale deck'),
  link2: assumed(2.2, 'm', 'forearm (as link1)'),
  hookDrop: assumed(0.4, 'm', 'hook below the wrist (V1 ~50 mm x K)'),
  deckX: assumed(-1.0, 'm', 'body x of the ACM centre when placed on the deck'),
  deckY: assumed(4.5, 'm', 'deck top above the ground (deck underside + thickness)'),
  jointRate: assumed(0.12, 'rad/s', 'joint slew rate'),
  rated: assumed(3000, 'kg', 'ACM rated mass for the two-arm lift'),
  overload: assumed(1.15, '-', 'load-cell trip as a multiple of the rated weight (V1)'),
  standoff: assumed(0.25, 'm', 'park standoff from the rover front to the ACM face (V1)'),
  latTol: assumed(0.057, 'm', 'lateral grasp tolerance (V1 7 mm x K)'),
  yawTol: assumed(3 * DEG, 'rad', 'yaw grasp tolerance (V1)'),
  alongTol: assumed(0.33, 'm', 'along-track grasp tolerance (V1 40 mm x K)'),
  retries: assumed(2, '-', 'grasp retries before the pickup aborts (V1)'),
  seatTimeout: assumed(57, 's', 'deck seat timeout (V1 20 s x sqrt K)'),
  latchS: assumed(4, 's', 'deck latch drive time'),
  seatTilt: assumed(5 * DEG, 'rad', 'deck tilt beyond which the ACM will not seat on its locators'),
  clearance: assumed(0.3, 'm', 'ACM base clearance over the deck edge while it is carried'),
  powerW: assumed(2400, 'W', 'both arms slewing'),
  holdW: assumed(300, 'W', 'brakes and electronics while the arms hold a load'),
} as const;

export const SC = vals(SCOUT);
export const AR = vals(ARM);
