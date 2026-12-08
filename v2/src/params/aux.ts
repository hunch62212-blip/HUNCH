// The optional arm kit for arm-handled cargo modules (ACM). V1 source: config.js ARM / ACM tolerances (prototype values x K, times x sqrt K).
import { assumed, vals } from './types.ts';
import { DEG } from './units.ts';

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

export const AR = vals(ARM);
