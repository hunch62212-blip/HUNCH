// Lunar environment: gravity, sun, Earth, regolith.
import { assumed, cited, derived, SRC, vals } from './types.ts';
import { DEG, HOUR } from './units.ts';

export const MOON = {
  g: cited(1.62, 'm/s^2', SRC.IAU, 'surface gravity'),
  radius: cited(1737400, 'm', SRC.IAU, 'mean radius, horizon curvature of the far terrain'),
  solarConstant: cited(1361, 'W/m^2', 'TSIS-1 total solar irradiance at 1 AU'),
  synodicS: cited(2551443, 's', SRC.IAU, '29.530589 d synodic month: one lunar day + night'),
  nightS: cited(354 * HOUR, 's', SRC.SPEC, 'lunar night used for the night-park requirement'),
  albedo: assumed(0.12, '-', 'regolith bond albedo (mare-highland mid value)'),
  sinkDayK: cited(230, 'K', SRC.V1, 'effective terrain view sink by day (V1 THERMAL)'),
  sinkNightK: cited(100, 'K', SRC.V1, 'effective sink at night (V1 THERMAL)'),
  skyViewFraction: cited(0.5, '-', SRC.V1, 'radiator view factor to sky (vertical panels)'),
} as const;

// Demo sun model from the brief: elevation = 10 sin(2 pi phase) - 1 deg (a polar site: the sun circles low).
export const SUN = {
  elevAmp: cited(10 * DEG, 'rad', SRC.SPEC, 'elevation = elevAmp sin(2 pi phase) + elevOffset'),
  elevOffset: cited(-1 * DEG, 'rad', SRC.SPEC),
  az0: assumed(205 * DEG, 'rad', 'sun azimuth at phase 0 (from north, clockwise)'),
  phase0: assumed(0.25, '-', 'start phase: highest sun, 9 deg'),
  demoDayS: assumed(900, 's', 'length of one full day/night cycle in demo sun mode'),
  angularRadius: cited(0.2666 * DEG, 'rad', SRC.IAU, 'solar disc radius seen from the Moon'),
} as const;

export const EARTH = {
  // at the pole Earth's azimuth is set by the site grid (it sits over the 0 deg meridian), so it is placed where the
  // default chase, hero and free cameras look; the sun starts 65 deg further round
  az: assumed(140 * DEG, 'rad', 'Earth azimuth seen from the site (north = -Z world)'),
  el: assumed(10 * DEG, 'rad', 'Earth elevation; polar sites see Earth low on the horizon'),
  oneWayDelayS: cited(2.6, 's', SRC.SPEC, 'one-way command delay incl. ground processing'),
} as const;

export const REGOLITH = {
  n: cited(1.0, '-', SRC.WONG, 'Bekker sinkage exponent'),
  kc: cited(1400, 'N/m^2', SRC.WONG, 'cohesive modulus (N/m^(n+1))'),
  kphi: cited(820000, 'N/m^3', SRC.WONG, 'frictional modulus (N/m^(n+2))'),
  c: cited(170, 'Pa', SRC.WONG, 'cohesion'),
  phi: cited(35 * DEG, 'rad', SRC.WONG, 'internal friction angle'),
  K: cited(0.018, 'm', SRC.WONG, 'Janosi-Hanamoto shear deformation modulus'),
  bulk: assumed(1500, 'kg/m^3', 'near-surface bulk density (Carrier range, top 15 cm)'),
  varyAmp: assumed(0.3, '-', 'kc, kphi, c scale by 1 +- amp over patches'),
  varyPhi: assumed(3 * DEG, 'rad', 'friction angle variation'),
  varyScale: assumed(45, 'm', 'patch size of the soil variation'),
  zMax: assumed(0.5, 'm', 'sinkage limit of the model (hub buried beyond it)'),
  latEff: assumed(0.92, '-', 'lateral shear strength / longitudinal (no cleat bite sideways)'),
  latK: assumed(1.6 * 0.018, 'm', 'lateral shear deformation modulus'),
  slipSinkK: assumed(0.55, '-', 'slip sinkage: z = z0 (1 + slipSinkK |s|^slipSinkExp)'),
  slipSinkExp: assumed(1.5, '-', 'slip sinkage exponent'),
  cleatGain: assumed(1.12, '-', 'chevron cleat gain on the shear area (V1 traction mu 0.79 at nominal load)'),
} as const;

export const ENV = vals(MOON);
export const SUNV = vals(SUN);
export const EARTHV = vals(EARTH);
export const SOIL = vals(REGOLITH);

export const SUN_DERIVED = {
  nightFractionDemo: derived(0.5 + Math.asin(-SUN.elevOffset.value / SUN.elevAmp.value) / Math.PI, '-', '0.5 + asin(-offset/amp)/pi',
    'share of the demo cycle with the sun centre below the horizon'),
} as const;
