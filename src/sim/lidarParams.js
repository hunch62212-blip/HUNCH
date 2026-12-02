// Ouster OS1-32 LiDAR: datasheet constants and the return model used by sensors.js. Pure functions, no sim state, so the
// unit test (tests/unit_lidar.mjs) checks the same code the simulator runs. Every number is either from the datasheet
// (DS = Ouster OS1 datasheet rev7 v3.1, REV 02/2025, https://data.ouster.io/downloads/datasheets/datasheet-rev7-v3p1-os1.pdf),
// derived from datasheet numbers (DERIVED, formula given), or tagged [ASSUMED] with the reason. docs/LIDAR_OS1.md has the table.

export const OS1_DATASHEET = 'https://data.ouster.io/downloads/datasheets/datasheet-rev7-v3p1-os1.pdf';
export const OS1_MANUAL = 'https://data.ouster.io/downloads/hardware-user-manual/hardware-user-manual-rev7-os1.pdf';

export const OS1 = {
  model: 'Ouster OS1-32 (rev7, FW 3.1)',
  channels: 32,                                   // DS: 32 / 64 / 128 channel options
  vFovDeg: 42.4, vTopDeg: 21.2, vBotDeg: -21.2,    // DS: vertical FOV 42.4 deg (+21.2 to -21.2), +-1.0 deg
  // DS operating modes: columns per rotation x rotation rate. 2048 x 20 does not exist.
  modes: { '512x10': [512, 10], '512x20': [512, 20], '1024x10': [1024, 10], '1024x20': [1024, 20], '2048x10': [2048, 10] },
  // DS range at >90 % detection probability, 100 klx sunlight, 1024 @ 10 Hz: 170 m on an 80 % Lambertian target, 90 m on 10 %
  range: { rho80: 170, rho10: 90, pd: 0.90, sunKlx: 100 },
  minRangeM: 0.5,                                 // DS: 0.5 m default (0.3 m and 0.0 m are options)
  maxCastM: 200,                                  // [ASSUMED] ray-cast limit: the 80 % range (170 m) plus margin for >80 % targets in the dark
  sigma0M: 0.005,                                 // DS precision 1 sigma, min +-0.5 cm (beyond 1 m, 1024 @ 10)
  sigmaMaxM: 0.03,                                // DS precision max +-3 cm: 10 % target at 90 m (DS precision chart)
  accuracyM: 0.025,                               // DS accuracy +-2.5 cm on Lambertian targets 0.1-100 %
  rangeResM: 0.001,                               // DS range resolution 0.1 cm
  divergenceDeg: 0.18,                            // DS beam divergence 0.18 deg FWHM
  exitBeamM: 0.0095,                              // DS beam diameter at aperture 9.5 mm
  wavelengthNm: 865,                              // DS 865 nm, Class 1
  falsePosRate: 1e-4,                             // DS false positive rate 1 / 10 000
  angAccDeg: 0.01,                                // DS angular sampling accuracy +-0.01 deg
  returns: 2,                                     // DS up to 2 returns (strongest, farthest or nearest first)
  pointsPerSec: 1310720,                          // DS 32 ch: 32 x 2048 x 10 x 2 returns
  power: { nomW: 16, minW: 14, maxW: 20, coldPeakW: 28, supplyMinW: 30 },  // DS 14-20 W, 16 W nominal, 28 W peak at -40 C start
  tempC: { op: [-40, 60], derate: [53, 60], derateMax: 0.20, storage: [-40, 85] }, // DS: range reduced automatically up to 20 % from 53 to 60 C
  mech: { diaM: 0.087, hM: 0.05835, hCapM: 0.0742, massKg: 0.430, massRadialCapKg: 0.502, massHaloCapKg: 0.522, bottomMount: '4x M3 + 2x 2 mm pins' }, // DS mechanical
  imuHz: 100,                                     // DS IMU IAM-20680HT at 100 Hz
};

// DERIVED: detection-range power law R90(rho) = 90 m x (rho / 0.10)^GAMMA through both datasheet points (90 m @ 10 %, 170 m @ 80 %).
// GAMMA = ln(170 / 90) / ln(8) = 0.306 (a pure 1/R^2 link would give 0.5; the datasheet ranges are flatter: background and saturation).
export const GAMMA = Math.log(OS1.range.rho80 / OS1.range.rho10) / Math.log(0.80 / 0.10);

// Return model constants (sources inline). Kept apart from OS1 so the datasheet block stays a pure transcription.
export const RET = {
  detSlope: 20,       // [ASSUMED] logistic slope in ln(R90 / R): Pd falls 90 % -> 10 % from R90 to 0.80 R90
  sunKlxMoon: 133,    // DERIVED: 1361 W/m2 solar constant x ~98 lm/W (no atmosphere) = 133 klx; datasheet range is at 100 klx
  darkTerm: 0.05,     // [ASSUMED] detector dark/electronic noise as an equivalent background (reflectance x klx/100): sets the night gain (+18 % range)
  oppBs: 0.8,         // [ASSUMED] Hapke opposition-surge amplitude for lunar regolith (B0 ~ 0.8-1.0; Hapke 1993, LOLA zero-phase albedo)
  oppH: 0.06,         // [ASSUMED] Hapke opposition width h for regolith (0.05-0.07)
  glareDeg: 12,       // [ASSUMED] = LIGHT.glareDeg: receiver sees the sun within this cone of the beam
  glareSatDeg: 1.5,   // [ASSUMED] sun disk (0.27 deg radius) + divergence + receiver pixel: detector saturated, no return
  glareGain: 40,      // [ASSUMED] background (100 klx units) added at the saturation edge, falling as (1 - a / glareDeg)^2
  biasSigmaM: 0.008,  // [ASSUMED] per-beam systematic range bias, clipped to the datasheet +-2.5 cm accuracy
  grazingK: 0.10,     // [ASSUMED] range jitter = grazingK x footprint range-spread (footprint / tan grazing), capped at grazingMaxM
  grazingMaxM: 0.15,
  splitM: 0.6,        // [ASSUMED] two surfaces closer than this along one beam merge into one smeared peak (pulse width ~4 ns)
  dust: { blobR: 0.9, kappa: 0.0025, phantomK: 0.3 }, // [ASSUMED] wheel-spray cloud: radius m; optical depth per (m/s of emission x m chord); phantom share
};

// Materials by sim hit kind (0 terrain, 1 rock, 2 structure, 3 cargo). [ASSUMED] values with reasons:
//   terrain  0.07-0.12 (task spec; lunar normal albedo at 0.86 um), per-cell variation, full opposition surge
//   rock     0.10-0.16 (fresher, less mature surface), dust-coated so a weaker surge
//   structure 0.45 (lander / habitat white paint and MLI, diffuse), no surge
//   cargo    0.60 (white thermal paint on the module), no surge
export const MATERIAL = [
  { name: 'regolith', rho: [0.07, 0.12], surge: 1.0 },
  { name: 'rock', rho: [0.10, 0.16], surge: 0.6 },
  { name: 'structure', rho: [0.45, 0.45], surge: 0 },
  { name: 'cargo', rho: [0.60, 0.60], surge: 0 },
];

/** 32 beam elevations, deg, channel 0 at the top (Ouster numbering). [ASSUMED] uniform spacing: the rev7 OS1-32 ships with uniform,
 *  gradient, above- or below-horizon beam spacing (hardware manual) and each unit's calibrated table is read from the sensor
 *  (get_beam_intrinsics); uniform across the datasheet 42.4 deg is the nominal table. */
export function beamElevationsDeg(n = OS1.channels) {
  const out = new Float64Array(n);
  for (let c = 0; c < n; c++) out[c] = OS1.vTopDeg - c * (OS1.vTopDeg - OS1.vBotDeg) / (n - 1);
  return out;
}

/** Hapke opposition surge B(g) = Bs / (1 + tan(g/2) / h). g = phase angle (rad). The laser is at g = 0 (co-axial). */
export function oppositionSurge(g, surge = 1) { return surge * RET.oppBs / (1 + Math.tan(Math.abs(g) / 2) / RET.oppH); }

/** Reflectivity the sensor sees at normal incidence: rho x (1 + B(0)). */
export function apparentRho(rho, surge = 1) { return rho * (1 + oppositionSurge(0, surge)); }

/** Range capability (m) at which Pd = 90 % for a target of reflectivity rhoEff (includes the cos(incidence) factor).
 *  bgKlx: sun on the target in klx (cos of the sun incidence x 133 klx, 0 in shadow); glare: extra background from the sun near the beam
 *  (100 klx units); rangeK: product of range derates (lens dust from FDIR, thermal 53-60 C), each a straight range factor. */
export function rangeCap(rhoEff, bgKlx = OS1.range.sunKlx, glare = 0, rangeK = 1) {
  if (rhoEff <= 0) return 0;
  const R = OS1.range.rho10 * Math.pow(rhoEff / 0.10, GAMMA);
  // shot-noise background: the needed signal goes as sqrt(background + dark); the datasheet point is the same target in 100 klx
  const bRef = rhoEff + RET.darkTerm, b = rhoEff * bgKlx / 100 + glare + RET.darkTerm;
  return R * Math.pow(Math.sqrt(bRef / b), GAMMA) * rangeK;
}

/** Detection probability at range R for capability R90 (logistic in ln(R90 / R), Pd(R90) = 0.90). */
export function detectProb(R, R90) {
  if (!(R90 > 0)) return 0;
  const x = RET.detSlope * Math.log(R90 / R) + Math.log(9);
  return 1 / (1 + Math.exp(-x));
}

/** Range noise 1 sigma (m): fit to the datasheet precision chart, sigma = 0.5 cm + 2.5 cm (R / 90 m)^2 (0.10 / rhoSig)^0.94.
 *  10 % target: 0.55 cm @ 10 m, 1.0 cm @ 40 m, 1.6 cm @ 60 m, 3.0 cm @ 90 m; 90 % target: 0.82 cm @ 90 m (chart: 0.82). Exponent 0.94
 *  DERIVED from the two curves at 90 m: ln(2.5 / 0.32) / ln(9). Capped at 4 x the datasheet max for far, faint returns past R90. */
export function rangeSigma(R, rhoSig) {
  const s = OS1.sigma0M + (OS1.sigmaMaxM - OS1.sigma0M) * (R / OS1.range.rho10) ** 2 * Math.pow(0.10 / Math.max(1e-3, rhoSig), 0.94);
  return Math.min(s, 4 * OS1.sigmaMaxM);
}

/** Range jitter from a grazing footprint: the 0.18 deg beam spreads over footprint / tan(grazing) along the range. */
export function grazingSigma(R, cosInc) {
  const fp = OS1.exitBeamM + R * Math.tan(OS1.divergenceDeg * Math.PI / 180);
  const c = Math.max(0.02, cosInc), t = Math.sqrt(1 - c * c) / c;
  return Math.min(RET.grazingMaxM, RET.grazingK * fp * t);
}

/** Sun glare from the angle a (deg) between the beam and the sun: { sat: no return, bg: extra background (100 klx units) }. */
export function glareAt(aDeg) {
  if (aDeg <= RET.glareSatDeg) return { sat: true, bg: Infinity };
  if (aDeg >= RET.glareDeg) return { sat: false, bg: 0 };
  const f = 1 - (aDeg - RET.glareSatDeg) / (RET.glareDeg - RET.glareSatDeg);
  return { sat: false, bg: RET.glareGain * f * f };
}

/** Thermal range factor: 1 up to 53 C, linear to 0.8 at 60 C (datasheet auto-derate); 0 outside -40..60 (the head shuts down). */
export function thermalRangeK(T) {
  if (T == null || !isFinite(T)) return 1;
  const [lo, hi] = OS1.tempC.op, [d0, d1] = OS1.tempC.derate;
  if (T < lo || T > hi) return 0;
  if (T <= d0) return 1;
  return 1 - OS1.tempC.derateMax * Math.min(1, (T - d0) / (d1 - d0));
}

/** Head power (W): 16 nominal, rising to 20 W hot (fan-less head, DS 14-20 W), 28 W cold-start peak below -20 C for the first 60 s. [ASSUMED] shape. */
export function powerW(T = 20, sinceOnS = Infinity) {
  if (T < -20 && sinceOnS < 60) return OS1.power.coldPeakW;
  if (T <= 25) return OS1.power.nomW;
  return Math.min(OS1.power.maxW, OS1.power.nomW + (OS1.power.maxW - OS1.power.nomW) * (T - 25) / 35);
}

/** Native column azimuth (rad) and its time offset in the sweep (s) for column `col` of mode [cols, hz]. */
export function columnAz(col, cols) { return (col / cols) * Math.PI * 2; }
export function columnTime(col, cols, hz) { return (col / cols) / hz; }

/** Ouster-style 8-bit reflectivity: 0-100 tracks Lambertian % (range-calibrated, includes cos incidence and window loss), >100 retro. */
export function reflectivityU8(rhoEff, windowK = 1) { return Math.max(0, Math.min(255, Math.round(100 * rhoEff * windowK))); }

/** Ray-sphere chord length (m) inside a sphere of radius r at (cx, cy, cz) for a ray from o along unit d up to tMax. */
export function chord(ox, oy, oz, dx, dy, dz, cx, cy, cz, r, tMax) {
  const lx = cx - ox, ly = cy - oy, lz = cz - oz, tc = lx * dx + ly * dy + lz * dz;
  const d2 = lx * lx + ly * ly + lz * lz - tc * tc, r2 = r * r;
  if (d2 >= r2) return null;
  const h = Math.sqrt(r2 - d2), t0 = Math.max(0, tc - h), t1 = Math.min(tMax, tc + h);
  return t1 > t0 ? { t0, t1, len: t1 - t0 } : null;
}

/** Cheap deterministic hash in [0, 1) for per-cell material variation. */
export function hash01(ix, iz) {
  let h = (ix * 374761393 + iz * 668265263) | 0;
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  return ((h ^ (h >>> 16)) >>> 0) / 4294967296;
}

/** Rays per second the sim casts for a scan schedule: channels per sweep x columns cast x sweeps processed per second. */
export function raysPerSec(channels, interlace, colsCast, scansHz) { return (interlace ? channels / 2 : channels) * colsCast * scansHz; }
