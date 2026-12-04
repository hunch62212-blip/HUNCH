// Sun and Earth geometry at the polar site. The sun circles the horizon once per lunar day at a low elevation
// (demo: 10 sin(2 pi phase) - 1 degrees), so solar power and the thermal sinks swing through day and night and the
// missions plan around sunset. dayS is the demo day (900 s) or the real synodic day; nothing else changes.
import { ENV, EARTHV, SUNV } from '../params/env.ts';

export interface SunState {
  phase: number; elev: number; az: number;
  /** unit vector toward the sun (world: +X east, +Y up, +Z south) */
  dx: number; dy: number; dz: number;
  /** visible fraction of the solar disc, 0..1 */
  frac: number;
  /** W/m^2 on a vertical panel that tracks the sun in azimuth, and on a horizontal surface */
  fluxVert: number; fluxHoriz: number;
  day: boolean;
}

const TAU = 2 * Math.PI;
const mod1 = (x: number): number => x - Math.floor(x);

/** Unit vector toward Earth (fixed in the sky at a polar site). */
export const EARTH_DIR = {
  x: Math.sin(EARTHV.az) * Math.cos(EARTHV.el), y: Math.sin(EARTHV.el), z: -Math.cos(EARTHV.az) * Math.cos(EARTHV.el),
} as const;

export class Sun {
  dayS: number;
  phase0: number;
  readonly s: SunState = { phase: 0, elev: 0, az: 0, dx: 0, dy: 0, dz: 0, frac: 0, fluxVert: 0, fluxHoriz: 0, day: false };

  constructor(dayS: number = SUNV.demoDayS, phase0: number = SUNV.phase0) {
    this.dayS = dayS; this.phase0 = phase0;
    this.update(0);
  }

  phaseAt(t: number): number { return mod1(this.phase0 + t / this.dayS); }
  elevAt(phase: number): number { return SUNV.elevAmp * Math.sin(TAU * phase) + SUNV.elevOffset; }

  update(t: number): SunState {
    const s = this.s, r = SUNV.angularRadius;
    s.phase = this.phaseAt(t);
    s.elev = this.elevAt(s.phase);
    s.az = SUNV.az0 + TAU * (s.phase - this.phase0);
    const ce = Math.cos(s.elev);
    s.dx = Math.sin(s.az) * ce; s.dy = Math.sin(s.elev); s.dz = -Math.cos(s.az) * ce;
    s.frac = s.elev >= r ? 1 : s.elev <= -r ? 0 : (s.elev + r) / (2 * r);
    s.fluxVert = ENV.solarConstant * s.frac * ce;
    s.fluxHoriz = ENV.solarConstant * s.frac * Math.max(0, s.dy);
    s.day = s.frac > 0;
    return s;
  }

  /** Phases at which the top of the disc rises and sets; null if the sun never crosses the horizon. */
  private crossings(): [number, number] | null {
    const k = (-SUNV.angularRadius - SUNV.elevOffset) / SUNV.elevAmp;
    if (Math.abs(k) >= 1) return null;
    const rise = mod1(Math.asin(k) / TAU);
    return [rise, mod1(0.5 - Math.asin(k) / TAU)];
  }

  /** Seconds from t until sunset (0 at night; Infinity if the sun never sets). */
  timeToSunset(t: number): number {
    const c = this.crossings();
    if (!c) return this.elevAt(this.phaseAt(t)) > 0 ? Infinity : 0;
    if (!this.isDay(t)) return 0;
    return mod1(c[1] - this.phaseAt(t)) * this.dayS;
  }

  /** Seconds from t until sunrise (0 by day). */
  timeToSunrise(t: number): number {
    const c = this.crossings();
    if (!c) return this.elevAt(this.phaseAt(t)) > 0 ? 0 : Infinity;
    if (this.isDay(t)) return 0;
    return mod1(c[0] - this.phaseAt(t)) * this.dayS;
  }

  /** True while any of the disc is above the horizon at time t (no side effects). */
  isDay(t: number): boolean { return this.elevAt(this.phaseAt(t)) > -SUNV.angularRadius; }

  /** Length of the night in seconds for this day length. */
  nightLength(): number {
    const c = this.crossings();
    return c ? mod1(c[0] - c[1]) * this.dayS : 0;
  }
}
