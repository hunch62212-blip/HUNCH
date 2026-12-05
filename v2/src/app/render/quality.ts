// Quality tiers, the starting tier from the device, and the frame-rate governor. No Three.js, so it is unit tested.
// Tiers cut features (terrain grid density, shadow map size and reach, rock draw radius, detail shading), never the
// pixel ratio: text and edges stay sharp on every tier.

export interface Tier {
  readonly name: 'low' | 'medium' | 'high' | 'ultra' | 'max';
  /** CDLOD grid vertices per node side (even) and finest LOD range as a multiple of the finest node size */
  readonly grid: number; readonly rangeK: number;
  /** sun shadow map size (0 = no shadow map) and half-width of the shadow box around the camera target (m) */
  readonly shadow: number; readonly shadowReach: number;
  /** terrain casts into the shadow map (large-scale terrain shadow comes from the horizon mask on every tier) */
  readonly terrainCasts: boolean;
  /** rocks drawn within this radius (m), at most this many */
  readonly rockRadius: number; readonly rockMax: number;
  /** procedural close-up regolith detail in the terrain shader */
  readonly detail: boolean;
  /** horizon shadow mask resolution (texels per side) */
  readonly horizon: number;
  /** MSAA at renderer creation (only the starting tier decides) */
  readonly msaa: boolean;
  /** HDR post chain (scene into a float target, bloom, AO, AgX grade, lens, vignette, grain); off = direct render */
  readonly post: boolean;
  /** MSAA samples of the HDR scene target */
  readonly samples: number;
  /** ground-truth AO: 0 off, 1 half resolution, 2 full resolution */
  readonly ao: 0 | 1 | 2;
  readonly bloom: boolean;
  /** ballistic dust particles thrown by the wheels */
  readonly dust: number;
  /** wheel-track render target size (0 = no tracks) */
  readonly tracks: number;
  /** second, wide sun shadow map for the terrain far field (0 = off) */
  readonly farShadow: number;
  /** small pebble instances scattered close to the camera */
  readonly pebbles: number;
  /** the governor treats this tier as slow only below this frame rate (heavy tiers accept less than 60) */
  readonly holdFps?: number;
}

export const TIERS: readonly Tier[] = [
  { name: 'low', grid: 32, rangeK: 3.6, shadow: 0, shadowReach: 0, terrainCasts: false, rockRadius: 70, rockMax: 1500, detail: false, horizon: 512, msaa: false,
    post: false, samples: 0, ao: 0, bloom: false, dust: 0, tracks: 0, farShadow: 0, pebbles: 0 },
  { name: 'medium', grid: 48, rangeK: 4, shadow: 1024, shadowReach: 45, terrainCasts: false, rockRadius: 140, rockMax: 4000, detail: true, horizon: 1024, msaa: true,
    post: true, samples: 4, ao: 0, bloom: true, dust: 600, tracks: 1024, farShadow: 0, pebbles: 1500 },
  { name: 'high', grid: 64, rangeK: 4, shadow: 2048, shadowReach: 55, terrainCasts: true, rockRadius: 240, rockMax: 9000, detail: true, horizon: 1024, msaa: true,
    post: true, samples: 4, ao: 1, bloom: true, dust: 2500, tracks: 1024, farShadow: 0, pebbles: 5000 },
  { name: 'ultra', grid: 64, rangeK: 5.5, shadow: 4096, shadowReach: 60, terrainCasts: true, rockRadius: 400, rockMax: 20000, detail: true, horizon: 2048, msaa: true,
    post: true, samples: 4, ao: 1, bloom: true, dust: 6000, tracks: 2048, farShadow: 2048, pebbles: 10000, holdFps: 45 },
  { name: 'max', grid: 96, rangeK: 6, shadow: 4096, shadowReach: 45, terrainCasts: true, rockRadius: 600, rockMax: 40000, detail: true, horizon: 2048, msaa: true,
    post: true, samples: 4, ao: 2, bloom: true, dust: 12000, tracks: 2048, farShadow: 4096, pebbles: 20000, holdFps: 40 },
];
export const tierIndex = (name: string): number => Math.max(0, TIERS.findIndex((t) => t.name === name));

export interface DeviceInfo {
  /** unmasked WebGL renderer string ('' if hidden) */
  gpu: string;
  /** navigator.platform / userAgent hints */
  platform: string; ua: string;
  touchPoints: number;
  /** navigator.deviceMemory (GB) if the browser reports it */
  memoryGB?: number;
  cores: number;
}

/**
 * Starting tier from what the browser tells us. The governor corrects a wrong guess within seconds, so this only has to
 * be in the right neighbourhood: an M1 Air (8 GB) starts on high, integrated Intel on medium, phones on low,
 * discrete NVIDIA/AMD and M-series Pro/Max on ultra, M4 and later on max (the heavy cinematic tier, held at 40+ fps).
 */
export function detectTier(d: DeviceInfo): number {
  const g = d.gpu.toLowerCase(), ua = d.ua.toLowerCase();
  const mobile = /android|iphone|ipad|mobile/.test(ua) || (/mac/i.test(d.platform) && d.touchPoints > 1);
  if (mobile || /mali|adreno|powervr|videocore/.test(g)) return tierIndex('low');
  if (/rtx|gtx [1-9]\d{3}|radeon rx|radeon pro|arc a\d/.test(g)) return tierIndex('ultra');
  if (/apple m([4-9]|\d{2})/.test(g)) return tierIndex('max');
  if (/apple m\d (pro|max|ultra)/.test(g)) return tierIndex('ultra');
  if (/apple m\d|apple gpu/.test(g) || (/mac/i.test(d.platform) && /apple/.test(g))) return tierIndex('high');
  if (/swiftshader|llvmpipe|software|microsoft basic/.test(g)) return tierIndex('low');
  if (/intel/.test(g)) return /iris xe|arc/.test(g) && d.cores >= 8 ? tierIndex('high') : tierIndex('medium');
  if (d.memoryGB !== undefined && d.memoryGB <= 2) return tierIndex('low');
  return tierIndex('medium');
}

export interface GovernorConfig {
  /** frame rate to hold (the display rate, capped at 60) */
  target: number;
  /** drop a tier after this many consecutive slow 1 s windows */
  dropWindows: number;
  /** raise a tier after this many consecutive fast windows */
  raiseWindows: number;
  /** a window is slow below target * slowFrac, fast above target * fastFrac */
  slowFrac: number; fastFrac: number;
  /** after a tier that was just raised to drops back within this many seconds, it is barred for barS seconds */
  bounceS: number; barS: number;
  /** windows ignored after any change (shader compiles, shadow map reallocation) */
  settleWindows: number;
}

export const GOVERNOR: GovernorConfig = { target: 60, dropWindows: 2, raiseWindows: 12, slowFrac: 0.86, fastFrac: 0.97, bounceS: 30, barS: 180, settleWindows: 2 };

/**
 * Picks the tier from measured frame times with hysteresis: drops fast (2 slow seconds), raises slowly (12 fast
 * seconds), skips a window after each change, and bars a tier that failed right after being raised to, so it never
 * oscillates. Allocation free per sample.
 */
export class Governor {
  tier: number;
  readonly maxTier: number;
  enabled = true;
  cfg: GovernorConfig;
  /** last full window: frames per second and mean frame time (ms) */
  fps = 0; frameMs = 0;
  /** highest tier allowed until barUntil (s) */
  ceiling: number; barUntil = 0;
  changes = 0;
  private winT = 0; private winN = 0; private winSum = 0;
  private slow = 0; private fast = 0; private settle = 0;
  private now = 0; private raisedAt = -1e9; private raisedTo = -1;

  constructor(tier: number, maxTier = TIERS.length - 1, cfg: GovernorConfig = GOVERNOR) {
    this.tier = tier; this.maxTier = maxTier; this.ceiling = maxTier; this.cfg = cfg;
  }

  /** Feed one frame's duration (ms). Returns true when the tier changed. */
  sample(dtMs: number): boolean {
    if (!(dtMs > 0) || dtMs > 250) return false; // hidden tab, breakpoint, first frame
    this.now += dtMs / 1000;
    this.winT += dtMs; this.winN++; this.winSum += dtMs;
    if (this.winT < 1000) return false;
    this.fps = (this.winN * 1000) / this.winT; this.frameMs = this.winSum / this.winN;
    this.winT = 0; this.winN = 0; this.winSum = 0;
    if (this.now > this.barUntil) this.ceiling = this.maxTier;
    if (!this.enabled) return false;
    if (this.settle > 0) { this.settle--; return false; }
    const c = this.cfg;
    const slowAt = Math.min(c.target * c.slowFrac, TIERS[this.tier]?.holdFps ?? Infinity);
    if (this.fps < slowAt) { this.slow++; this.fast = 0; } else if (this.fps >= c.target * c.fastFrac) { this.fast++; this.slow = 0; } else { this.slow = 0; this.fast = 0; }
    if (this.slow >= c.dropWindows && this.tier > 0) {
      if (this.tier === this.raisedTo && this.now - this.raisedAt < c.bounceS) { this.ceiling = this.tier - 1; this.barUntil = this.now + c.barS; }
      return this.set(this.tier - 1);
    }
    if (this.fast >= c.raiseWindows && this.tier < Math.min(this.maxTier, this.ceiling)) {
      this.raisedAt = this.now; this.raisedTo = this.tier + 1;
      return this.set(this.tier + 1);
    }
    return false;
  }

  /** Force a tier (user choice); keeps the governor's bookkeeping consistent. */
  set(t: number): boolean {
    t = Math.max(0, Math.min(this.maxTier, t));
    this.slow = 0; this.fast = 0; this.settle = this.cfg.settleWindows;
    if (t === this.tier) return false;
    this.tier = t; this.changes++;
    return true;
  }
}

/** Display refresh estimate from a run of frame times (ms): the median, snapped to a common rate. */
export function refreshFromFrames(ms: readonly number[]): number {
  const s = [...ms].filter((x) => x > 2 && x < 100).sort((a, b) => a - b);
  if (!s.length) return 60;
  const hz = 1000 / s[s.length >> 1]!;
  for (const r of [30, 48, 60, 75, 90, 120, 144, 165, 240]) if (Math.abs(hz - r) / r < 0.08) return r;
  return Math.round(hz);
}
