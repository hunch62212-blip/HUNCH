// Procedural lunar site: heightfield (fBm + crater population), rock field and the site layout (pad, cargo row,
// habitat port, power dock, relay). Deterministic from the seed; generated once in the sim worker and shared with
// the renderer, so physics and graphics see the same ground.
import { TG, W } from '../params/world.ts';
import { P as PT } from '../params/vehicle.ts';
import { SOIL } from '../params/env.ts';
import { Rng } from '../core/rng.ts';
import { clamp, smoothstep } from '../core/vec.ts';
import { fbm, gnoise, hash2, micro } from './noise.ts';

export interface XZ { x: number; z: number }
export interface Crater { readonly x: number; readonly z: number; readonly d: number; readonly depth: number; readonly rim: number }
export interface FlatZone { readonly id: string; readonly x: number; readonly z: number; readonly r: number; readonly h: number }

/** What the wheel contact model needs from the ground. */
export interface Ground {
  /** Surface height including sub-grid relief. */
  heightAt(x: number, z: number): number;
  /** Top of the highest rock covering (x, z), or -Infinity. */
  rockTop(x: number, z: number): number;
  /** Soil strength multiplier (1 +- variation). */
  soilFactor(x: number, z: number): number;
  /** Writes rock spheres (x, y, z, r) that reach within `radius` of (x, z) into out, 4 numbers each; returns the count. */
  rocksNear(x: number, z: number, radius: number, out: Float64Array): number;
}

export interface Site {
  readonly t: XZ; readonly l: XZ; readonly heading: number;
  readonly pad: XZ; readonly hab: XZ; readonly port: XZ; readonly portApproach: XZ;
  /** berthing ports on the habitat face in delivery order (outer ports first) and their approach points */
  readonly ports: readonly XZ[]; readonly portApproaches: readonly XZ[];
  readonly dock: XZ; readonly dockMasts: readonly [XZ, XZ]; readonly relay: XZ; readonly lander: XZ;
  readonly cargo: readonly XZ[]; readonly drop: XZ; readonly staging: XZ; readonly start: XZ;
  readonly flat: readonly FlatZone[];
}

/** Yaw (our convention: +x forward, positive turns left toward -z) of the route direction t. */
export const yawOf = (dx: number, dz: number): number => Math.atan2(-dz, dx);

export function siteLayout(heightRaw: (x: number, z: number) => number): Site {
  const t = { x: W.routeDirX, z: W.routeDirZ };
  const l = { x: t.z, z: -t.x }; // t rotated +90 deg about +Y (left of travel)
  const at = (o: XZ, dt: number, dl: number): XZ => ({ x: o.x + t.x * dt + l.x * dl, z: o.z + t.z * dt + l.z * dl });
  const pad = at({ x: 0, z: 0 }, -W.routeLen / 2, 0);
  const hab = at({ x: 0, z: 0 }, W.routeLen / 2, 0);
  const port = at(hab, -W.habDepth / 2 - PT.vestibuleLen, 0); // collar at the end of the vestibule, proud of the face
  const dock = at(hab, W.dockT, W.dockL);
  const cargoRow = at(pad, W.cargoT, 0);
  const zone = (id: string, p: XZ, r: number): FlatZone => ({ id, x: p.x, z: p.z, r, h: heightRaw(p.x, p.z) });
  const habZone = zone('hab', hab, W.flatHab), drop = at(dock, W.dropT, W.dropL);
  return {
    t, l, heading: yawOf(t.x, t.z), pad, hab, port,
    portApproach: at(port, -W.portStandoff, 0),
    ports: [-1, 1, 0].map((s) => at(port, 0, s * W.portSpacing)),
    portApproaches: [-1, 1, 0].map((s) => at(port, -W.portStandoff, s * W.portSpacing)),
    dock, dockMasts: [at(dock, 0, W.dockArrayOffset), at(dock, 0, -W.dockArrayOffset)],
    relay: at(hab, 0, W.relayL),
    lander: at(pad, 0, W.landerL),
    cargo: [-1, 0, 1].map((s) => at(cargoRow, 0, s * W.cargoSpacing)),
    drop,
    staging: at(pad, W.stagingT, 0),
    start: at(pad, W.startT, 0),
    // dock and laydown share the habitat apron's level, so there is no step between the aprons
    flat: [zone('pad', pad, W.flatPad), habZone, { ...zone('dock', dock, W.flatDock), h: habZone.h }, { ...zone('drop', drop, W.flatDrop), h: habZone.h }, zone('cargo', cargoRow, W.flatCargo)],
  };
}

export class RockField {
  readonly x: Float32Array; readonly z: Float32Array; readonly y: Float32Array; readonly r: Float32Array;
  readonly yaw: Float32Array; readonly shape: Float32Array;
  readonly count: number;
  readonly cell: number; readonly cells: number; readonly half: number;
  readonly start: Int32Array; // CSR: rocks of cell c are [start[c], start[c+1])

  constructor(cols: { x: number[]; z: number[]; y: number[]; r: number[]; yaw: number[]; shape: number[]; cellOf: number[] }, cell: number, cells: number, half: number) {
    this.count = cols.x.length;
    this.cell = cell; this.cells = cells; this.half = half;
    this.x = Float32Array.from(cols.x); this.z = Float32Array.from(cols.z); this.y = Float32Array.from(cols.y);
    this.r = Float32Array.from(cols.r); this.yaw = Float32Array.from(cols.yaw); this.shape = Float32Array.from(cols.shape);
    this.start = new Int32Array(cells * cells + 1);
    for (const c of cols.cellOf) this.start[c + 1]!++;
    for (let i = 0; i < cells * cells; i++) this.start[i + 1]! += this.start[i]!;
  }

  /** Calls fn(index) for rocks whose cell lies within `radius` of (x, z). */
  near(x: number, z: number, radius: number, fn: (i: number) => void): void {
    const c0x = Math.max(0, Math.floor((x - radius + this.half) / this.cell)), c1x = Math.min(this.cells - 1, Math.floor((x + radius + this.half) / this.cell));
    const c0z = Math.max(0, Math.floor((z - radius + this.half) / this.cell)), c1z = Math.min(this.cells - 1, Math.floor((z + radius + this.half) / this.cell));
    for (let cz = c0z; cz <= c1z; cz++) for (let cx = c0x; cx <= c1x; cx++) {
      const c = cz * this.cells + cx;
      for (let i = this.start[c]!; i < this.start[c + 1]!; i++) fn(i);
    }
  }

  /** Rocks reaching within `radius` of (x, z), written as (x, y, z, r) quads; no allocation. */
  spheres(x: number, z: number, radius: number, out: Float64Array): number {
    const max = out.length >> 2, q = radius + 1.6;
    const c0x = Math.max(0, Math.floor((x - q + this.half) / this.cell)), c1x = Math.min(this.cells - 1, Math.floor((x + q + this.half) / this.cell));
    const c0z = Math.max(0, Math.floor((z - q + this.half) / this.cell)), c1z = Math.min(this.cells - 1, Math.floor((z + q + this.half) / this.cell));
    let k = 0;
    for (let cz = c0z; cz <= c1z; cz++) for (let cx = c0x; cx <= c1x; cx++) {
      const c = cz * this.cells + cx;
      for (let i = this.start[c]!; i < this.start[c + 1]! && k < max; i++) {
        const dx = this.x[i]! - x, dz = this.z[i]! - z, rr = radius + this.r[i]!;
        if (dx * dx + dz * dz < rr * rr) { const o = 4 * k++; out[o] = this.x[i]!; out[o + 1] = this.y[i]!; out[o + 2] = this.z[i]!; out[o + 3] = this.r[i]!; }
      }
    }
    return k;
  }

  /** Highest rock surface over (x, z) (rocks are spheres of radius r centred at y). */
  top(x: number, z: number): number {
    let best = -Infinity;
    const cx = Math.floor((x + this.half) / this.cell), cz = Math.floor((z + this.half) / this.cell);
    for (let dz = -1; dz <= 1; dz++) for (let dx = -1; dx <= 1; dx++) {
      const qx = cx + dx, qz = cz + dz;
      if (qx < 0 || qz < 0 || qx >= this.cells || qz >= this.cells) continue;
      const c = qz * this.cells + qx;
      for (let i = this.start[c]!; i < this.start[c + 1]!; i++) {
        const ex = x - this.x[i]!, ez = z - this.z[i]!, r = this.r[i]!;
        const d2 = ex * ex + ez * ez;
        if (d2 < r * r) { const h = this.y[i]! + Math.sqrt(r * r - d2); if (h > best) best = h; }
      }
    }
    return best;
  }
}

export class Terrain implements Ground {
  readonly n: number; readonly spacing: number; readonly half: number; readonly seed: number;
  readonly h: Float32Array; // row-major: h[iz * n + ix], x = -half + ix * spacing
  rocks: RockField | null = null;
  craters: readonly Crater[] = [];
  site: Site | null = null;

  constructor(n: number, spacing: number, h: Float32Array, seed: number) {
    this.n = n; this.spacing = spacing; this.half = (n - 1) * spacing / 2; this.h = h; this.seed = seed;
  }

  /** Bilinear height of the base grid (no sub-grid relief). */
  gridHeight(x: number, z: number): number {
    const n = this.n;
    const fx = clamp((x + this.half) / this.spacing, 0, n - 1.000001), fz = clamp((z + this.half) / this.spacing, 0, n - 1.000001);
    const ix = Math.floor(fx), iz = Math.floor(fz), tx = fx - ix, tz = fz - iz;
    const i = iz * n + ix, h = this.h;
    const a = h[i]!, b = h[i + 1]!, c = h[i + n]!, d = h[i + n + 1]!;
    return a + (b - a) * tx + (c - a) * tz + (a - b - c + d) * tx * tz;
  }
  heightAt(x: number, z: number): number { return this.gridHeight(x, z) + micro(x, z, TG.microAmp, TG.microScale, this.seed); }
  rockTop(x: number, z: number): number { return this.rocks ? this.rocks.top(x, z) : -Infinity; }
  rocksNear(x: number, z: number, radius: number, out: Float64Array): number { return this.rocks ? this.rocks.spheres(x, z, radius, out) : 0; }
  soilFactor(x: number, z: number): number { return 1 + SOIL.varyAmp * gnoise(x / SOIL.varyScale, z / SOIL.varyScale, this.seed + 77); }
  inBounds(x: number, z: number, margin = 0): boolean { return Math.abs(x) < this.half - margin && Math.abs(z) < this.half - margin; }
  /** Slope angle (rad) of the base grid at (x, z) over a +-d baseline. */
  slopeAt(x: number, z: number, d = 1.5): number {
    const gx = (this.gridHeight(x + d, z) - this.gridHeight(x - d, z)) / (2 * d), gz = (this.gridHeight(x, z + d) - this.gridHeight(x, z - d)) / (2 * d);
    return Math.atan(Math.hypot(gx, gz));
  }
}

function craterProfile(x: number): number {
  // relative height for r/R = x: bowl to -1 at the centre, rim 0 -> scaled below
  return x < 1 ? x * x - 1 : 0;
}

export interface WorldGenOptions { seed?: number; n?: number; spacing?: number; rocks?: boolean }

/** Builds the whole site. About one second for the default 2048^2 map. */
export function generateTerrain(opts: WorldGenOptions = {}): Terrain {
  const seed = (opts.seed ?? W.seed) >>> 0, n = opts.n ?? W.n, spacing = opts.spacing ?? W.spacing;
  const half = (n - 1) * spacing / 2;
  const raw = (x: number, z: number): number =>
    TG.baseAmp * fbm(x / TG.baseScale, z / TG.baseScale, 2, seed) + TG.detailAmp * fbm(x / TG.detailScale, z / TG.detailScale, TG.octaves, seed + 1000);
  const site = siteLayout(raw);
  const h = new Float32Array(n * n);
  for (let iz = 0; iz < n; iz++) {
    const z = -half + iz * spacing;
    for (let ix = 0; ix < n; ix++) h[iz * n + ix] = raw(-half + ix * spacing, z);
  }

  // Craters: cumulative N(>=D) = density6 (D/6)^-2 per km^2, uniform positions, random degradation.
  const rng = new Rng(hash2(seed, 1, 0x63726174));
  const area = (2 * half / 1000) ** 2;
  const nCr = Math.round(TG.craterDensity6 * (TG.craterDmin / 6) ** -2 * area);
  const craters: Crater[] = [];
  const distToRoute = (x: number, z: number): number => Math.abs(x * site.l.x + z * site.l.z);
  const alongRoute = (x: number, z: number): number => x * site.t.x + z * site.t.z;
  for (let k = 0; k < nCr; k++) {
    const d = rng.powerLaw(TG.craterDmin, TG.craterDmax, 3);
    const x = rng.range(-half, half), z = rng.range(-half, half), age = rng.next();
    const R = d / 2;
    if (site.flat.some((f) => Math.hypot(x - f.x, z - f.z) < f.r * 1.6 + 2.5 * R)) continue;
    if (d > 12 && distToRoute(x, z) < W.routeClear + 1.5 * R && Math.abs(alongRoute(x, z)) < W.routeLen / 2 + 50) continue;
    craters.push({ x, z, d, depth: d * TG.craterDepthRatio * (1 - 0.65 * age), rim: d * TG.craterRimRatio * (1 - 0.75 * age) });
  }
  for (const c of craters) {
    const R = c.d / 2, reach = 2.5 * R;
    const i0 = Math.max(0, Math.floor((c.x - reach + half) / spacing)), i1 = Math.min(n - 1, Math.ceil((c.x + reach + half) / spacing));
    const j0 = Math.max(0, Math.floor((c.z - reach + half) / spacing)), j1 = Math.min(n - 1, Math.ceil((c.z + reach + half) / spacing));
    for (let j = j0; j <= j1; j++) for (let i = i0; i <= i1; i++) {
      const x = -half + i * spacing, z = -half + j * spacing;
      const q = Math.hypot(x - c.x, z - c.z) / R;
      if (q >= 2.5) continue;
      const dh = q < 1 ? c.rim + (c.depth + c.rim) * craterProfile(q) : c.rim * q ** -3 * smoothstep(2.5, 1.6, q);
      h[j * n + i]! += dh;
    }
  }

  // Graded zones: blend to the zone height inside r, back to natural terrain by 1.6 r.
  for (const f of site.flat) {
    const reach = 1.6 * f.r;
    const i0 = Math.max(0, Math.floor((f.x - reach + half) / spacing)), i1 = Math.min(n - 1, Math.ceil((f.x + reach + half) / spacing));
    const j0 = Math.max(0, Math.floor((f.z - reach + half) / spacing)), j1 = Math.min(n - 1, Math.ceil((f.z + reach + half) / spacing));
    for (let j = j0; j <= j1; j++) for (let i = i0; i <= i1; i++) {
      const x = -half + i * spacing, z = -half + j * spacing;
      const w = smoothstep(f.r, reach, Math.hypot(x - f.x, z - f.z));
      const k = j * n + i;
      h[k] = f.h + (h[k]! - f.h) * w;
    }
  }

  const terrain = new Terrain(n, spacing, h, seed);
  terrain.craters = craters;
  terrain.site = site;
  if (opts.rocks !== false) terrain.rocks = generateRocks(terrain, site, craters, seed);
  return terrain;
}

function generateRocks(terrain: Terrain, site: Site, craters: readonly Crater[], seed: number): RockField {
  const cell = TG.rockCell, half = terrain.half;
  const cells = Math.ceil((2 * half) / cell);
  // coarse crater index for rim boosts
  const big = craters.filter((c) => c.d >= 20);
  const cols = { x: [] as number[], z: [] as number[], y: [] as number[], r: [] as number[], yaw: [] as number[], shape: [] as number[], cellOf: [] as number[] };
  const rng = new Rng(0);
  for (let cz = 0; cz < cells; cz++) for (let cx = 0; cx < cells; cx++) {
    const x0 = -half + cx * cell, z0 = -half + cz * cell, mx = x0 + cell / 2, mz = z0 + cell / 2;
    if (site.flat.some((f) => Math.hypot(mx - f.x, mz - f.z) < f.r * 1.15)) continue;
    let boost = 1;
    for (const c of big) {
      const q = Math.hypot(mx - c.x, mz - c.z) / (c.d / 2);
      if (q > 0.85 && q < 1.5) { boost = TG.rimRockBoost; break; }
    }
    rng.reseed(hash2(cx, cz, seed ^ 0x726f636b));
    const lambda = TG.rockDensity * cell * cell * boost;
    // Poisson count by inversion
    let k = 0, p = Math.exp(-lambda), s = p;
    const u = rng.next();
    while (u > s && k < 12) { k++; p *= lambda / k; s += p; }
    for (let i = 0; i < k; i++) {
      const x = x0 + rng.next() * cell, z = z0 + rng.next() * cell;
      const d = rng.powerLaw(TG.rockDmin, TG.rockDmax, TG.rockExp + 1), r = d / 2;
      const burial = rng.range(TG.rockBurialMin, TG.rockBurialMax);
      if (!terrain.inBounds(x, z, 4)) continue;
      cols.x.push(x); cols.z.push(z); cols.r.push(r);
      cols.y.push(terrain.gridHeight(x, z) + r * (1 - 2 * burial));
      cols.yaw.push(rng.next() * Math.PI * 2); cols.shape.push(rng.next());
      cols.cellOf.push(cz * cells + cx);
    }
  }
  return new RockField(cols, cell, cells, half);
}

/** Simple analytic ground for unit tests: a plane with optional slope and spherical rocks. */
export class TestGround implements Ground {
  slopeX = 0; slopeZ = 0; base = 0; soil = 1;
  readonly rocks: { x: number; z: number; y: number; r: number }[] = [];
  heightAt(x: number, z: number): number { return this.base + x * Math.tan(this.slopeX) + z * Math.tan(this.slopeZ); }
  rockTop(x: number, z: number): number {
    let best = -Infinity;
    for (const k of this.rocks) {
      const d2 = (x - k.x) ** 2 + (z - k.z) ** 2;
      if (d2 < k.r * k.r) best = Math.max(best, k.y + Math.sqrt(k.r * k.r - d2));
    }
    return best;
  }
  soilFactor(): number { return this.soil; }
  rocksNear(x: number, z: number, radius: number, out: Float64Array): number {
    let k = 0;
    for (const r of this.rocks) {
      const rr = radius + r.r;
      if ((r.x - x) ** 2 + (r.z - z) ** 2 < rr * rr && 4 * k < out.length) { out.set([r.x, r.y, r.z, r.r], 4 * k); k++; }
    }
    return k;
  }
  /** Adds a rock of radius r protruding `above` metres over the plane at (x, z). */
  addRock(x: number, z: number, r: number, above: number): void { this.rocks.push({ x, z, r, y: this.heightAt(x, z) + above - r }); }
}
