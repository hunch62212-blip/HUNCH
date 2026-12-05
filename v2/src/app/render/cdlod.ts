// CDLOD quadtree selection (Strugar 2009), no Three.js. The whole map is one quadtree; each selected node is drawn as
// one instance of a shared N x N grid whose vertices the shader lifts from the height texture. A node at level L uses
// LOD range r_L (doubling per level) and morphs its odd vertices onto the next coarser grid between 0.7 r_L and r_L,
// so neighbouring levels meet without cracks. Selection and the morph use the same 3D distance (camera to the node's
// box, camera to the vertex), which is what guarantees the match on shared edges.

export interface CdlodConfig {
  /** map half-extent (m): the root node is [-half, half]^2 */
  half: number;
  /** number of levels below the root (finest nodes are 2 half / 2^levels wide) */
  levels: number;
  /** range of the finest level (m); level L has finest * 2^L */
  finestRange: number;
  /** vertical extent used for the node boxes (m) */
  minY: number; maxY: number;
  /** most nodes per frame */
  maxNodes: number;
}

export const MORPH_START = 0.7;

/** Frustum as 6 planes (nx, ny, nz, d): inside when n.p + d >= 0. */
export type Planes = Float64Array;

export class CdlodSelector {
  cfg: CdlodConfig;
  /** selected nodes: x0, z0, size, level per node */
  readonly nodes: Float32Array;
  count = 0;
  readonly ranges: Float64Array;
  private cx = 0; private cy = 0; private cz = 0;
  private planes: Planes | null = null;
  private kx = 0; private kz = 0; private kr2 = 0;

  constructor(cfg: CdlodConfig) {
    this.cfg = cfg;
    this.nodes = new Float32Array(cfg.maxNodes * 4);
    this.ranges = new Float64Array(cfg.levels + 1);
    this.setRange(cfg.finestRange);
  }

  setRange(finest: number): void {
    this.cfg.finestRange = finest;
    for (let l = 0; l <= this.cfg.levels; l++) this.ranges[l] = finest * 2 ** l;
  }

  /** Nodes whose box comes within sqrt(r2) of (x, z) skip the frustum test (they can cast shadows into view). */
  keep(x: number, z: number, r2: number): void { this.kx = x; this.kz = z; this.kr2 = r2; }

  /** Selects nodes for a camera at (x, y, z). `planes` culls nodes outside the view (optional). */
  select(x: number, y: number, z: number, planes: Planes | null = null): number {
    this.cx = x; this.cy = y; this.cz = z; this.planes = planes; this.count = 0;
    const h = this.cfg.half;
    this.node(-h, -h, 2 * h, this.cfg.levels);
    return this.count;
  }

  /** Squared distance from the camera to the node's box. */
  private dist2(x0: number, z0: number, size: number): number {
    const dx = this.cx < x0 ? x0 - this.cx : this.cx > x0 + size ? this.cx - x0 - size : 0;
    const dz = this.cz < z0 ? z0 - this.cz : this.cz > z0 + size ? this.cz - z0 - size : 0;
    const dy = this.cy < this.cfg.minY ? this.cfg.minY - this.cy : this.cy > this.cfg.maxY ? this.cy - this.cfg.maxY : 0;
    return dx * dx + dy * dy + dz * dz;
  }

  private visible(x0: number, z0: number, size: number): boolean {
    const p = this.planes;
    if (!p) return true;
    if (this.kr2 > 0) {
      const dx = this.kx < x0 ? x0 - this.kx : this.kx > x0 + size ? this.kx - x0 - size : 0;
      const dz = this.kz < z0 ? z0 - this.kz : this.kz > z0 + size ? this.kz - z0 - size : 0;
      if (dx * dx + dz * dz < this.kr2) return true;
    }
    const y0 = this.cfg.minY, y1 = this.cfg.maxY;
    for (let i = 0; i < 6; i++) {
      const nx = p[4 * i]!, ny = p[4 * i + 1]!, nz = p[4 * i + 2]!, d = p[4 * i + 3]!;
      // the box corner farthest along the plane normal
      const px = nx >= 0 ? x0 + size : x0, py = ny >= 0 ? y1 : y0, pz = nz >= 0 ? z0 + size : z0;
      if (nx * px + ny * py + nz * pz + d < 0) return false;
    }
    return true;
  }

  private add(x0: number, z0: number, size: number, level: number): void {
    if (this.count >= this.cfg.maxNodes) return;
    const o = 4 * this.count++;
    this.nodes[o] = x0; this.nodes[o + 1] = z0; this.nodes[o + 2] = size; this.nodes[o + 3] = level;
  }

  /** Returns false when the node is beyond its level's range (the parent then covers the area). */
  private node(x0: number, z0: number, size: number, level: number): boolean {
    const r = this.ranges[level]!;
    if (this.dist2(x0, z0, size) > r * r) return false;
    if (!this.visible(x0, z0, size)) return true; // handled: nothing to draw
    if (level === 0) { this.add(x0, z0, size, 0); return true; }
    const rc = this.ranges[level - 1]!;
    if (this.dist2(x0, z0, size) > rc * rc) { this.add(x0, z0, size, level); return true; }
    const hs = size / 2;
    // a child outside the finer range is drawn at this level's vertex spacing (morph fully on at level - 1)
    if (!this.node(x0, z0, hs, level - 1)) this.add(x0, z0, hs, level - 1);
    if (!this.node(x0 + hs, z0, hs, level - 1)) this.add(x0 + hs, z0, hs, level - 1);
    if (!this.node(x0, z0 + hs, hs, level - 1)) this.add(x0, z0 + hs, hs, level - 1);
    if (!this.node(x0 + hs, z0 + hs, hs, level - 1)) this.add(x0 + hs, z0 + hs, hs, level - 1);
    return true;
  }
}

/** Morph factor the vertex shader uses (exported for tests): 0 inside 0.7 r_L, 1 at r_L and beyond. */
export function morphK(dist: number, range: number): number {
  const a = MORPH_START * range;
  return Math.min(1, Math.max(0, (dist - a) / (range - a)));
}
