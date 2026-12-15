// Rocks: the physics rock field drawn as instanced meshes of twelve procedural shapes (fractured angular blocks, slabs,
// breccia, shards, gardened rounded boulders, joint-bounded blocks), each with a detailed near mesh and a light far
// mesh, per-instance albedo class and partial burial. Shading follows the terrain: no specular lobe (dusty rock),
// lunar-Lambert photometry for the direct lights, and a dust-coated, occluded base where the rock meets the soil.
// Plus a pebble scatter close to the camera that exists only for the eye (no physics): it gives the foreground the
// grain and scale that the reference shots have. Instances are rewritten only when the focus moves a few metres.
import * as THREE from 'three';
import type { TerrainData } from '../worker/protocol.ts';
import { mergeVertices } from 'three/addons/utils/BufferGeometryUtils.js';
import { textures, whenReady } from './textures.ts';

const VARIANTS = 12;
const NEAR = 45; // m: detailed mesh inside this radius
const UP = new THREE.Vector3(0, 1, 0);

function rng(seed: number): () => number { let s = seed >>> 0 || 1; return () => ((s = (s * 1664525 + 1013904223) >>> 0) / 4294967296); }

type Kind = 'angular' | 'slab' | 'breccia' | 'shard' | 'rounded' | 'blocky';
const kindOf = (v: number): Kind => (v < 3 ? 'angular' : v < 5 ? 'slab' : v < 7 ? 'breccia' : v === 7 ? 'shard' : v < 10 ? 'rounded' : 'blocky');
/** smooth-shaded kinds (the rest are faceted fracture faces) */
const isSmooth = (v: number): boolean => { const k = kindOf(v); return k === 'breccia' || k === 'rounded'; };

/**
 * One rock shape: icosphere, low-frequency lumps, then planar fracture cuts (projected onto the cut plane). Smooth
 * kinds get welded vertices so their normals are continuous. `aH` is each vertex's height within the rock (0 at the
 * bottom, 1 at the top), which the material uses for the dusty, occluded base.
 */
function rockGeometry(v: number, detail: number): THREE.BufferGeometry {
  const r = rng(9001 + v * 7919);
  let g: THREE.BufferGeometry = new THREE.IcosahedronGeometry(1, detail);
  const p = g.getAttribute('position') as THREE.BufferAttribute;
  const kind = kindOf(v);
  const cuts: { n: THREE.Vector3; d: number }[] = [];
  if (kind === 'blocky') {
    // joint-bounded block: three near-orthogonal joint sets, both faces of each
    const e = new THREE.Euler(r() * 0.5, r() * 6, r() * 0.5), m = new THREE.Matrix4().makeRotationFromEuler(e);
    for (const ax of [[1, 0, 0], [0, 1, 0], [0, 0, 1]] as const) for (const sgn of [1, -1]) {
      const n = new THREE.Vector3(ax[0] * sgn + (r() - 0.5) * 0.25, ax[1] * sgn + (r() - 0.5) * 0.25, ax[2] * sgn + (r() - 0.5) * 0.25).normalize().applyMatrix4(m);
      cuts.push({ n, d: 0.5 + r() * 0.25 });
    }
  } else {
    const nCuts = kind === 'angular' ? 5 + (v % 3) : kind === 'slab' ? 3 : kind === 'shard' ? 4 : kind === 'rounded' ? 3 : 2;
    for (let i = 0; i < nCuts; i++) {
      const n = new THREE.Vector3(r() - 0.5, (r() - 0.5) * 1.2, r() - 0.5).normalize();
      cuts.push({ n, d: (kind === 'rounded' ? 0.72 : 0.55) + r() * 0.3 });
    }
  }
  const sx = kind === 'slab' ? 1.3 : kind === 'shard' ? 0.7 : 1 + r() * 0.2;
  const sy = kind === 'slab' ? 0.38 : kind === 'shard' ? 1.5 : kind === 'rounded' ? 0.62 + r() * 0.15 : 0.7 + r() * 0.2;
  const sz = kind === 'slab' ? 1.1 : 0.85 + r() * 0.3;
  const ph = [r() * 6, r() * 6, r() * 6, r() * 6];
  const lump = kind === 'breccia' ? 0.22 : kind === 'rounded' ? 0.18 : kind === 'blocky' ? 0.05 : 0.1;
  const fine = detail >= 3 ? 1 : 0; // pits and knobs only on the near mesh
  const q = new THREE.Vector3();
  for (let i = 0; i < p.count; i++) {
    q.set(p.getX(i), p.getY(i), p.getZ(i));
    const k = 1 + lump * Math.sin(3.1 * q.x + ph[0]! + 1.7 * q.y) + lump * 0.7 * Math.sin(2.3 * q.z - 2.9 * q.y + ph[1]!) + 0.05 * Math.sin(7.3 * q.x + 6.1 * q.z + ph[2]!)
      + fine * (isSmooth(v) ? 0.045 : 0.025) * Math.sin(13.7 * q.x + ph[3]!) * Math.sin(11.9 * q.z - 9.3 * q.y)
      + fine * (isSmooth(v) ? 0.02 : 0) * Math.sin(23.1 * q.y + 17.3 * q.x - ph[0]!) * Math.sin(19.7 * q.z + ph[2]!);
    q.multiplyScalar(k);
    for (const c of cuts) { const e = q.dot(c.n) - c.d; if (e > 0) q.addScaledVector(c.n, -e); }
    p.setXYZ(i, q.x * sx, q.y * sy, q.z * sz);
  }
  if (isSmooth(v)) { g.deleteAttribute('normal'); g = mergeVertices(g); }
  g.computeVertexNormals();
  addHeight(g);
  return g;
}

/** Per-vertex height within the shape, 0 (bottom) .. 1 (top), as attribute aH. */
function addHeight(g: THREE.BufferGeometry): void {
  const p = g.getAttribute('position') as THREE.BufferAttribute;
  let y0 = Infinity, y1 = -Infinity;
  for (let i = 0; i < p.count; i++) { const y = p.getY(i); y0 = Math.min(y0, y); y1 = Math.max(y1, y); }
  const a = new Float32Array(p.count);
  for (let i = 0; i < p.count; i++) a[i] = (p.getY(i) - y0) / Math.max(1e-6, y1 - y0);
  g.setAttribute('aH', new THREE.BufferAttribute(a, 1));
}

/**
 * Lunar look for MeshStandard rocks: specular off (rock under a dust coat has no gloss), the direct diffuse term
 * uses the terrain's lunar-Lambert law (a weaker limb-flattening, rock is less porous than regolith) so a boulder
 * and the soil around it respond alike to a grazing sun, and the base darkens where the rock is dusted and occluded
 * by the soil it sits in.
 */
function lunarRock(m: THREE.MeshStandardMaterial): void {
  m.onBeforeCompile = (sh) => {
    sh.vertexShader = sh.vertexShader.replace('void main() {', 'attribute float aH;\nvarying float vRockH;\nvoid main() {')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nvRockH = aH;');
    const pars = `float rockLunar(vec3 N, vec3 L, vec3 V) {
  float cosI = max(dot(N, L), 0.0), cosE = max(dot(N, V), 1e-3);
  float a = degrees(acos(clamp(dot(L, V), -1.0, 1.0)));
  float LL = 0.6 * clamp(1.0 - 0.019 * a + 2.42e-4 * a * a - 1.46e-6 * a * a * a, 0.0, 1.0);
  return (2.0 * LL * cosI / (cosI + cosE) + (1.0 - LL) * cosI) * (1.0 + 0.4 * exp(-a / 5.0) + 0.15 * exp(-a / 20.0));
}
` + THREE.ShaderChunk.lights_physical_pars_fragment.replace(
      'reflectedLight.directDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );',
      'reflectedLight.directDiffuse += directLight.color * rockLunar( geometryNormal, directLight.direction, geometryViewDir ) * BRDF_Lambert( material.diffuseColor );');
    sh.fragmentShader = sh.fragmentShader.replace('void main() {', 'varying float vRockH;\nvoid main() {')
      .replace('#include <lights_physical_pars_fragment>', pars)
      // dusty base: the lowest part takes the regolith's warm tan and darkens toward the soil line (contact occlusion)
      .replace('#include <color_fragment>', `#include <color_fragment>
  { float up = smoothstep(0.02, 0.42, vRockH);
    diffuseColor.rgb = mix(vec3(0.15, 0.13, 0.105), diffuseColor.rgb, 0.3 + 0.7 * up) * mix(0.42, 1.0, smoothstep(0.0, 0.3, vRockH)); }`)
      .replace('#include <lights_physical_fragment>', '#include <lights_physical_fragment>\n  material.specularColor = vec3(0.0); material.specularF90 = 0.0;')
      // the shaded faces see mostly sunlit regolith, not black sky: grey-warm the bluish ambient, more on faces turned down
      .replace('#include <lights_fragment_end>', `#ifdef RE_IndirectDiffuse
  { vec3 upV = normalize((viewMatrix * vec4(0.0, 1.0, 0.0, 0.0)).xyz);
    float dn = clamp(0.5 - 0.5 * dot(normal, upV), 0.0, 1.0);
    vec3 warm = vec3(dot(irradiance, vec3(0.3333))) * vec3(1.18, 1.0, 0.8);
    irradiance = mix(irradiance, warm * (1.0 + 0.35 * dn), 0.55 + 0.35 * dn); }
#endif
#include <lights_fragment_end>`);
  };
}

/** Speckled basalt and breccia albedo (sRGB), shared by all rocks. */
function rockTexture(): THREE.Texture | null {
  if (typeof document === 'undefined') return null;
  const c = document.createElement('canvas'); c.width = c.height = 256;
  const g = c.getContext('2d')!, r = rng(77);
  g.fillStyle = '#8e8a83'; g.fillRect(0, 0, 256, 256);
  for (let i = 0; i < 5000; i++) {
    const v = (60 + r() * 150) | 0, a = 0.15 + r() * 0.5;
    g.fillStyle = `rgba(${v},${v - 3},${v - 7},${a})`;
    const s = r() < 0.08 ? 2 + r() * 5 : 0.6 + r() * 1.6;
    g.fillRect(r() * 256, r() * 256, s, s);
  }
  // pale clasts in breccia
  for (let i = 0; i < 90; i++) { g.fillStyle = `rgba(210,205,196,${0.25 + r() * 0.35})`; g.beginPath(); g.ellipse(r() * 256, r() * 256, 1 + r() * 4, 1 + r() * 3, r() * 3, 0, 7); g.fill(); }
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.wrapS = t.wrapT = THREE.RepeatWrapping; t.anisotropy = 8;
  return t;
}

/** pebbles within this distance of the focus (m) get the 80-face stone, the rest the 20-face one */
const PEB_NEAR = 11;

export class Rocks {
  /** all rock and pebble meshes (add this group to the scene) */
  readonly mesh = new THREE.Group();
  private readonly near: THREE.InstancedMesh[] = []; private readonly far: THREE.InstancedMesh[] = [];
  private readonly nN = new Int32Array(VARIANTS); private readonly nF = new Int32Array(VARIANTS);
  private readonly R: NonNullable<TerrainData['rocks']>;
  private fx = 1e9; private fz = 1e9; private radius = 0; private max = 0; private total = 0;
  private readonly m = new THREE.Matrix4(); private readonly q = new THREE.Quaternion(); private readonly e = new THREE.Euler();
  private readonly p = new THREE.Vector3(); private readonly s = new THREE.Vector3();
  private readonly col = new THREE.Color();
  private cx = 0; private cz = 0;
  private readonly pebbles: THREE.InstancedMesh; private readonly pebblesLo: THREE.InstancedMesh;
  private pebMax = 0; private px = 1e9; private pz = 1e9;
  private readonly heightAt: (x: number, z: number) => number;
  /** soft dark disc on the soil under each near rock (ambient occlusion of the regolith by the rock), one draw */
  private readonly contact: THREE.InstancedMesh; private nC = 0;
  private readonly nrm = new THREE.Vector3(); private readonly qy = new THREE.Quaternion();

  private addContact(i: number, r: number, sh: number): void {
    const R = this.R, x = R.x[i]!, z = R.z[i]!, e = Math.max(0.3, r);
    // tilt to the local slope so the disc lies on the ground instead of cutting into it
    this.nrm.set(this.heightAt(x - e, z) - this.heightAt(x + e, z), 2 * e, this.heightAt(x, z - e) - this.heightAt(x, z + e)).normalize();
    this.q.setFromUnitVectors(UP, this.nrm).multiply(this.qy.setFromAxisAngle(UP, R.yaw[i]!));
    this.p.set(x, R.y[i]!, z).addScaledVector(this.nrm, 0.02);
    const k = 1.55 + 0.25 * sh;
    this.s.set(r * (0.9 + 0.35 * sh) * k, 1, r * (1.15 - 0.3 * sh) * k);
    this.m.compose(this.p, this.q, this.s);
    this.contact.setMatrixAt(this.nC++, this.m);
  }

  constructor(rocks: NonNullable<TerrainData['rocks']>, heightAt: (x: number, z: number) => number, capacity = 40000) {
    this.R = rocks; this.heightAt = heightAt;
    const map = rockTexture();
    // procedural map mean ~0.27 linear: x 0.75 matches the scan's ~0.2 below
    const angular = new THREE.MeshStandardMaterial({ color: new THREE.Color(0.75, 0.75, 0.75), map, roughness: 0.93, metalness: 0, flatShading: true });
    const smooth = new THREE.MeshStandardMaterial({ color: new THREE.Color(0.75, 0.75, 0.75), map, roughness: 0.96, metalness: 0 });
    lunarRock(angular); lunarRock(smooth);
    // scanned rock surface once it loads: albedo, normal and roughness (sphere UVs, repeated so grains stay small)
    const T = textures();
    if (T) {
      for (const m of [angular, smooth]) {
        // scan mean ~0.33 linear: x 0.6 gives ~0.2, a little above mature soil (~0.15) as fresher rock is
        whenReady(T.rockMap, () => { m.map = T.rockMap; m.color.setScalar(0.6); m.needsUpdate = true; });
        whenReady(T.rockN, () => { m.normalMap = T.rockN; m.normalScale.set(1.2, 1.2); m.needsUpdate = true; });
        whenReady(T.rockR, () => { m.roughnessMap = T.rockR; m.roughness = 1; m.needsUpdate = true; });
      }
      for (const t of [T.rockMap, T.rockN, T.rockR]) t.repeat.set(2, 1);
    }
    const per = Math.ceil(capacity / VARIANTS * 1.6);
    for (let v = 0; v < VARIANTS; v++) {
      const mat = isSmooth(v) ? smooth : angular;
      const hi = new THREE.InstancedMesh(rockGeometry(v, 3), mat, Math.min(per, 4000));
      const lo = new THREE.InstancedMesh(rockGeometry(v, 1), mat, per);
      for (const im of [hi, lo]) {
        im.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
        im.instanceColor = new THREE.InstancedBufferAttribute(new Float32Array(im.count * 3), 3);
        im.castShadow = true; im.receiveShadow = true; im.frustumCulled = false; im.count = 0;
        this.mesh.add(im);
      }
      this.near.push(hi); this.far.push(lo);
    }
    // pebbles: 80 faces close to the focus, 20 beyond PEB_NEAR, where a 2-14 cm stone covers only a few pixels (80
    // sub-pixel triangles there cost quad overshading and MSAA work for nothing visible)
    const pebble = (detail: number, n: number): THREE.InstancedMesh => {
      const pg = new THREE.IcosahedronGeometry(1, detail);
      const pp = pg.getAttribute('position') as THREE.BufferAttribute;
      for (let i = 0; i < pp.count; i++) { const x = pp.getX(i), y = pp.getY(i), z = pp.getZ(i); const k = 1 + 0.18 * Math.sin(4.1 * x + 2.3 * z) + 0.12 * Math.sin(3.3 * y - 1.7 * x); pp.setXYZ(i, x * k, y * k * 0.6, z * k); }
      pg.computeVertexNormals();
      addHeight(pg);
      const im = new THREE.InstancedMesh(pg, angular, n);
      im.instanceColor = new THREE.InstancedBufferAttribute(new Float32Array(n * 3), 3);
      im.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
      im.receiveShadow = true; im.castShadow = false; im.frustumCulled = false; im.count = 0;
      this.mesh.add(im);
      return im;
    };
    this.pebbles = pebble(1, 24000); this.pebblesLo = pebble(0, 24000);
    const cg = new THREE.PlaneGeometry(2, 2); cg.rotateX(-Math.PI / 2);
    const cm = new THREE.ShaderMaterial({
      transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -4,
      vertexShader: 'varying vec2 vP;\nvoid main() { vP = position.xz; gl_Position = projectionMatrix * modelViewMatrix * instanceMatrix * vec4(position, 1.0); }',
      // falls off from the rock's footprint (|vP| ~ 0.6) to nothing at the disc edge
      fragmentShader: 'varying vec2 vP;\nvoid main() { float d = length(vP); float a = 1.0 - smoothstep(0.35, 1.0, d); gl_FragColor = vec4(0.0, 0.0, 0.0, 0.62 * a * a); }',
    });
    this.contact = new THREE.InstancedMesh(cg, cm, 6000);
    this.contact.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
    this.contact.frustumCulled = false; this.contact.count = 0; this.contact.renderOrder = -1;
    this.mesh.add(this.contact);
  }

  setTier(radius: number, max: number, pebbles = 0): void {
    this.radius = radius; this.max = max; this.pebMax = Math.min(pebbles, 24000);
    this.pebbles.visible = pebbles > 0; this.pebblesLo.visible = pebbles > 0;
    this.fx = 1e9; this.px = 1e9; // force rebuilds
  }

  private add(i: number): void {
    if (this.total >= this.max) return;
    const R = this.R, dx = R.x[i]! - this.cx, dz = R.z[i]! - this.cz, d2 = dx * dx + dz * dz;
    // Outside the full-density ring keep only boulders that still project
    // to roughly two pixels or more in a 900p chase view.
    if (d2 > this.radius * this.radius && (d2 > 4 * this.radius * this.radius || R.r[i]! ** 2 < d2 * 0.00000144)) return;
    const r = R.r[i]!, sh = R.shape[i]!;
    const v = (i * 2654435761 >>> 0) % VARIANTS;
    const near = d2 < NEAR * NEAR;
    const im = near ? this.near[v]! : this.far[v]!, cnt = near ? this.nN : this.nF;
    if (cnt[v]! >= im.instanceMatrix.count) return;
    const h = ((i * 40503) >>> 0) / 4294967296;
    this.e.set((h - 0.5) * 0.5, R.yaw[i]!, (((i * 9973) >>> 0) % 1000 / 1000 - 0.5) * 0.5);
    this.q.setFromEuler(this.e);
    const sy = r * (0.75 + 0.35 * (1 - sh));
    this.p.set(R.x[i]!, R.y[i]! - sy * (0.18 + 0.2 * h), R.z[i]!); // partly buried
    this.s.set(r * (0.9 + 0.35 * sh), sy, r * (1.15 - 0.3 * sh));
    this.m.compose(this.p, this.q, this.s);
    const k = cnt[v]!;
    im.setMatrixAt(k, this.m);
    // albedo classes: most rocks are breccia close to the soil, some fresh anorthosite (bright), some basalt (dark)
    const cls = ((i * 2246822519) >>> 0) / 4294967296;
    // hue per class: anorthosite near-neutral pale, basalt dark brown-grey, breccia warm tan with a per-rock spread
    const b = (0.78 + 0.4 * h) * (cls < 0.12 ? 1.35 : cls > 0.85 ? 0.6 : 1), w = ((i * 668265263) >>> 0) / 4294967296;
    if (cls < 0.12) this.col.setRGB(b, b * 0.99, b * 0.96);
    else if (cls > 0.85) this.col.setRGB(b, b * 0.92, b * 0.84);
    else this.col.setRGB(b * (1.02 + 0.06 * w), b * (0.95 + 0.03 * sh), b * (0.86 + 0.08 * (1 - w)));
    im.setColorAt(k, this.col);
    cnt[v] = k + 1; this.total++;
    if (near && this.nC < this.contact.instanceMatrix.count) this.addContact(i, r, sh);
  }

  /** Rebuilds the instance lists when the focus moved more than 6 m. */
  update(x: number, z: number): void {
    this.updatePebbles(x, z);
    if ((x - this.fx) ** 2 + (z - this.fz) ** 2 < 36) return;
    this.fx = x; this.fz = z; this.cx = x; this.cz = z; this.total = 0; this.nC = 0; this.nN.fill(0); this.nF.fill(0);
    const R = this.R, rad = 2 * this.radius;
    const c0x = Math.max(0, Math.floor((x - rad + R.half) / R.cell)), c1x = Math.min(R.cells - 1, Math.floor((x + rad + R.half) / R.cell));
    const c0z = Math.max(0, Math.floor((z - rad + R.half) / R.cell)), c1z = Math.min(R.cells - 1, Math.floor((z + rad + R.half) / R.cell));
    const cxm = Math.floor((x + R.half) / R.cell), czm = Math.floor((z + R.half) / R.cell);
    // Walk each perimeter once. Scanning all interior cells for each new
    // ring would make the larger search cubic in the draw radius.
    const ring = Math.max(cxm - c0x, c1x - cxm, czm - c0z, c1z - czm);
    for (let d = 0; d <= ring && this.total < this.max; d++) {
      for (let cz = Math.max(c0z, czm - d); cz <= Math.min(c1z, czm + d); cz++) {
        const step = Math.abs(cz - czm) === d ? 1 : 2 * d;
        for (let cx = cxm - d; cx <= cxm + d; cx += step) {
          if (cx < c0x || cx > c1x) continue;
          const c = cz * R.cells + cx;
          for (let i = R.start[c]!; i < R.start[c + 1]!; i++) this.add(i);
        }
      }
    }
    for (let v = 0; v < VARIANTS; v++) for (const [im, n] of [[this.near[v]!, this.nN[v]!], [this.far[v]!, this.nF[v]!]] as const) {
      im.count = n;
      im.instanceMatrix.clearUpdateRanges(); im.instanceMatrix.addUpdateRange(0, n * 16); im.instanceMatrix.needsUpdate = true;
      if (im.instanceColor) { im.instanceColor.clearUpdateRanges(); im.instanceColor.addUpdateRange(0, n * 3); im.instanceColor.needsUpdate = true; }
    }
    const c = this.contact; c.count = this.nC;
    c.instanceMatrix.clearUpdateRanges(); c.instanceMatrix.addUpdateRange(0, this.nC * 16); c.instanceMatrix.needsUpdate = true;
  }

  /** Eye-only pebble field: deterministic per 1 m cell, nearest cells first, ~5 per square metre. */
  private updatePebbles(x: number, z: number): void {
    if (this.pebMax <= 0 || (x - this.px) ** 2 + (z - this.pz) ** 2 < 9) return;
    this.px = x; this.pz = z;
    const rad = Math.sqrt(this.pebMax / (5 * Math.PI)), ci = Math.floor(x), cj = Math.floor(z), ring = Math.ceil(rad);
    let n = 0, nh = 0, nl = 0;
    for (let d = 0; d <= ring && n < this.pebMax; d++) {
      for (let j = cj - d; j <= cj + d; j++) for (let i = ci - d; i <= ci + d; i++) {
        if (Math.max(Math.abs(i - ci), Math.abs(j - cj)) !== d) continue;
        let s = (Math.imul(i, 73856093) ^ Math.imul(j, 19349663)) >>> 0;
        const rnd = (): number => ((s = (s * 1664525 + 1013904223) >>> 0) / 4294967296);
        const k = 3 + Math.floor(rnd() * 5);
        for (let t = 0; t < k && n < this.pebMax; t++) {
          const px = i + rnd(), pz = j + rnd(), sz = 0.025 + 0.11 * rnd() ** 3;
          this.e.set(rnd() * 6, rnd() * 6, rnd() * 6); this.q.setFromEuler(this.e);
          this.p.set(px, this.heightAt(px, pz) - sz * 0.12, pz); this.s.set(sz, sz, sz); // sunk into the soil
          this.m.compose(this.p, this.q, this.s);
          const near = (px - x) ** 2 + (pz - z) ** 2 < PEB_NEAR * PEB_NEAR, im = near ? this.pebbles : this.pebblesLo, k = near ? nh++ : nl++;
          im.setMatrixAt(k, this.m);
          const b = 0.6 + 0.5 * rnd(), w = rnd(); this.col.setRGB(b * (1.02 + 0.06 * w), b * 0.95, b * (0.86 + 0.08 * (1 - w))); im.setColorAt(k, this.col);
          n++;
        }
      }
    }
    for (const [im, c] of [[this.pebbles, nh], [this.pebblesLo, nl]] as const) {
      im.count = c;
      im.instanceMatrix.clearUpdateRanges(); im.instanceMatrix.addUpdateRange(0, c * 16); im.instanceMatrix.needsUpdate = true;
      const ic = im.instanceColor!; ic.clearUpdateRanges(); ic.addUpdateRange(0, c * 3); ic.needsUpdate = true;
    }
  }
}
