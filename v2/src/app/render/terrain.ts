// GPU terrain: CDLOD nodes (cdlod.ts) drawn as instances of one N x N grid; the vertex shader lifts each vertex from a
// 32-bit height texture (exact match with the physics heightfield) and morphs it toward the coarser grid near the
// edge of its LOD range. Shading is Lunar-Lambert (McEwen 1991) with the sun shadow map near the camera, a map-wide
// horizon mask for terrain shadows far away, procedural regolith detail up close and the rover's headlights.
import * as THREE from 'three';
import { CdlodSelector, MORPH_START } from './cdlod.ts';
import type { Tier } from './quality.ts';
import type { TerrainData } from '../worker/protocol.ts';
import { textures, whenReady } from './textures.ts';

const MAX_LEVELS = 10;

const VERT_COMMON = /* glsl */ `
uniform highp sampler2D uHeight;
uniform float uHalf, uSpacing, uN, uGrid, uMorphStart;
uniform vec3 uCam;
uniform float uRanges[${MAX_LEVELS}];
attribute vec4 aNode;
float hFetch(ivec2 p) { p = clamp(p, ivec2(0), ivec2(int(uN) - 1)); return texelFetch(uHeight, p, 0).r; }
float terrainHeight(vec2 w) {
  vec2 f = (w + uHalf) / uSpacing; vec2 i = floor(f); vec2 t = f - i; ivec2 p = ivec2(i);
  float a = hFetch(p), b = hFetch(p + ivec2(1, 0)), c = hFetch(p + ivec2(0, 1)), d = hFetch(p + ivec2(1, 1));
  return mix(mix(a, b, t.x), mix(c, d, t.x), t.y);
}
vec3 terrainPos(vec2 g, out float morph) {
  float size = aNode.z; int lvl = int(aNode.w + 0.5);
  vec2 gi = floor(g * uGrid + 0.5);
  float stp = size / uGrid;
  vec2 w = aNode.xy + gi * stp;
  float dist = distance(vec3(w.x, terrainHeight(w), w.y), uCam);
  float r = uRanges[lvl];
  float k = clamp((dist - uMorphStart * r) / ((1.0 - uMorphStart) * r), 0.0, 1.0);
  gi -= fract(gi * 0.5) * 2.0 * k;
  w = aNode.xy + gi * stp;
  morph = k + float(lvl);
  return vec3(w.x, terrainHeight(w), w.y);
}
`;

const VERT = /* glsl */ `
#include <common>
#include <shadowmap_pars_vertex>
${VERT_COMMON}
varying vec3 vWorld;
varying float vLod;
void main() {
  float m;
  vec3 p = terrainPos(position.xz, m);
  vLod = m;
  vWorld = p;
  vec4 worldPosition = vec4(p, 1.0);
  vec3 transformedNormal = normalMatrix * vec3(0.0, 1.0, 0.0);
  #include <shadowmap_vertex>
  gl_Position = projectionMatrix * viewMatrix * worldPosition;
}
`;

const FRAG = /* glsl */ `
#include <common>
#include <packing>
#include <lights_pars_begin>
#include <shadowmap_pars_fragment>
#include <shadowmask_pars_fragment>
uniform sampler2D uNormal, uHorizon;
uniform float uHalf, uSpacing, uN;
uniform vec3 uCam, uSunDir, uSunColor, uEarthDir, uEarthColor;
uniform float uAlbedo, uDetail, uShowLod, uHasHorizon;
uniform vec3 uHeadPos, uHeadDir; uniform float uHeadI;
uniform vec4 uPad; // x, z, radius, brightness
uniform vec4 uDock;
uniform sampler2D uGN, uGN2, uGH; uniform float uGround;
uniform sampler2D uTrack; uniform vec4 uTrackRect; // x, z centre, size (m), texel (uv)
varying vec3 vWorld;
varying float vLod;

float hash12(vec2 p) { vec3 p3 = fract(vec3(p.xyx) * 0.1031); p3 += dot(p3, p3.yzx + 33.33); return fract((p3.x + p3.y) * p3.z); }
// value noise with analytic derivatives (Quilez)
vec3 noised(vec2 x) {
  vec2 i = floor(x), f = fract(x);
  vec2 u = f * f * (3.0 - 2.0 * f), du = 6.0 * f * (1.0 - f);
  float a = hash12(i), b = hash12(i + vec2(1, 0)), c = hash12(i + vec2(0, 1)), d = hash12(i + vec2(1, 1));
  return vec3(a + (b - a) * u.x + (c - a) * u.y + (a - b - c + d) * u.x * u.y,
              du * (vec2(b - a, c - a) + (a - b - c + d) * u.yx));
}
// sum of crater bends over the 3x3 neighbouring cells: (dN.x, dN.z, albedo delta)
vec2 mcHash(vec2 c) { return fract(sin(vec2(dot(c, vec2(127.1, 311.7)), dot(c, vec2(269.5, 183.3)))) * 43758.5453); }
vec3 microCraters(vec2 p, float cell, float rMax) {
  vec2 ci = floor(p / cell); vec3 acc = vec3(0.0);
  for (int j = -1; j <= 1; j++) for (int i = -1; i <= 1; i++) {
    vec2 c = ci + vec2(float(i), float(j)), h = mcHash(c);
    if (h.x < 0.35) continue;                                  // ~65 % of the cells hold a crater
    float r = rMax * (0.08 + 0.92 * pow(fract(h.y * 7.31), 3.0));
    vec2 d = p - (c + 0.15 + 0.7 * h) * cell;
    float s = length(d) / r;
    if (s > 1.6) continue;
    vec2 u = d / max(length(d), 1e-4);
    // radial slope of the profile: bowl (s < 1) walls dip inward, the rim (1 < s < 1.6) falls away outward
    float sl = s < 1.0 ? 0.9 * s : -0.9 * (1.0 - smoothstep(1.0, 1.6, s)) * (1.6 - s) / 0.6;
    acc.xy -= u * sl * 0.55;
    acc.z += s < 1.0 ? -0.10 * (1.0 - s) : 0.14 * (1.0 - smoothstep(1.0, 1.5, s)) * smoothstep(0.95, 1.05, s);
  }
  return acc;
}

float lunarLambert(vec3 N, vec3 L, vec3 V) {
  float cosI = max(dot(N, L), 0.0), cosE = max(dot(N, V), 1e-3);
  float a = degrees(acos(clamp(dot(L, V), -1.0, 1.0)));
  float LL = clamp(1.0 - 0.019 * a + 2.42e-4 * a * a - 1.46e-6 * a * a * a, 0.0, 1.0);
  // opposition surge: shadow hiding and coherent backscatter brighten the ground near zero phase (the bright halo
  // around the camera's own shadow point in Apollo photos)
  float surge = 1.0 + 0.55 * exp(-a / 5.0) + 0.2 * exp(-a / 20.0);
  return (2.0 * LL * cosI / (cosI + cosE) + (1.0 - LL) * cosI) * surge;
}
float trackH(vec2 uv) { vec4 t = texture2D(uTrack, uv); return 0.6 * t.b - 0.55 * t.r - 0.18 * t.g; }
void main() {
  vec2 nuv = ((vWorld.xz + uHalf) / uSpacing + 0.5) / uN;
  vec2 nn = texture2D(uNormal, nuv).rg * 2.0 - 1.0;
  vec3 N = normalize(vec3(nn.x, sqrt(max(0.0, 1.0 - dot(nn, nn))), nn.y));
  vec3 V = normalize(uCam - vWorld);
  float dist = length(uCam - vWorld);
  float alb = uAlbedo;
  // large-scale albedo variation, streaky ejecta rays and a warm/cool tint so the surface is not one flat grey
  vec3 big = noised(vWorld.xz / 140.0), mid = noised(vWorld.xz / 23.0), rays = noised(vec2(vWorld.x + vWorld.z * 0.35, vWorld.z - vWorld.x * 0.2) / 55.0);
  alb *= 0.62 + 0.55 * big.x + 0.30 * (mid.x - 0.5) + 0.22 * (rays.x - 0.5);
  vec3 tint = mix(vec3(0.92, 0.95, 1.04), vec3(1.08, 1.02, 0.92), big.x);
  // mid-range relief (visible out to the horizon): bends the normal so the sun rakes across small ridges and dips
  float far = smoothstep(8.0, 60.0, dist);
  vec3 m1 = noised(vWorld.xz * 0.21), m2 = noised(vWorld.xz * 0.63);
  vec2 gm = m1.yz * 0.55 + m2.yz * 0.18;
  N = normalize(N + vec3(-gm.x, 0.0, -gm.y) * 0.42 * mix(1.0, 0.7, far));
  alb *= 1.0 + 0.30 * (m1.x - 0.5) + 0.14 * (m2.x - 0.5);
  if (uDetail > 0.5) {
    float fade = 1.0 - smoothstep(25.0, 90.0, dist);
    if (fade > 0.0) {
      vec3 n1 = noised(vWorld.xz * 1.7), n2 = noised(vWorld.xz * 6.3), n3 = noised(vWorld.xz * 19.0);
      vec2 g = n1.yz * 0.10 + n2.yz * 0.05 + n3.yz * 0.012;
      N = normalize(N + vec3(-g.x, 0.0, -g.y) * fade);
      alb *= 1.0 + fade * (0.16 * (n1.x - 0.5) + 0.12 * (n2.x - 0.5) + 0.08 * (n3.x - 0.5));
      // small fresh craters (0.2-2.4 m, below the physics map's 6 m floor): bowl + raised rim as a normal bend,
      // bright ejecta on the rim and a darker floor. Two scales of jittered cells, power-law sizes (many small).
      vec3 mc = microCraters(vWorld.xz, 4.0, 2.4) + microCraters(vWorld.xz + 31.7, 1.4, 0.7) * 0.8;
      N = normalize(N + vec3(mc.x, 0.0, mc.y) * fade);
      alb *= 1.0 + mc.z * fade;
      if (uGround > 0.5) {
        // scanned regolith: two scales, the second rotated and blended by a noise mask so the tiling never reads
        vec2 p1 = vWorld.xz / 2.6;
        vec2 p2 = mat2(0.8, -0.6, 0.6, 0.8) * vWorld.xz / 6.3 + 17.3;
        float mask = smoothstep(0.35, 0.65, n1.x);
        vec3 t1 = texture2D(uGN, p1).xyz * 2.0 - 1.0, t2 = texture2D(uGN2, p2).xyz * 2.0 - 1.0;
        vec2 d2 = mat2(0.8, 0.6, -0.6, 0.8) * t2.xy; // rotate the second map's slope back to world axes
        vec2 tg = mix(t1.xy, d2, mask) + t1.xy * 0.35 * mask;
        float hgt = mix(texture2D(uGH, p1).r, texture2D(uGH, p2 * 1.3).r, mask * 0.6);
        float gf = 1.0 - smoothstep(14.0, 60.0, dist);
        N = normalize(N + vec3(tg.x, 0.0, tg.y) * 0.9 * gf);
        // cavities hold shadow and fine dark grains, crests catch light
        alb *= mix(1.0, 0.72 + 0.5 * hgt, gf);
      }
    }
  }
  // landing pad and dock pad: compacted, lighter regolith
  float dp = length(vWorld.xz - uPad.xy);
  alb *= 1.0 + uPad.w * (1.0 - smoothstep(uPad.z - 2.0, uPad.z, dp));
  float dd = length(vWorld.xz - uDock.xy);
  alb *= 1.0 + uDock.w * (1.0 - smoothstep(uDock.z - 0.5, uDock.z, dd));
  // wheel tracks: compacted ruts (darker), chevron tread and raised berms, as albedo and a normal bend
  if (uTrackRect.z > 0.0) {
    vec2 tuv = vec2((vWorld.x - uTrackRect.x) / uTrackRect.z + 0.5, 0.5 - (vWorld.z - uTrackRect.y) / uTrackRect.z);
    if (tuv.x > 0.01 && tuv.y > 0.01 && tuv.x < 0.99 && tuv.y < 0.99 && dist < 220.0) {
      vec4 tk = texture2D(uTrack, tuv);
      if (tk.r + tk.b > 0.002) {
        float e = uTrackRect.w, m = 0.05 / (2.0 * e * uTrackRect.z);
        float hx = (trackH(tuv + vec2(e, 0.0)) - trackH(tuv - vec2(e, 0.0))) * m;
        float hz = -(trackH(tuv + vec2(0.0, e)) - trackH(tuv - vec2(0.0, e))) * m;
        N = normalize(N + vec3(-hx, 0.0, -hz));
        alb *= 1.0 - 0.2 * tk.r - 0.06 * tk.g + 0.05 * tk.b;
      }
    }
  }
  float sh = 1.0;
  #ifdef USE_SHADOWMAP
  sh = getShadowMask();
  #endif
  if (uHasHorizon > 0.5) sh = min(sh, texture2D(uHorizon, (vWorld.xz + uHalf) / (2.0 * uHalf)).r);
  vec3 col = tint * alb * uSunColor * lunarLambert(N, uSunDir, V) * sh;
  col += alb * uEarthColor * (0.35 + 0.65 * max(dot(N, uEarthDir), 0.0));
  if (uHeadI > 0.0) {
    vec3 Lh = uHeadPos - vWorld; float d2 = dot(Lh, Lh); Lh *= inversesqrt(d2);
    float cone = smoothstep(0.80, 0.93, dot(-Lh, uHeadDir));
    col += alb * uHeadI * cone * max(dot(N, Lh), 0.0) / (1.0 + d2 * 0.02);
  }
  if (uShowLod > 0.5) {
    float l = floor(vLod);
    vec3 lc = 0.5 + 0.5 * cos(6.2831 * (l * 0.17 + vec3(0.0, 0.33, 0.67)));
    col = mix(col, lc * 0.4, 0.45) + vec3(fract(vLod) * 0.15, 0.0, 0.0);
  }
  col = clamp(col, vec3(0.0), vec3(3.0e4));
  col = mix(col, col * col * 1.6 + col * 0.15, 0.55); // gentle contrast so shadows are deep and lit faces pop
  gl_FragColor = vec4(col, 1.0);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}
`;

export class TerrainRenderer {
  readonly mesh: THREE.Mesh<THREE.InstancedBufferGeometry, THREE.ShaderMaterial>;
  readonly selector: CdlodSelector;
  readonly uniforms: Record<string, THREE.IUniform>;
  readonly heightTex: THREE.DataTexture; readonly normalTex: THREE.DataTexture;
  horizonTex: THREE.DataTexture | null = null;
  private nodeAttr: THREE.InstancedBufferAttribute;
  private grid = 0;
  private readonly frustum = new THREE.Frustum();
  private readonly pv = new THREE.Matrix4();
  private readonly planes = new Float64Array(24);
  private readonly depthMat: THREE.MeshDepthMaterial;
  readonly data: TerrainData;
  private keepR2 = 0;

  constructor(data: TerrainData, maxAniso: number) {
    this.data = data;
    const n = data.n;
    this.heightTex = new THREE.DataTexture(data.h as Float32Array<ArrayBuffer>, n, n, THREE.RedFormat, THREE.FloatType);
    this.heightTex.internalFormat = 'R32F';
    this.heightTex.minFilter = THREE.NearestFilter; this.heightTex.magFilter = THREE.NearestFilter;
    this.heightTex.generateMipmaps = false; this.heightTex.needsUpdate = true;
    this.normalTex = new THREE.DataTexture(normalMap(data) as Uint8Array<ArrayBuffer>, n, n, THREE.RGFormat, THREE.UnsignedByteType);
    this.normalTex.minFilter = THREE.LinearMipmapLinearFilter; this.normalTex.magFilter = THREE.LinearFilter;
    this.normalTex.generateMipmaps = true; this.normalTex.anisotropy = Math.min(8, maxAniso); this.normalTex.needsUpdate = true;
    // the root covers the whole map; 5 levels below it gives ~80 m finest nodes on the 2.56 km map
    const levels = Math.max(1, Math.round(Math.log2((2 * data.half) / 80)));
    this.selector = new CdlodSelector({ half: data.half, levels, finestRange: 320, minY: data.minH - 1, maxY: data.maxH + 1, maxNodes: 2048 });
    const ranges = new Array<number>(MAX_LEVELS).fill(1e9);
    this.uniforms = THREE.UniformsUtils.merge([THREE.UniformsLib.lights, {
      uHeight: { value: null }, uNormal: { value: null }, uHorizon: { value: null },
      uHalf: { value: data.half }, uSpacing: { value: data.spacing }, uN: { value: n }, uGrid: { value: 32 }, uMorphStart: { value: MORPH_START },
      uCam: { value: new THREE.Vector3() }, uRanges: { value: ranges },
      uSunDir: { value: new THREE.Vector3(0, 1, 0) }, uSunColor: { value: new THREE.Color(1, 1, 1) },
      uEarthDir: { value: new THREE.Vector3(0, 0.2, -1).normalize() }, uEarthColor: { value: new THREE.Color(0.016, 0.02, 0.028) },
      uAlbedo: { value: 0.16 }, uDetail: { value: 1 }, uShowLod: { value: 0 }, uHasHorizon: { value: 0 },
      uHeadPos: { value: new THREE.Vector3() }, uHeadDir: { value: new THREE.Vector3(1, 0, 0) }, uHeadI: { value: 0 },
      uPad: { value: new THREE.Vector4(0, 0, 0, 0) }, uTrack: { value: null }, uGN: { value: null }, uGN2: { value: null }, uGH: { value: null }, uGround: { value: 0 }, uTrackRect: { value: new THREE.Vector4(0, 0, 0, 0) }, uDock: { value: new THREE.Vector4(0, 0, 0, 0) },
    }]);
    // merge() clones values: put the shared textures back by reference
    this.uniforms.uHeight!.value = this.heightTex; this.uniforms.uNormal!.value = this.normalTex;
    const mat = new THREE.ShaderMaterial({ uniforms: this.uniforms, vertexShader: VERT, fragmentShader: FRAG, lights: true });
    const geo = new THREE.InstancedBufferGeometry();
    this.nodeAttr = new THREE.InstancedBufferAttribute(this.selector.nodes, 4);
    this.nodeAttr.setUsage(THREE.DynamicDrawUsage);
    geo.setAttribute('aNode', this.nodeAttr);
    this.mesh = new THREE.Mesh(geo, mat);
    this.mesh.frustumCulled = false;
    this.mesh.receiveShadow = true;
    this.depthMat = new THREE.MeshDepthMaterial({ depthPacking: THREE.RGBADepthPacking });
    this.depthMat.onBeforeCompile = (sh) => {
      for (const k of ['uHeight', 'uHalf', 'uSpacing', 'uN', 'uGrid', 'uMorphStart', 'uCam', 'uRanges']) sh.uniforms[k] = this.uniforms[k]!;
      sh.vertexShader = sh.vertexShader.replace('void main() {', `${VERT_COMMON}\nvoid main() {`)
        .replace('#include <begin_vertex>', 'float _m; vec3 transformed = terrainPos(position.xz, _m);');
    };
    this.mesh.customDepthMaterial = this.depthMat;
    // scanned regolith detail, switched on once all three maps have arrived
    const T = textures(Math.min(16, maxAniso));
    if (T) {
      const u = this.uniforms; u.uGN!.value = T.groundN; u.uGN2!.value = T.groundN2; u.uGH!.value = T.groundH;
      let left = 3;
      for (const t of [T.groundN, T.groundN2, T.groundH]) whenReady(t, () => { if (--left === 0) u.uGround!.value = 1; });
    }
  }

  /** Grid density and LOD ranges for a tier (rebuilds the shared grid when its density changes). */
  setTier(t: Tier): void {
    this.uniforms.uDetail!.value = t.detail ? 1 : 0;
    this.mesh.castShadow = t.terrainCasts;
    const finestSize = (2 * this.data.half) / 2 ** this.selector.cfg.levels;
    this.selector.setRange(finestSize * t.rangeK);
    const r = this.uniforms.uRanges!.value as number[];
    for (let l = 0; l < MAX_LEVELS; l++) r[l] = l < this.selector.ranges.length ? this.selector.ranges[l]! : 1e9;
    this.keepR2 = t.shadowReach * t.shadowReach * 2.5;
    if (t.grid !== this.grid) {
      this.grid = t.grid;
      this.uniforms.uGrid!.value = t.grid;
      const g = gridGeometry(t.grid), geo = this.mesh.geometry;
      geo.setIndex(g.index); geo.setAttribute('position', g.getAttribute('position'));
      geo.boundingSphere = new THREE.Sphere(new THREE.Vector3(), 1e7);
    }
  }

  setHorizon(mask: Uint8Array, res: number): void {
    let tex = this.horizonTex;
    if (!tex || tex.image.width !== res) {
      tex?.dispose();
      tex = new THREE.DataTexture(mask as Uint8Array<ArrayBuffer>, res, res, THREE.RedFormat, THREE.UnsignedByteType);
      tex.minFilter = THREE.LinearFilter; tex.magFilter = THREE.LinearFilter; tex.generateMipmaps = false;
      tex.wrapS = tex.wrapT = THREE.ClampToEdgeWrapping;
      this.horizonTex = tex; this.uniforms.uHorizon!.value = tex;
    } else tex.image.data = mask;
    tex.needsUpdate = true;
    this.uniforms.uHasHorizon!.value = 1;
  }

  /** Selects nodes for the camera (allocation free). Nodes near the focus are kept even off-screen so they cast shadows into view. */
  update(cam: THREE.PerspectiveCamera, focusX: number, focusZ: number): void {
    (this.uniforms.uCam!.value as THREE.Vector3).copy(cam.position);
    this.pv.multiplyMatrices(cam.projectionMatrix, cam.matrixWorldInverse);
    this.frustum.setFromProjectionMatrix(this.pv);
    const pl = this.planes;
    for (let i = 0; i < 6; i++) { const p = this.frustum.planes[i]!; pl[4 * i] = p.normal.x; pl[4 * i + 1] = p.normal.y; pl[4 * i + 2] = p.normal.z; pl[4 * i + 3] = p.constant; }
    const s = this.selector;
    s.keep(focusX, focusZ, this.mesh.castShadow ? this.keepR2 : 0);
    const n = s.select(cam.position.x, cam.position.y, cam.position.z, pl);
    this.mesh.geometry.instanceCount = n;
    this.nodeAttr.clearUpdateRanges();
    this.nodeAttr.addUpdateRange(0, n * 4);
    this.nodeAttr.needsUpdate = true;
  }

  /** Bilinear height (CPU copy of the same field) for camera clamps and placement. */
  heightAt(x: number, z: number): number {
    const d = this.data, n = d.n;
    let fx = (x + d.half) / d.spacing, fz = (z + d.half) / d.spacing;
    fx = Math.min(Math.max(fx, 0), n - 1.001); fz = Math.min(Math.max(fz, 0), n - 1.001);
    const ix = fx | 0, iz = fz | 0, tx = fx - ix, tz = fz - iz, i = iz * n + ix, h = d.h;
    const a = h[i]!, b = h[i + 1]!, c = h[i + n]!, e = h[i + n + 1]!;
    return a + (b - a) * tx + (c - a) * tz + (a - b - c + e) * tx * tz;
  }
}

function gridGeometry(N: number): THREE.BufferGeometry {
  const pos = new Float32Array((N + 1) * (N + 1) * 3);
  let k = 0;
  for (let j = 0; j <= N; j++) for (let i = 0; i <= N; i++) { pos[k++] = i / N; pos[k++] = 0; pos[k++] = j / N; }
  const idx = new Uint32Array(N * N * 6);
  k = 0;
  for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) {
    const a = j * (N + 1) + i, b = a + 1, c = a + N + 1, d = c + 1;
    // alternate the diagonal so the mesh has no directional bias
    if ((i + j) & 1) { idx[k++] = a; idx[k++] = c; idx[k++] = b; idx[k++] = b; idx[k++] = c; idx[k++] = d; }
    else { idx[k++] = a; idx[k++] = c; idx[k++] = d; idx[k++] = a; idx[k++] = d; idx[k++] = b; }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  g.setIndex(new THREE.BufferAttribute(idx, 1));
  return g;
}

/** RG8 normal map (x and z of the unit normal) from central differences of the heightfield. */
export function normalMap(d: TerrainData): Uint8Array {
  const n = d.n, h = d.h, out = new Uint8Array(n * n * 2), s2 = 2 * d.spacing;
  for (let j = 0; j < n; j++) {
    const jm = j > 0 ? j - 1 : 0, jp = j < n - 1 ? j + 1 : n - 1;
    for (let i = 0; i < n; i++) {
      const im = i > 0 ? i - 1 : 0, ip = i < n - 1 ? i + 1 : n - 1;
      const gx = (h[j * n + ip]! - h[j * n + im]!) / s2, gz = (h[jp * n + i]! - h[jm * n + i]!) / s2;
      const m = 1 / Math.sqrt(gx * gx + 1 + gz * gz);
      const o = 2 * (j * n + i);
      out[o] = Math.round((-gx * m * 0.5 + 0.5) * 255); out[o + 1] = Math.round((-gz * m * 0.5 + 0.5) * 255);
    }
  }
  return out;
}
