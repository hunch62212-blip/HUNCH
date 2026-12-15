// Far landscape beyond the simulated map: a ring of lunar massifs and crater walls from the map edge out to ~8 km,
// render only (no physics). Lunar highlands are old and rounded by micrometeorite gardening, so the shapes are broad
// domes with a few sharper ridges, layered in depth so a low sun throws each range in front of the next. The fragment
// shader marches toward the sun through the ring heights (a polar height texture) for long self-shadows on the
// slopes, which is what gives the far field depth on an airless world.
import * as THREE from 'three';
import { FullScreenQuad } from 'three/addons/postprocessing/Pass.js';
import { impactRelief, RELIEF } from './relief.ts';
import type { TerrainData } from '../worker/protocol.ts';

const NA = 1024; // angular samples
const NR = 160; // radial samples
const R0 = 1100, R1 = 8200;
/** baked sun-shadow map over the ring (angular x radial texels) */
const SA = 2048, SR = 512;

function makeNoise(seed: number): (x: number, y: number) => number {
  const perm = new Uint8Array(512);
  let s = seed >>> 0 || 1;
  const p = Array.from({ length: 256 }, (_, i) => i);
  for (let i = 255; i > 0; i--) { s = (s * 1664525 + 1013904223) >>> 0; const j = s % (i + 1); [p[i], p[j]] = [p[j]!, p[i]!]; }
  for (let i = 0; i < 512; i++) perm[i] = p[i & 255]!;
  const h = (x: number, y: number): number => perm[(perm[x & 255]! + y) & 255]! / 255;
  return (x, y) => {
    const xi = Math.floor(x), yi = Math.floor(y), xf = x - xi, yf = y - yi;
    const u = xf * xf * (3 - 2 * xf), v = yf * yf * (3 - 2 * yf);
    const a = h(xi, yi), b = h(xi + 1, yi), c = h(xi, yi + 1), d = h(xi + 1, yi + 1);
    return a + (b - a) * u + (c - a) * v + (a - b - c + d) * u * v;
  };
}

const smooth = (a: number, b: number, x: number): number => { const t = Math.min(1, Math.max(0, (x - a) / (b - a))); return t * t * (3 - 2 * t); };

const VERT = /* glsl */ `
varying vec3 vWorld; varying vec3 vN;
void main() {
  vec4 w = modelMatrix * vec4(position, 1.0);
  vWorld = w.xyz; vN = normalize(mat3(modelMatrix) * normal);
  gl_Position = projectionMatrix * viewMatrix * w;
}
`;

const RING = /* glsl */ `
uniform sampler2D uH;
uniform float uR0, uR1;
float ringH(vec2 xz) {
  float r = length(xz);
  if (r < uR0 || r > uR1) return -1e5;
  float a = atan(xz.y, xz.x) / 6.2831853 + 0.5;
  // Angular samples wrap. Radial samples include both endpoints. Sample at texel
  // centres so the shadow march starts on the same slope as the mesh.
  vec2 size = vec2(textureSize(uH, 0));
  float row = (r - uR0) / (uR1 - uR0) * (size.y - 1.0);
  return texture2D(uH, (vec2(a * size.x, row) + 0.5) / size).r;
}
`;

// Sun shadow of the ring on itself, one texel per (angle, radius): the march toward the sun through the ring heights
// for long, soft-edged self shadows. It depends only on the position and the sun, so it is baked into a texture when
// the sun moves instead of being marched again for every massif pixel of every frame.
const BAKE_FRAG = /* glsl */ `
${RING}
uniform vec3 uSunDir;
uniform vec2 uSize;
void main() {
  vec2 ij = floor(gl_FragCoord.xy);
  float a = ((ij.x + 0.5) / uSize.x - 0.5) * 6.2831853, r = uR0 + (uR1 - uR0) * ij.y / (uSize.y - 1.0);
  vec2 xz = vec2(cos(a), sin(a)) * r;
  float y = ringH(xz);
  float sh = 1.0;
  vec2 d2 = uSunDir.xz; float l2 = length(d2);
  if (uSunDir.y < 0.6 && l2 > 1e-3) {
    vec2 dir = d2 / l2; float slope = uSunDir.y / l2;
    float t = 14.0;
    for (int i = 0; i < 56; i++) {
      vec2 p = xz + dir * t;
      float ry = y + slope * t;
      float h = ringH(p);
      sh = min(sh, clamp((ry - h) / (t * 0.018) + 0.5, 0.0, 1.0));
      if (sh <= 0.0) break;
      t *= 1.1;
    }
  }
  gl_FragColor = vec4(sh, 0.0, 0.0, 1.0);
}
`;

const FRAG = /* glsl */ `
${RELIEF}
#include <common>
uniform sampler2D uShadow;
uniform vec3 uSunDir, uSunColor, uEarthDir, uEarthColor, uCam;
uniform float uR0, uR1, uAlbedo;
uniform vec2 uShadowSize;
varying vec3 vWorld; varying vec3 vN;
float hash12(vec2 p) { vec3 p3 = fract(vec3(p.xyx) * 0.1031); p3 += dot(p3, p3.yzx + 33.33); return fract((p3.x + p3.y) * p3.z); }
float vnoise(vec2 x) { vec2 i = floor(x), f = fract(x); vec2 u = f * f * (3.0 - 2.0 * f);
  return mix(mix(hash12(i), hash12(i + vec2(1, 0)), u.x), mix(hash12(i + vec2(0, 1)), hash12(i + vec2(1, 1)), u.x), u.y); }
float lunarLambert(vec3 N, vec3 L, vec3 V) {
  float cosI = max(dot(N, L), 0.0), cosE = max(dot(N, V), 1e-3);
  float a = degrees(acos(clamp(dot(L, V), -1.0, 1.0)));
  float LL = clamp(1.0 - 0.019 * a + 2.42e-4 * a * a - 1.46e-6 * a * a * a, 0.0, 1.0);
  return (2.0 * LL * cosI / (cosI + cosE) + (1.0 - LL) * cosI) * (1.0 + 0.55 * exp(-a / 5.0) + 0.2 * exp(-a / 20.0));
}
void main() {
  vec3 N0 = normalize(vN), N = N0;
  // pixel footprint (m): detail layers fade out before they alias, so the far ranges never shimmer
  float fw = max(length(dFdx(vWorld.xz)), length(dFdy(vWorld.xz))) + 1e-3;
  // broad albedo: highland anorthosite is bright, with darker slumped patches
  float n1 = vnoise(vWorld.xz / 380.0), n2 = vnoise(vWorld.xz / 90.0);
  vec3 g = vec3(vnoise(vWorld.xz / 41.0 + 3.1), 0.0, vnoise(vWorld.xz / 41.0 - 7.7)) - 0.5;
  float k2 = 1.0 - smoothstep(0.18, 0.45, fw / 13.0);
  vec3 g2 = vec3(0.0); // skipped where it has faded (most far pixels)
  if (k2 > 0.0) g2 = vec3(vnoise(vWorld.xz / 13.0 + 9.4), 0.0, vnoise(vWorld.xz / 13.0 - 2.2)) - 0.5;
  N = normalize(N + vec3(1.0, 0.0, 1.0) * (g * 0.27 + g2 * 0.18 * k2));
  float alb = uAlbedo * (0.7 + 0.45 * n1 + 0.25 * (n2 - 0.5));
  // low ground and flat floors between the massifs carry darker, more mature (mare-like) soil; the upper slopes are
  // bright highland anorthosite. Gives each range a bright crest over a darker footing instead of one even grey.
  float hi = smoothstep(30.0, 650.0, vWorld.y);
  alb *= mix(0.72, 1.12, hi) * (1.0 - 0.18 * smoothstep(0.9, 0.99, N0.y) * (1.0 - hi));
  // regolith colour: warm grey on the highlands, slightly browner on the darker low ground (as the near terrain)
  vec3 tint = mix(vec3(1.03, 0.97, 0.88), vec3(1.05, 1.0, 0.93), hi) * mix(0.97, 1.03, n1);
  // steep walls stay fresh (downslope creep exposes immature soil): brighter than the gardened domes, in streaks
  // that run down the fall line (noise stretched along the downslope direction), as on the Apollo 17 massifs
  float steep = 1.0 - smoothstep(0.62, 0.93, N0.y);
  impact(N, alb, vWorld.xz / 685.0, mat2(0.8, -0.6, 0.6, 0.8), 0.55 + 0.4 * n1);
  impact(N, alb, vWorld.xz / 2327.0, mat2(1.0), 0.55 * (1.0 - 0.8 * steep));
  float ks = steep * (1.0 - smoothstep(0.18, 0.45, fw / 26.0));
  float streak = 0.5; // only on steep, near-enough walls
  if (ks > 0.0) {
    vec2 dn = N0.xz / max(length(N0.xz), 1e-4);
    vec2 q = vec2(dot(vWorld.xz, vec2(-dn.y, dn.x)) / 26.0, dot(vWorld.xz, dn) / 260.0);
    streak = vnoise(q) * 0.65 + vnoise(q * 2.7 + 4.1) * 0.35;
  }
  alb *= 1.0 + steep * 0.2 + 0.45 * (streak - 0.5) * ks;
  vec3 V = normalize(uCam - vWorld);
  // long, soft-edged self shadows, baked per (angle, radius) texel when the sun moves
  float rr = clamp((length(vWorld.xz) - uR0) / (uR1 - uR0), 0.0, 1.0);
  float sh = texture2D(uShadow, vec2(atan(vWorld.z, vWorld.x) / 6.2831853 + 0.5, (rr * (uShadowSize.y - 1.0) + 0.5) / uShadowSize.y)).r;
  vec3 col = alb * tint * uSunColor * lunarLambert(N, uSunDir, V) * sh;
  // fill as on the near terrain: earthshine from Earth's direction and bounce from the sunlit plains (no omni floor)
  col += alb * tint * uEarthColor * lunarLambert(N, uEarthDir, V);
  vec2 lh = uSunDir.xz / max(length(uSunDir.xz), 1e-4), nh = N.xz / max(length(N.xz), 1e-4);
  float vf = (0.16 + 0.5 * (1.0 - N.y)) * (0.65 - 0.35 * dot(nh, lh) * min(length(N.xz) * 4.0, 1.0));
  // the bounce keeps a floor at a grazing sun: sunlit ground still lights the slopes facing away from the sun, so they
  // read as very dark terrain with form, not holes in the sky
  col += alb * tint * uSunColor * (0.13 * (0.11 + max(uSunDir.y, 0.0)) * vf);
  col += vec3(0.0058, 0.0056, 0.0052) * (0.3 + 0.7 * N.y); // neutral floor (was blue: the shaded slopes went navy)
  gl_FragColor = vec4(col, 1.0);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}
`;

export class Massifs {
  readonly mesh: THREE.Mesh;
  readonly uniforms: Record<string, THREE.IUniform>;
  private readonly shadow = new THREE.WebGLRenderTarget(SA, SR, { format: THREE.RedFormat, type: THREE.UnsignedByteType, depthBuffer: false, stencilBuffer: false });
  private readonly bake: THREE.ShaderMaterial;
  private readonly quad: FullScreenQuad;
  private readonly baked = new THREE.Vector3(0, -2, 0);
  private bakeAge = 0;

  constructor(data: TerrainData) {
    // mean height along the map border so the apron meets the edge of the simulated ground
    const n = data.n, h = data.h; let edge = 0, k = 0;
    for (let i = 0; i < n; i += 4) { edge += h[i]! + h[(n - 1) * n + i]! + h[i * n]! + h[i * n + n - 1]!; k += 4; }
    edge /= Math.max(1, k);
    // map height, clamped to the square border (outside the map: the nearest border point)
    const half = data.half, sp = data.spacing;
    const mapH = (x: number, z: number): number => {
      const fx = Math.min(n - 1.001, Math.max(0, (x + half) / sp)), fz = Math.min(n - 1.001, Math.max(0, (z + half) / sp));
      const ix = Math.floor(fx), iz = Math.floor(fz), u = fx - ix, v = fz - iz, o = iz * n + ix;
      return (h[o]! * (1 - u) + h[o + 1]! * u) * (1 - v) + (h[o + n]! * (1 - u) + h[o + n + 1]! * u) * v;
    };
    const nA = makeNoise(data.seed * 7 + 11), nB = makeNoise(data.seed * 13 + 5);
    const H = new Float32Array(NA * NR);
    for (let j = 0; j < NR; j++) {
      const r = R0 + ((R1 - R0) * j) / (NR - 1);
      // apron at the map edge, then ranges rising with distance: layered bands at ~2.4, ~3.6, ~5.5 km
      const rise = smooth(1500, 2600, r);
      for (let i = 0; i < NA; i++) {
        const a = (i / NA) * Math.PI * 2 - Math.PI;
        const x = Math.cos(a) * r, z = Math.sin(a) * r;
        // broad domes (fbm), a few ridged crests, and crater-wall arcs
        let f = 0, amp = 1, fr = 1 / 1400;
        for (let o = 0; o < 5; o++) { f += amp * nA(x * fr + 31.7, z * fr - 12.3); amp *= 0.5; fr *= 2.1; }
        // rounded crests (parabolic, not a sharp |noise| crease): highland massifs are old, soil-mantled domes
        const rb = nB(x / 900, z / 900) * 2 - 1, ridge = 1 - rb * rb;
        const bands = 0.55 + 0.45 * Math.sin(r / 1150 + nA(3 * Math.cos(a), 3 * Math.sin(a)) * 4);
        // Warp the ridge lines in world space to break up the concentric
        // bands. Both the mesh and the shadow map use these heights.
        const wx = x + 210 * (nB(x / 430, z / 430) - 0.5);
        const wz = z + 210 * (nA(x / 390, z / 390) - 0.5);
        const sb = 2 * nA(wx / 420, wz / 420) - 1, spur = 1 - sb * sb;
        const crest = 1 - Math.abs(2 * nB(wz / 180, wx / 180) - 1);
        // massif envelope (~2.6 km): separate mountain blocks with low, flat-floored gaps between them, so the skyline
        // reads as a few big masses instead of an even wall of small peaks
        // The far ranges (>~4 km) use their own envelope, so a gap in the near band shows distant peaks behind it
        // instead of a long flat sector of skyline.
        const envNear = 0.3 + 0.85 * smooth(0.28, 0.72, nB(x / 2600 + 17.3, z / 2600 - 4.1));
        const envFar = 0.35 + 0.6 * smooth(0.3, 0.7, nA(x / 3100 - 8.6, z / 3100 + 21.9));
        // only where the near envelope is in a gap (envNear < ~0.6), so the rest of the ring keeps its height and cost
        const gap = 1 - smooth(0.4, 0.75, envNear);
        const env = envNear + Math.max(0, envFar - envNear) * gap * smooth(3200, 5600, r);
        const height = rise * env * (160 + 820 * smooth(2000, 7000, r)) * (0.24 * f + 0.33 * ridge * ridge + 0.21 * bands + 0.12 * spur * spur + 0.012 * crest);
        // apron: continues the map surface across its square border (no step, so no straight seam), then eases to
        // the mean edge height over ~450 m with low rolling swells. Inside the map it sits a few metres under the
        // terrain (deeper further in, so craters do not let it poke through) and only shows where no terrain is drawn.
        const d = Math.max(Math.abs(x), Math.abs(z)) - half;
        const out = smooth(0, 450, d);
        const swell = 4 * (nA(x / 300 + 5.1, z / 300 - 2.7) - 0.5) + 1.2 * (nB(x / 90, z / 90) - 0.5);
        H[j * NA + i] = mapH(x, z) * (1 - out) + edge * out + swell * smooth(60, 500, d) + height * smooth(-50, 250, d) + Math.min(0, 2.5 + 0.04 * d) - (1 - smooth(0, 120, d));
      }
    }
    // geometry: polar grid; the rows under the map stay hidden by the terrain's depth
    const pos = new Float32Array(NA * NR * 3);
    for (let j = 0; j < NR; j++) {
      const r = R0 + ((R1 - R0) * j) / (NR - 1);
      for (let i = 0; i < NA; i++) {
        const a = (i / NA) * Math.PI * 2 - Math.PI, o = 3 * (j * NA + i);
        pos[o] = Math.cos(a) * r; pos[o + 1] = H[j * NA + i]!; pos[o + 2] = Math.sin(a) * r;
      }
    }
    const idx: number[] = [];
    for (let j = 0; j < NR - 1; j++) for (let i = 0; i < NA; i++) {
      const i1 = (i + 1) % NA, a = j * NA + i, b = j * NA + i1, c = (j + 1) * NA + i, d = (j + 1) * NA + i1;
      idx.push(a, b, c, b, d, c); // counter-clockwise seen from above
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    geo.setIndex(idx);
    geo.computeVertexNormals();
    const tex = new THREE.DataTexture(H, NA, NR, THREE.RedFormat, THREE.FloatType);
    tex.wrapS = THREE.RepeatWrapping; tex.wrapT = THREE.ClampToEdgeWrapping;
    tex.minFilter = THREE.LinearFilter; tex.magFilter = THREE.LinearFilter; tex.needsUpdate = true; // linear float needs OES_texture_float_linear (desktop GPUs)
    this.uniforms = {
      uImpact: { value: impactRelief() }, uH: { value: tex }, uR0: { value: R0 }, uR1: { value: R1 }, uAlbedo: { value: 0.15 },
      uSunDir: { value: new THREE.Vector3(0, 1, 0) }, uSunColor: { value: new THREE.Color() },
      uEarthDir: { value: new THREE.Vector3(0, 0.2, -1) }, uEarthColor: { value: new THREE.Color(0.016, 0.02, 0.028) },
      uCam: { value: new THREE.Vector3() },
    };
    const st = this.shadow.texture;
    st.wrapS = THREE.RepeatWrapping; st.wrapT = THREE.ClampToEdgeWrapping; st.minFilter = THREE.LinearFilter; st.magFilter = THREE.LinearFilter; st.generateMipmaps = false;
    this.uniforms.uShadow = { value: st }; this.uniforms.uShadowSize = { value: new THREE.Vector2(SA, SR) };
    this.bake = new THREE.ShaderMaterial({
      uniforms: { uH: { value: tex }, uR0: { value: R0 }, uR1: { value: R1 }, uSunDir: { value: new THREE.Vector3(0, 1, 0) }, uSize: { value: new THREE.Vector2(SA, SR) } },
      vertexShader: 'void main() { gl_Position = vec4(position.xy, 0.0, 1.0); }', fragmentShader: BAKE_FRAG, depthTest: false, depthWrite: false,
    });
    this.quad = new FullScreenQuad(this.bake);
    this.mesh = new THREE.Mesh(geo, new THREE.ShaderMaterial({ uniforms: this.uniforms, vertexShader: VERT, fragmentShader: FRAG }));
    this.mesh.frustumCulled = false;
    this.mesh.renderOrder = 1; // after the terrain, so the map hides the inner apron cheaply
  }

  /** Re-bakes the ring's sun shadow once the sun has moved ~0.005 deg (at most every 4th frame under time warp). */
  updateShadow(renderer: THREE.WebGLRenderer, sun: THREE.Vector3): void {
    this.bakeAge++;
    if (this.baked.y > -2 && (this.bakeAge < 4 || this.baked.dot(sun) > 0.999999996 * this.baked.length() * sun.length())) return;
    this.baked.copy(sun); this.bakeAge = 0;
    (this.bake.uniforms.uSunDir!.value as THREE.Vector3).copy(sun);
    const prev = renderer.getRenderTarget();
    renderer.setRenderTarget(this.shadow);
    this.quad.render(renderer);
    renderer.setRenderTarget(prev);
  }
}
