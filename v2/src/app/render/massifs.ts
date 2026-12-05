// Far landscape beyond the simulated map: a ring of lunar massifs and crater walls from the map edge out to ~8 km,
// render only (no physics). Lunar highlands are old and rounded by micrometeorite gardening, so the shapes are broad
// domes with a few sharper ridges, layered in depth so a low sun throws each range in front of the next. The fragment
// shader marches toward the sun through the ring heights (a polar height texture) for long self-shadows on the
// slopes, which is what gives the far field depth on an airless world.
import * as THREE from 'three';
import type { TerrainData } from '../worker/protocol.ts';

const NA = 1024; // angular samples
const NR = 112; // radial samples
const R0 = 1100, R1 = 8200;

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

const FRAG = /* glsl */ `
#include <common>
uniform sampler2D uH;
uniform vec3 uSunDir, uSunColor, uEarthDir, uEarthColor, uCam;
uniform float uR0, uR1, uAlbedo;
varying vec3 vWorld; varying vec3 vN;
float hash12(vec2 p) { vec3 p3 = fract(vec3(p.xyx) * 0.1031); p3 += dot(p3, p3.yzx + 33.33); return fract((p3.x + p3.y) * p3.z); }
float vnoise(vec2 x) { vec2 i = floor(x), f = fract(x); vec2 u = f * f * (3.0 - 2.0 * f);
  return mix(mix(hash12(i), hash12(i + vec2(1, 0)), u.x), mix(hash12(i + vec2(0, 1)), hash12(i + vec2(1, 1)), u.x), u.y); }
float ringH(vec2 xz) {
  float r = length(xz);
  if (r < uR0 || r > uR1) return -1e5;
  float a = atan(xz.y, xz.x) / 6.2831853 + 0.5;
  return texture2D(uH, vec2(a, (r - uR0) / (uR1 - uR0))).r;
}
float lunarLambert(vec3 N, vec3 L, vec3 V) {
  float cosI = max(dot(N, L), 0.0), cosE = max(dot(N, V), 1e-3);
  float a = degrees(acos(clamp(dot(L, V), -1.0, 1.0)));
  float LL = clamp(1.0 - 0.019 * a + 2.42e-4 * a * a - 1.46e-6 * a * a * a, 0.0, 1.0);
  return (2.0 * LL * cosI / (cosI + cosE) + (1.0 - LL) * cosI) * (1.0 + 0.55 * exp(-a / 5.0) + 0.2 * exp(-a / 20.0));
}
void main() {
  vec3 N = normalize(vN);
  // broad albedo: highland anorthosite is bright, with darker slumped patches
  float n1 = vnoise(vWorld.xz / 380.0), n2 = vnoise(vWorld.xz / 90.0);
  vec3 g = vec3(vnoise(vWorld.xz / 41.0 + 3.1), 0.0, vnoise(vWorld.xz / 41.0 - 7.7)) - 0.5;
  N = normalize(N + g * 0.35);
  float alb = uAlbedo * (0.7 + 0.45 * n1 + 0.25 * (n2 - 0.5));
  vec3 V = normalize(uCam - vWorld);
  // march toward the sun through the ring for long, soft-edged self shadows
  float sh = 1.0;
  vec2 d2 = uSunDir.xz; float l2 = length(d2);
  if (uSunDir.y < 0.6 && l2 > 1e-3) {
    vec2 dir = d2 / l2; float slope = uSunDir.y / l2;
    float t = 14.0;
    for (int i = 0; i < 56; i++) {
      vec2 p = vWorld.xz + dir * t;
      float ry = vWorld.y + slope * t;
      float h = ringH(p);
      sh = min(sh, clamp((ry - h) / (t * 0.045) + 0.5, 0.0, 1.0));
      if (sh <= 0.0) break;
      t *= 1.1;
    }
  }
  vec3 col = alb * uSunColor * lunarLambert(N, uSunDir, V) * sh;
  col += alb * uEarthColor * (0.35 + 0.65 * max(dot(N, uEarthDir), 0.0));
  gl_FragColor = vec4(col, 1.0);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}
`;

export class Massifs {
  readonly mesh: THREE.Mesh;
  readonly uniforms: Record<string, THREE.IUniform>;

  constructor(data: TerrainData) {
    // mean height along the map border so the apron meets the edge of the simulated ground
    const n = data.n, h = data.h; let edge = 0, k = 0;
    for (let i = 0; i < n; i += 4) { edge += h[i]! + h[(n - 1) * n + i]! + h[i * n]! + h[i * n + n - 1]!; k += 4; }
    edge /= Math.max(1, k);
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
        const ridge = 1 - Math.abs(nB(x / 900, z / 900) * 2 - 1);
        const bands = 0.55 + 0.45 * Math.sin(r / 1150 + nA(a * 3, 1.7) * 4);
        const height = rise * (120 + 820 * smooth(2000, 7000, r)) * (0.35 * f + 0.38 * ridge * ridge + 0.27 * bands);
        H[j * NA + i] = edge - 25 * (1 - rise) + height;
      }
    }
    // geometry: polar grid, inner rows dip below the map so its corners hide the seam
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
      uH: { value: tex }, uR0: { value: R0 }, uR1: { value: R1 }, uAlbedo: { value: 0.15 },
      uSunDir: { value: new THREE.Vector3(0, 1, 0) }, uSunColor: { value: new THREE.Color() },
      uEarthDir: { value: new THREE.Vector3(0, 0.2, -1) }, uEarthColor: { value: new THREE.Color(0.02, 0.024, 0.032) },
      uCam: { value: new THREE.Vector3() },
    };
    this.mesh = new THREE.Mesh(geo, new THREE.ShaderMaterial({ uniforms: this.uniforms, vertexShader: VERT, fragmentShader: FRAG }));
    this.mesh.frustumCulled = false;
    this.mesh.renderOrder = 1; // after the terrain, so the map hides the inner apron cheaply
  }
}
