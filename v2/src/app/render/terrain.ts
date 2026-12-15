// GPU terrain: CDLOD nodes (cdlod.ts) drawn as instances of one N x N grid; the vertex shader lifts each vertex from a
// 32-bit height texture (exact match with the physics heightfield) and morphs it toward the coarser grid near the
// edge of its LOD range. Shading is Lunar-Lambert (McEwen 1991) with the sun shadow map near the camera, a map-wide
// horizon mask for terrain shadows far away, procedural regolith detail up close and the rover's headlights.
import * as THREE from 'three';
import { impactRelief, RELIEF } from './relief.ts';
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
${RELIEF}
#include <common>
#include <packing>
#include <lights_pars_begin>
#include <shadowmap_pars_fragment>
#include <shadowmask_pars_fragment>
uniform sampler2D uNormal, uHorizon, uMature;
uniform float uHalf, uSpacing, uN;
uniform vec3 uCam, uSunDir, uSunColor, uEarthDir, uEarthColor;
uniform vec3 uFeet[6];
uniform float uAlbedo, uDetail, uShowLod, uHasHorizon;
uniform vec3 uBay, uBayColor; uniform float uBayPower;
uniform vec3 uHeadPos, uHeadDir; uniform float uHeadI;
uniform vec4 uPad; // x, z, radius, brightness
uniform vec4 uDock;
uniform sampler2D uGN, uGN2, uGH, uGH2; uniform float uGround;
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
// weight of a detail layer of f cycles per metre at a pixel footprint of fw metres: it fades out before it can alias
// (shimmer), and the layer is skipped entirely once its weight is zero
float band(float f, float fw) { return 1.0 - smoothstep(0.18, 0.45, f * fw); }
// sum of crater bends over the 3x3 neighbouring cells: (dN.x, dN.z, albedo delta)
vec2 mcHash(vec2 c) { return fract(sin(vec2(dot(c, vec2(127.1, 311.7)), dot(c, vec2(269.5, 183.3)))) * 43758.5453); }
vec3 microCraters(vec2 p, float cell, float rMax) {
  vec2 ci = floor(p / cell); vec3 acc = vec3(0.0);
  for (int j = -1; j <= 1; j++) for (int i = -1; i <= 1; i++) {
    vec2 c = ci + vec2(float(i), float(j)), h = mcHash(c);
    if (h.x < 0.35) continue;                                  // ~65 % of the cells hold a crater
    vec2 d = p - (c + 0.15 + 0.7 * h) * cell;
    float l2 = dot(d, d);
    if (l2 > 2.89 * rMax * rMax) continue;                     // beyond the largest possible crater: skip the rest
    float fr = fract(h.y * 7.31), r = rMax * (0.08 + 0.92 * fr * fr * fr);
    if (l2 > 2.89 * r * r) continue;
    float l = sqrt(l2);
    vec2 u = d / max(l, 1e-4);
    float s = l / r * (1.0 + 0.06 * sin(dot(u, vec2(5.0, 3.0)) + h.y * 6.28)); // not a perfect circle
    // radial slope of the profile, continuous: the bowl wall steepens outward, rounds over the rim crest (s ~ 1)
    // and the outer flank falls away to the plain by s = 1.6. Most small craters are degraded (shallow, soft);
    // a few are fresh: full depth and a bright ejecta ring.
    float fresh = step(0.78, fract(h.y * 5.13));
    float dep = mix(0.3 + 0.5 * fract(h.x * 3.7), 1.0, fresh);
    float sl = 0.9 * s * (1.0 - smoothstep(0.72, 1.02, s)) - 0.45 * smoothstep(0.98, 1.12, s) * (1.0 - smoothstep(1.12, 1.6, s));
    acc.xy -= u * sl * 0.55 * dep;
    acc.z += -0.06 * dep * (1.0 - smoothstep(0.2, 1.0, s)) + fresh * 0.14 * smoothstep(0.85, 1.0, s) * (1.0 - smoothstep(1.0, 1.6, s));
  }
  return acc;
}
// one-lookup crater for the mid-distance plain: centre jittered so the whole crater (1.6 r) stays in its own cell,
// so no 3x3 neighbour loop (it covers most of the screen). Same profile as microCraters.
vec3 midCrater(vec2 p, float cell) {
  vec2 ci = floor(p / cell), h = mcHash(ci + 41.9);
  if (h.x < 0.3) return vec3(0.0);
  float r = cell * (0.05 + 0.17 * pow(fract(h.y * 7.31), 2.0));
  vec2 d = p - (ci + 0.5 + 0.3 * (mcHash(ci + 9.7) - 0.5)) * cell;
  float l = length(d);
  if (l > 1.6 * r) return vec3(0.0);
  vec2 u = d / max(l, 1e-4);
  float s = l / r * (1.0 + 0.06 * sin(dot(u, vec2(5.0, 3.0)) + h.y * 6.28));
  float fresh = step(0.8, fract(h.y * 5.13)), dep = mix(0.35 + 0.5 * fract(h.x * 3.7), 1.0, fresh);
  float sl = 0.9 * s * (1.0 - smoothstep(0.72, 1.02, s)) - 0.45 * smoothstep(0.98, 1.12, s) * (1.0 - smoothstep(1.12, 1.6, s));
  return vec3(-u * sl * 0.55 * dep,
              -0.06 * dep * (1.0 - smoothstep(0.2, 1.0, s)) + fresh * 0.14 * smoothstep(0.85, 1.0, s) * (1.0 - smoothstep(1.0, 1.6, s)));
}
// regolith clasts below the pebble meshes' size: at most one per 12 cm cell, a 0.6-2 cm low dome kept inside its
// cell (one lookup, no neighbours), slightly brighter (anorthosite) or darker (impact glass) than the soil.
// (dN.x, dN.z, albedo delta)
vec3 grains(vec2 p) {
  vec2 ci = floor(p / 0.12), h = mcHash(ci + 71.3);
  if (h.x < 0.45) return vec3(0.0);
  float r = 0.12 * (0.05 + 0.12 * h.y * h.y);
  vec2 d = p - (ci + 0.3 + 0.4 * mcHash(ci + 13.1)) * 0.12;
  float s = length(d) / r;
  if (s >= 1.0) return vec3(0.0);
  vec2 g = d / max(length(d), 1e-4) * s * 0.7 * (1.0 - smoothstep(0.75, 1.0, s));
  float a = fract(h.y * 13.7) < 0.3 ? -0.22 : 0.06 + 0.14 * fract(h.x * 5.3);
  return vec3(g, a * (1.0 - smoothstep(0.6, 1.0, s)));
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
const mat2 ROT2 = mat2(0.8, -0.6, 0.6, 0.8);
// scanned regolith height (0..1) with the same two-map blend as the normals, explicit gradients (safe in branches)
// (only the map the mask uses is read where it has fully picked one)
float regH(vec2 w, float mask, vec2 gx, vec2 gy) {
  float a = 0.0, b = 0.0;
  if (mask < 1.0) a = textureGrad(uGH, w / 2.6, gx / 2.6, gy / 2.6).r;
  if (mask > 0.0) b = textureGrad(uGH2, ROT2 * w / 6.3 + 17.3, ROT2 * gx / 6.3, ROT2 * gy / 6.3).r;
  return mix(a, b, mask);
}
void main() {
  vec2 nuv = ((vWorld.xz + uHalf) / uSpacing + 0.5) / uN;
  // 16-bit normal (x, z) split over two bytes each: filtering is linear, so filtering the halves filters the value
  vec4 nt = texture2D(uNormal, nuv);
  vec2 nn = vec2(nt.r * 65280.0 + nt.g * 255.0, nt.b * 65280.0 + nt.a * 255.0) / 65535.0 * 2.0 - 1.0;
  vec3 N = normalize(vec3(nn.x, sqrt(max(0.0, 1.0 - dot(nn, nn))), nn.y));
  vec3 V = normalize(uCam - vWorld);
  float dist = length(uCam - vWorld);
  vec2 wdx = dFdx(vWorld.xz), wdy = dFdy(vWorld.xz);
  // At glancing angles the footprint stretches along the view. Keep detail
  // across the frame, with a bounded anisotropy to avoid crawling at distance.
  vec2 footprint = vec2(length(wdx), length(wdy));
  float major = max(footprint.x, footprint.y);
  float fw = max(major * 0.36, sqrt(footprint.x * footprint.y)) + 1e-5;
  float alb = uAlbedo;
  // large-scale albedo variation, streaky ejecta rays and a warm/cool tint so the surface is not one flat grey
  vec3 big = noised(vWorld.xz / 140.0), mid = noised(vWorld.xz / 23.0), rays = noised(vec2(vWorld.x + vWorld.z * 0.35, vWorld.z - vWorld.x * 0.2) / 55.0);
  alb *= 0.62 + 0.55 * big.x + 0.30 * (mid.x - 0.5) + 0.22 * (rays.x - 0.5);
  vec3 tint = mix(vec3(0.94, 0.96, 1.03), vec3(1.06, 1.02, 0.94), big.x);
  // soil maturity from the relief (CPU map): steep walls and crater rims expose fresh, less space-weathered regolith,
  // and ejecta haloes surround the rims. Only some regions are young, so freshness varies at a few hundred metres.
  float fresh = smoothstep(0.35, 0.75, noised(vWorld.xz / 260.0 + 5.3).x);
  alb *= 1.0 + (texture2D(uMature, nuv).r - 0.5) * (0.5 + 1.2 * fresh);
  // mid-range relief (visible out to the horizon): bends the normal so the sun rakes across small ridges and dips
  // three octaves on rotated, warped domains (a power-law spectrum, so no single bump size shows under a grazing sun)
  float w1 = band(0.13, fw), w2 = band(0.31, fw), w3 = band(0.7, fw);
  vec3 m1 = noised(vWorld.xz * 0.13 + 3.7), m2 = vec3(0.5, 0.0, 0.0), m3 = vec3(0.5, 0.0, 0.0);
  if (w2 > 0.0) m2 = noised(ROT2 * vWorld.xz * 0.31 + m1.x * 1.7 + 11.1);
  if (w3 > 0.0) m3 = noised(ROT2 * ROT2 * vWorld.xz * 0.7 + m2.x * 1.3 - 5.3);
  vec2 gm = m1.yz * 0.55 * w1 + m2.yz * 0.3 * w2 + m3.yz * 0.15 * w3;
  N = normalize(N + vec3(-gm.x, 0.0, -gm.y) * 0.3 * mix(1.0, 0.75, smoothstep(8.0, 60.0, dist)));
  alb *= 1.0 + 0.24 * (m1.x - 0.5) * w1 + 0.16 * (m2.x - 0.5) * w2 + 0.1 * (m3.x - 0.5) * w3;
  // Transition from the close-up scan to progressively larger impact fields. Explicit gradients, so a layer at zero
  // strength (near the camera) fetches nothing.
  if (uDetail > 0.5) impactG(N, alb, vWorld.xz / 36.0, wdx / 36.0, wdy / 36.0, ROT2, 0.43 * smoothstep(14.0, 42.0, dist), 0.0);
  impactG(N, alb, vWorld.xz / 103.0, wdx / 103.0, wdy / 103.0, ROT2, (0.35 + 0.64 * mid.x) * smoothstep(32.0, 105.0, dist), big.x);
  impactG(N, alb, vWorld.xz / 417.0, wdx / 417.0, wdy / 417.0, ROT2 * ROT2, (0.38 + 0.47 * fresh) * smoothstep(115.0, 350.0, dist), 1.0 - big.x);
  // mid-distance plain (40-350 m): the close-range layers have faded here, so the ground went soft and flat. A field
  // of 1-7 m wide craters (bowl shading + bright rims under the grazing sun) and metre-scale soil mottling keep it textured.
  // Footprint-banded like the other layers; albedo uses the isotropic footprint (it shimmers far less than normals).
  float md = smoothstep(30.0, 70.0, dist) * (1.0 - smoothstep(320.0, 450.0, dist));
  if (md > 0.0) {
    float fi = sqrt(footprint.x * footprint.y) + 1e-5;
    float cw = md * band(0.075, fw);
    if (cw > 0.0) {
      vec3 mc = midCrater(ROT2 * vWorld.xz + 57.1, 17.0) * cw;
      N = normalize(N + vec3(mc.x, 0.0, mc.y) * 0.9);
      alb *= 1.0 + mc.z * 1.6;
    }
    float mw = md * band(0.21, fi);
    alb *= 1.0 + 0.2 * (mid.x - 0.5) * md; // deepen the 23 m patches here (no extra lookup)
    if (mw > 0.0) {
      vec3 mo = noised(ROT2 * vWorld.xz * 0.21 + 7.7);
      N = normalize(N + vec3(-mo.y, 0.0, -mo.z) * 0.14 * md * band(0.21, fw));
      alb *= 1.0 + 0.2 * (mo.x - 0.5) * mw;
    }
  }
  // far plain (300 m to the massifs): the mid layers above have faded and the ground went to a smooth grey strip.
  // Seen at a grazing angle this band is only ~30 px tall, so the features must be big: a field of 7-30 m craters
  // (one lookup, 130 m cells; their sun-facing walls flare and the far walls drop into shadow under the low sun) and
  // 70 m soil patches. Only far pixels pay for it, and they are a thin strip of the frame.
  float fd = smoothstep(220.0, 380.0, dist);
  if (fd > 0.0) {
    float fi = sqrt(footprint.x * footprint.y) + 1e-5;
    float cw = fd * band(1.0 / 130.0, fw);
    if (cw > 0.0) {
      vec3 fc = midCrater(ROT2 * ROT2 * vWorld.xz - 23.7, 130.0) * cw;
      N = normalize(N + vec3(fc.x, 0.0, fc.y) * 2.0);
      alb *= 1.0 + fc.z * 2.5;
    }
    vec3 fo = noised(ROT2 * vWorld.xz / 70.0 + 2.9);
    N = normalize(N + vec3(-fo.y, 0.0, -fo.z) * 0.5 * fd * band(1.0 / 70.0, fw));
    alb *= 1.0 + 0.45 * (fo.x - 0.5) * fd * band(1.0 / 70.0, fi);
  }
  // wheel tracks, read here so the rut floor can be compacted (smoothed) below: the tyre crushes the clods and grains
  // flat, and that smooth band against the speckled plain is what makes a track read from a distance
  vec4 tk = vec4(0.0); vec2 tuv = vec2(0.0);
  if (uTrackRect.z > 0.0 && dist < 220.0) {
    tuv = vec2((vWorld.x - uTrackRect.x) / uTrackRect.z + 0.5, 0.5 - (vWorld.z - uTrackRect.y) / uTrackRect.z);
    if (tuv.x > 0.01 && tuv.y > 0.01 && tuv.x < 0.99 && tuv.y < 0.99) tk = texture2D(uTrack, tuv);
  }
  float smoothTk = 1.0 - 0.8 * tk.r;
  float microSh = 1.0;
  float b1 = band(1.7, fw) * (1.0 - smoothstep(70.0, 110.0, dist)); // footprint, plus a hard cost cap
  if (uDetail < 0.5 && b1 > 0.0) {
    vec3 grit = noised(vWorld.xz * 4.7);
    float weight = band(4.7, fw) * b1;
    N = normalize(N - vec3(grit.y, 0.0, grit.z) * 0.085 * weight);
    alb *= 1.0 + 0.35 * (grit.x - 0.5) * weight;
  }
  if (uDetail > 0.5 && b1 > 0.0) {
    float b2 = band(6.3, fw), b3 = band(19.0, fw);
    vec3 n1 = noised(vWorld.xz * 1.7);
    vec2 g = n1.yz * 0.10 * b1;
    float da = 0.16 * (n1.x - 0.5) * b1;
    if (b2 > 0.0) { vec3 n2 = noised(vWorld.xz * 6.3); g += n2.yz * 0.05 * b2; da += 0.12 * (n2.x - 0.5) * b2; }
    if (b3 > 0.0) { vec3 n3 = noised(vWorld.xz * 19.0); g += n3.yz * 0.012 * b3; da += 0.08 * (n3.x - 0.5) * b3; }
    N = normalize(N + vec3(-g.x, 0.0, -g.y));
    alb *= 1.0 + da;
    // small fresh craters (0.2-2.4 m, below the physics map's 6 m floor): bowl + raised rim as a normal bend,
    // bright ejecta on the rim and a darker floor. Two scales of jittered cells, power-law sizes (many small).
    float c1 = band(0.8, fw) * b1, c2 = band(2.8, fw) * b1;
    vec3 mc = microCraters(vWorld.xz, 4.0, 2.4) * c1;
    if (c2 > 0.0) mc += microCraters(vWorld.xz + 31.7, 1.4, 0.7) * 0.8 * c2;
    N = normalize(N + vec3(mc.x, 0.0, mc.y));
    alb *= 1.0 + mc.z;
    float gf = band(1.5, fw) * b1 * smoothTk;
    if (uGround > 0.5 && gf > 0.0) {
      vec3 Nm = N; // surface the micro-relief sits on (for the micro-shadow elevation)
      // scanned regolith: two maps at two scales, the second rotated and blended by a noise mask so tiling never reads
      vec2 p1 = vWorld.xz / 2.6, p2 = ROT2 * vWorld.xz / 6.3 + 17.3;
      float mask = smoothstep(0.35, 0.65, n1.x);
      vec3 t1 = textureGrad(uGN, p1, wdx / 2.6, wdy / 2.6).xyz * 2.0 - 1.0;
      vec3 t2 = mask > 0.0 ? textureGrad(uGN2, p2, ROT2 * wdx / 6.3, ROT2 * wdy / 6.3).xyz * 2.0 - 1.0 : vec3(0.0);
      vec2 d2 = mat2(0.8, 0.6, -0.6, 0.8) * t2.xy; // rotate the second map's slope back to world axes
      vec2 tg = mix(t1.xy, d2, mask) + t1.xy * 0.35 * mask;
      float hgt = regH(vWorld.xz, mask, wdx, wdy);
      N = normalize(N + vec3(tg.x, 0.0, tg.y) * 0.9 * gf);
      // cavities hold fine dark grains, crests catch light
      alb *= mix(1.0, 0.72 + 0.5 * hgt, gf);
      // clasts on the surface
      float cg = band(30.0, fw) * smoothTk;
      if (cg > 0.0) { vec3 gr = grains(vWorld.xz); N = normalize(N + vec3(gr.x, 0.0, gr.y) * cg); alb *= 1.0 + gr.z * cg; }
      // micro-shadows: march the regolith height toward the sun (horizon mapping). Under the grazing polar sun every
      // grain and ripple throws a shadow, which is most of what makes the ground read as rough at close range.
      float ms = band(9.0, fw) * smoothTk;
      float cI = dot(Nm, uSunDir); float sl = length(uSunDir.xz);
      if (uDetail > 1.5 && ms > 0.0 && cI > 0.0 && sl > 1e-3) {
        const float HS = 0.03; // m: relief of the scanned regolith [ASSUMED]
        vec2 dir = uSunDir.xz / sl;
        float tanE = cI / sqrt(max(1.0 - cI * cI, 1e-4)), h0 = hgt * HS, occ = 0.0;
        for (int i = 1; i <= 6; i++) {
          float t = 0.012 * float(i * i); // 1.2 cm .. 43 cm
          float hs = regH(vWorld.xz + dir * t, mask, wdx, wdy) * HS;
          occ = max(occ, (hs - h0 - tanE * t) / (0.002 + 0.03 * t));
          if (occ >= 1.0) break; // fully shadowed: the clamp below ignores the rest
        }
        microSh = 1.0 - ms * clamp(occ, 0.0, 1.0);
      }
    }
  }
  // landing pad and dock pad: compacted, lighter regolith
  float dp = length(vWorld.xz - uPad.xy);
  alb *= 1.0 + uPad.w * (1.0 - smoothstep(uPad.z - 2.0, uPad.z, dp));
  float dd = length(vWorld.xz - uDock.xy);
  alb *= 1.0 + uDock.w * (1.0 - smoothstep(uDock.z - 0.5, uDock.z, dd));
  // wheel tracks: compacted ruts (darker), chevron tread and raised berms, as albedo and a normal bend
  // plus the shadow the sun-side wall and berm throw across the rut under the low polar sun
  if (tk.r + tk.b > 0.002) {
    const float TD = 0.06; // m: trackH units to metres (rut ~3.3 cm deep, berm ~3.6 cm high) [ASSUMED]
    float e = uTrackRect.w, m = TD / (2.0 * e * uTrackRect.z);
    float hx = (trackH(tuv + vec2(e, 0.0)) - trackH(tuv - vec2(e, 0.0))) * m;
    float hz = -(trackH(tuv + vec2(0.0, e)) - trackH(tuv - vec2(0.0, e))) * m;
    vec3 Nt = N;
    N = normalize(N + vec3(-hx, 0.0, -hz));
    alb *= 1.0 - 0.3 * tk.r - 0.07 * tk.g + 0.04 * tk.b;
    float cI = dot(Nt, uSunDir), sl = length(uSunDir.xz);
    if (cI > 0.0 && sl > 1e-3 && dist < 90.0) {
      vec2 sd = vec2(uSunDir.x, -uSunDir.z) / (sl * uTrackRect.z); // world metres toward the sun, in track uv
      float tanE = cI / sqrt(max(1.0 - cI * cI, 1e-4)), h0 = trackH(tuv) * TD, occ = 0.0;
      for (int i = 1; i <= 3; i++) {
        float t = 0.07 * float(i * i); // 7, 28, 63 cm
        occ = max(occ, (trackH(tuv + sd * t) * TD - h0 - tanE * t) / (0.004 + 0.04 * t));
      }
      microSh *= 1.0 - 0.85 * clamp(occ, 0.0, 1.0) * (1.0 - smoothstep(50.0, 90.0, dist));
    }
  }
  float sh = 1.0;
  #ifdef USE_SHADOWMAP
  sh = getShadowMask();
  #endif
  float shMap = sh; // near shadow map only (rover, rocks), before the map-wide horizon mask
  if (uHasHorizon > 0.5) sh = min(sh, texture2D(uHorizon, (vWorld.xz + uHalf) / (2.0 * uHalf)).r);
  vec3 a3 = tint * alb;
  vec3 sunLit = a3 * uSunColor * lunarLambert(N, uSunDir, V) * microSh;
  vec3 col = sunLit * sh;
  // the rover's own cast shadow is only a few metres wide: its floor sees the sunlit regolith around it and the
  // rover's lit side panels, so it keeps a faint copy of the local sunlit shading (ripples, rocks, wheel ruts stay
  // readable). Local to the rover, so crater and horizon shadows elsewhere stay near-black. [ASSUMED] 12 % fill, fading out 10-30 m from the rover (low-sun shadows run long)
  vec2 dR = vWorld.xz - uBay.xz;
  col += sunLit * (0.12 * (1.0 - shMap) * (1.0 - smoothstep(10.0, 30.0, length(dR))));
  // shadow fill, no omni floor: earthshine from Earth's direction with the same photometry, plus light scattered by
  // the sunlit regolith around the point (radiance ~ albedo x E x sin(elevation)). A face sees more lit ground the
  // more it tilts, and regolith backscatters, so faces turned away from the sun (they see lit ground at low phase)
  // get the most. Shadows stay near-black but keep their shapes readable.
  col += a3 * uEarthColor * lunarLambert(N, uEarthDir, V);
  vec2 lh = uSunDir.xz / max(length(uSunDir.xz), 1e-4);
  vec2 nh = N.xz / max(length(N.xz), 1e-4);
  float vf = (0.16 + 0.5 * (1.0 - N.y)) * (0.65 - 0.35 * dot(nh, lh) * min(length(N.xz) * 4.0, 1.0));
  col += a3 * uSunColor * (0.13 * (0.03 + max(uSunDir.y, 0.0)) * vf);
  // crater bounce: a shadowed bowl looks across at its own sunlit far wall, which faces the low sun almost head-on
  // and is the brightest ground in view. Probe the horizon mask down-sun: the nearer the lit wall, the more of the
  // floor's sky it fills, so the shadow brightens toward the lit wall and stays darkest in the sun-side corner,
  // instead of one flat black blob. Faces tilted toward the lit wall catch the most. [ASSUMED] gains, look-tuned
  float hzSh = uHasHorizon > 0.5 ? texture2D(uHorizon, (vWorld.xz + uHalf) / (2.0 * uHalf)).r : 1.0; // terrain shadow only: the rover's own shadow keeps its fill above
  if (hzSh < 0.98 && uSunDir.y > 0.0) {
    vec2 hp = (vWorld.xz + uHalf) / (2.0 * uHalf), hs = -lh / (2.0 * uHalf);
    float lit = 0.40 * texture2D(uHorizon, hp + hs * 2.5).r + 0.30 * texture2D(uHorizon, hp + hs * 7.0).r
              + 0.20 * texture2D(uHorizon, hp + hs * 16.0).r + 0.10 * texture2D(uHorizon, hp + hs * 34.0).r;
    float face = clamp(0.55 - 1.6 * dot(N.xz, lh), 0.15, 1.6);
    col += a3 * uSunColor * (0.065 * lit * lit * face * (1.0 - hzSh));
  }
  // Match the under-deck point lamp on our custom terrain material.
  vec3 toBay = uBay - vWorld;
  float bayR2 = dot(toBay, toBay);
  if (bayR2 < 49.0) {
    float fade = 1.0 - pow(bayR2 / 49.0, 2.0);
    col += a3 * uBayColor * uBayPower * fade * fade *
      max(dot(N, toBay), 0.0) / (3.141593 * pow(max(bayR2, 0.01), 1.5));
  }
  if (uHeadI > 0.0) {
    vec3 Lh = uHeadPos - vWorld; float d2 = dot(Lh, Lh); Lh *= inversesqrt(d2);
    float cone = smoothstep(0.80, 0.93, dot(-Lh, uHeadDir));
    col += alb * uHeadI * cone * max(dot(N, Lh), 0.0) / (1.0 + d2 * 0.032);
  }
  // Local contact occlusion stays visible under the work lamps on every tier,
  // using the actual wheel bottoms so unloaded wheels fade off the ground.
  vec2 delta = vWorld.xz - uFeet[0].xz;
  if (dot(delta, delta) < 144.0) {
    float shade = 0.0;
    for (int i = 0; i < 6; ++i) {
      vec3 d = vWorld - uFeet[i];
      float contact = 1.0 - smoothstep(0.02, 0.7, dot(d, d));
      shade = max(shade, 0.86 * contact);
      #ifndef USE_SHADOWMAP
      vec2 trail = d.xz + lh * clamp(-dot(d.xz, lh), 0.0, 1.4);
      float wheelShade = (1.0 - smoothstep(0.03, 0.42, dot(trail, trail))) *
        (1.0 - smoothstep(0.1, 1.9, -dot(d.xz, lh))) * (1.0 - smoothstep(0.15, 0.6, abs(d.y)));
      shade = max(shade, 0.78 * wheelShade * smoothstep(0.0, 1.0, uSunColor.r));
      #endif
    }
    col *= 1.0 - shade;
  }
  if (uShowLod > 0.5) {
    float l = floor(vLod);
    vec3 lc = 0.5 + 0.5 * cos(6.2831 * (l * 0.17 + vec3(0.0, 0.33, 0.67)));
    col = mix(col, lc * 0.4, 0.45) + vec3(fract(vLod) * 0.15, 0.0, 0.0);
  }
  // linear radiance out: contrast and the toe belong to the tone map and grade, not to the surface
  col += vec3(0.002, 0.0045, 0.009) * (0.5 + 0.5 * N.y);
  gl_FragColor = vec4(clamp(col, vec3(0.0), vec3(3.0e4)), 1.0);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}
`;

export class TerrainRenderer {
  readonly mesh: THREE.Mesh<THREE.InstancedBufferGeometry, THREE.ShaderMaterial>;
  readonly selector: CdlodSelector;
  readonly uniforms: Record<string, THREE.IUniform>;
  readonly heightTex: THREE.DataTexture; readonly normalTex: THREE.DataTexture; readonly matureTex: THREE.DataTexture;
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
    this.normalTex = new THREE.DataTexture(normalMap(data) as Uint8Array<ArrayBuffer>, n, n, THREE.RGBAFormat, THREE.UnsignedByteType);
    this.normalTex.minFilter = THREE.LinearMipmapLinearFilter; this.normalTex.magFilter = THREE.LinearFilter;
    this.normalTex.generateMipmaps = true; this.normalTex.anisotropy = Math.min(8, maxAniso); this.normalTex.needsUpdate = true;
    const mm = maturityMap(data);
    this.matureTex = new THREE.DataTexture(mm.data as Uint8Array<ArrayBuffer>, mm.size, mm.size, THREE.RedFormat, THREE.UnsignedByteType);
    this.matureTex.minFilter = THREE.LinearMipmapLinearFilter; this.matureTex.magFilter = THREE.LinearFilter;
    this.matureTex.generateMipmaps = true; this.matureTex.anisotropy = Math.min(8, maxAniso); this.matureTex.needsUpdate = true;
    // the root covers the whole map; 5 levels below it gives ~80 m finest nodes on the 2.56 km map
    const levels = Math.max(1, Math.round(Math.log2((2 * data.half) / 80)));
    this.selector = new CdlodSelector({ half: data.half, levels, finestRange: 320, minY: data.minH - 1, maxY: data.maxH + 1, maxNodes: 2048 });
    const ranges = new Array<number>(MAX_LEVELS).fill(1e9);
    this.uniforms = THREE.UniformsUtils.merge([THREE.UniformsLib.lights, {
      uHeight: { value: null }, uNormal: { value: null }, uMature: { value: null }, uHorizon: { value: null },
      uHalf: { value: data.half }, uSpacing: { value: data.spacing }, uN: { value: n }, uGrid: { value: 32 }, uMorphStart: { value: MORPH_START },
      uCam: { value: new THREE.Vector3() }, uRanges: { value: ranges },
      uSunDir: { value: new THREE.Vector3(0, 1, 0) }, uSunColor: { value: new THREE.Color(1, 1, 1) },
      uEarthDir: { value: new THREE.Vector3(0, 0.2, -1).normalize() }, uEarthColor: { value: new THREE.Color(0.016, 0.02, 0.028) },
      uFeet: { value: new Float32Array(18) },
      uAlbedo: { value: 0.16 }, uDetail: { value: 1 }, uShowLod: { value: 0 }, uHasHorizon: { value: 0 },
      uBay: { value: new THREE.Vector3() }, uBayPower: { value: 0 }, uBayColor: { value: new THREE.Color(0x34d6ff) },
      uHeadPos: { value: new THREE.Vector3() }, uHeadDir: { value: new THREE.Vector3(1, 0, 0) }, uHeadI: { value: 0 },
      uPad: { value: new THREE.Vector4(0, 0, 0, 0) }, uTrack: { value: null }, uGN: { value: null }, uGN2: { value: null }, uGH: { value: null }, uGH2: { value: null }, uGround: { value: 0 }, uTrackRect: { value: new THREE.Vector4(0, 0, 0, 0) }, uDock: { value: new THREE.Vector4(0, 0, 0, 0) },
    }]);
    // merge() clones values: put the shared textures back by reference
    this.uniforms.uImpact = { value: impactRelief() };
    this.uniforms.uHeight!.value = this.heightTex; this.uniforms.uNormal!.value = this.normalTex; this.uniforms.uMature!.value = this.matureTex;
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
      const u = this.uniforms; u.uGN!.value = T.groundN; u.uGN2!.value = T.groundN2; u.uGH!.value = T.groundH; u.uGH2!.value = T.groundH2;
      const maps = [T.groundN, T.groundN2, T.groundH, T.groundH2];
      let left = maps.length;
      for (const t of maps) whenReady(t, () => { if (--left === 0) u.uGround!.value = 1; });
    }
  }

  /** Grid density and LOD ranges for a tier (rebuilds the shared grid when its density changes). */
  setTier(t: Tier): void {
    // 1: procedural and scanned close-up detail; 2 adds the regolith micro-shadow march (ultra and max only)
    this.uniforms.uDetail!.value = !t.detail ? 0 : t.name === 'max' || t.name === 'ultra' ? 2 : 1;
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

/**
 * Normal map (x and z of the unit normal) from central differences of the heightfield, 16 bits per component split
 * over two bytes (RGBA8: x hi, x lo, z hi, z lo). 8 bits alone band visibly under a grazing sun (one step tilts the
 * normal by ~0.45 deg, several % of cos i at 5 deg elevation); the split stays exact under linear filtering and mips.
 */
export function normalMap(d: TerrainData): Uint8Array {
  const n = d.n, h = d.h, out = new Uint8Array(n * n * 4), s2 = 2 * d.spacing;
  for (let j = 0; j < n; j++) {
    const jm = j > 0 ? j - 1 : 0, jp = j < n - 1 ? j + 1 : n - 1;
    for (let i = 0; i < n; i++) {
      const im = i > 0 ? i - 1 : 0, ip = i < n - 1 ? i + 1 : n - 1;
      const gx = (h[j * n + ip]! - h[j * n + im]!) / s2, gz = (h[jp * n + i]! - h[jm * n + i]!) / s2;
      const m = 1 / Math.sqrt(gx * gx + 1 + gz * gz);
      const qx = Math.round((-gx * m * 0.5 + 0.5) * 65535), qz = Math.round((-gz * m * 0.5 + 0.5) * 65535);
      const o = 4 * (j * n + i);
      out[o] = qx >> 8; out[o + 1] = qx & 255; out[o + 2] = qz >> 8; out[o + 3] = qz & 255;
    }
  }
  return out;
}

/**
 * Soil maturity at half the height-grid resolution (R8, 0.5 = mature regolith): steep slopes and crests (crater rims)
 * are brighter because downslope creep keeps exposing fresh soil, and a blurred copy of the rim signal makes the
 * ejecta halo around each crater. Box filters come from summed-area tables, so the cost is a few passes over the map.
 */
export function maturityMap(d: TerrainData): { data: Uint8Array; size: number } {
  const n = d.n, h = d.h, m = (n + 1) >> 1;
  // summed-area table: S[(j + 1) W + i + 1] = sum of src over [0, i] x [0, j]
  const sat = (src: ArrayLike<number>, w: number): Float64Array => {
    const W = w + 1, S = new Float64Array(W * W);
    for (let j = 0; j < w; j++) {
      let row = 0; const o = (j + 1) * W, p = j * W, q = j * w;
      for (let i = 0; i < w; i++) { row += src[q + i]!; S[o + i + 1] = S[p + i + 1]! + row; }
    }
    return S;
  };
  const box = (S: Float64Array, w: number, i: number, j: number, r: number): number => {
    const W = w + 1;
    const i0 = i > r ? i - r : 0, i1 = (i + r < w - 1 ? i + r : w - 1) + 1, j0 = j > r ? j - r : 0, j1 = (j + r < w - 1 ? j + r : w - 1) + 1;
    return (S[j1 * W + i1]! - S[j0 * W + i1]! - S[j1 * W + i0]! + S[j0 * W + i0]!) / ((i1 - i0) * (j1 - j0));
  };
  const clamp01 = (x: number): number => (x < 0 ? 0 : x > 1 ? 1 : x);
  // everything on the half-resolution grid (2x2 means): a quarter of the memory traffic for the box filters
  const hh = new Float32Array(m * m);
  for (let y = 0; y < m; y++) for (let x = 0; x < m; x++) {
    const i = Math.min(n - 1, 2 * x), j = Math.min(n - 1, 2 * y), i1 = Math.min(n - 1, i + 1), j1 = Math.min(n - 1, j + 1);
    hh[y * m + x] = 0.25 * (h[j * n + i]! + h[j * n + i1]! + h[j1 * n + i]! + h[j1 * n + i1]!);
  }
  const Sh = sat(hh, m);
  // crest signal at two scales (small craters ~6-20 m, larger ones ~30-100 m)
  const rim = new Float32Array(m * m), slope = new Float32Array(m * m), s2 = 4 * d.spacing;
  for (let y = 0; y < m; y++) for (let x = 0; x < m; x++) {
    const b1 = box(Sh, m, x, y, 1), b2 = box(Sh, m, x, y, 4), b3 = box(Sh, m, x, y, 12);
    rim[y * m + x] = Math.min(1, clamp01((b1 - b2) / 0.35) * 0.7 + clamp01((b2 - b3) / 1.4) * 0.7);
    const xp = Math.min(m - 1, x + 1), xm = Math.max(0, x - 1), yp = Math.min(m - 1, y + 1), ym = Math.max(0, y - 1);
    const gx = (hh[y * m + xp]! - hh[y * m + xm]!) / s2, gz = (hh[yp * m + x]! - hh[ym * m + x]!) / s2;
    slope[y * m + x] = Math.sqrt(gx * gx + gz * gz);
  }
  const Sr = sat(rim, m);
  const out = new Uint8Array(m * m);
  for (let y = 0; y < m; y++) for (let x = 0; x < m; x++) {
    const k = y * m + x, t = clamp01((slope[k]! - 0.12) / 0.38);
    const v = 0.5 + 0.2 * t * t * (3 - 2 * t) + 0.28 * box(Sr, m, x, y, 4) + 0.08 * rim[k]!;
    out[k] = Math.round(clamp01(v) * 255);
  }
  return { data: out, size: m };
}
