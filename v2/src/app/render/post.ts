// HDR post chain. The scene renders linear and unclamped into a half-float multisampled target, with depth. Then:
// ground-truth AO (GTAO, normals rebuilt from depth because the CDLOD terrain displaces its vertices in the shader),
// HDR bloom (only the sun, lamps and hot glints pass the threshold), and one grade pass that does everything else:
// AO multiply, exposure, AgX tone curve, a punchy filmic contrast, split tone (cool shadows, warm light), lens effects
// for the sun in frame (starburst, ghosts, halo, occlusion tested against depth), slight chromatic fringe at the edges,
// vignette and film grain. No fog or haze: the Moon has no air, so all the "atmosphere" is in the lens.
import * as THREE from 'three';
import { GTAOPass } from 'three/addons/postprocessing/GTAOPass.js';
import { UnrealBloomPass } from 'three/addons/postprocessing/UnrealBloomPass.js';
import { FullScreenQuad } from 'three/addons/postprocessing/Pass.js';
import type { Tier } from './quality.ts';

const GRADE_VERT = /* glsl */ `
varying vec2 vUv;
void main() { vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }
`;

const GRADE_FRAG = /* glsl */ `
#include <common>
#include <tonemapping_pars_fragment>
uniform sampler2D tDiffuse, tDepth, tAO;
uniform float uExposure, uTime, uAO, uAspect, uFlare, uGrain, uVignette, uCA, uSharpen;
uniform vec3 uSun; // xy = sun in uv, z = 1 when in front of the camera
uniform vec2 uTexel;
varying vec2 vUv;

float hash(vec2 p) { vec3 p3 = fract(vec3(p.xyx) * 0.1031); p3 += dot(p3, p3.yzx + 33.33); return fract((p3.x + p3.y) * p3.z); }
vec3 toSRGB(vec3 c) { return mix(c * 12.92, 1.055 * pow(c, vec3(1.0 / 2.4)) - 0.055, step(0.0031308, c)); }

// how much of the sun disc is unblocked: depth samples around its centre (far plane = sky)
float sunVisible() {
  if (uSun.z < 0.5) return 0.0;
  float v = 0.0;
  for (int i = 0; i < 12; i++) {
    float a = float(i) * 2.39996, r = 0.004 + 0.0025 * float(i);
    vec2 p = uSun.xy + vec2(cos(a) * r / uAspect, sin(a) * r);
    if (p.x < 0.0 || p.x > 1.0 || p.y < 0.0 || p.y > 1.0) { v += 0.5; continue; }
    v += step(1.0, texture2D(tDepth, p).x); // only the far plane (sky) counts; massifs at 10 km no longer leak
  }
  return v / 12.0;
}

vec3 lens(vec2 uv, float vis) {
  if (vis <= 0.0) return vec3(0.0);
  vec2 d = uv - uSun.xy; d.x *= uAspect;
  float r = length(d), a = r < 1e-4 ? 0.0 : atan(d.y, d.x);
  // starburst: six-blade aperture diffraction spikes plus fine streaks
  float spikes = pow(abs(cos(a * 3.0)), 220.0) + 0.5 * pow(abs(cos(a * 3.0 + 0.52)), 400.0);
  float fine = pow(abs(sin(a * 37.0 + 1.3)), 60.0) * 0.25;
  vec3 col = vec3(1.0, 0.95, 0.88) * (spikes + fine) * exp(-r * 5.5) * 1.6;
  // ghosts along the line through the screen centre
  vec2 axis = vec2(0.5) - uSun.xy;
  for (int i = 0; i < 6; i++) {
    float k = 0.35 + float(i) * 0.33 - (i > 2 ? 1.25 : 0.0);
    vec2 gp = uSun.xy + axis * 2.0 * k;
    vec2 gd = uv - gp; gd.x *= uAspect;
    float size = 0.025 + 0.018 * float(i % 3);
    float disc = smoothstep(size, size * 0.65, length(gd));
    vec3 tint = 0.5 + 0.5 * cos(6.2831 * (float(i) * 0.23 + vec3(0.0, 0.33, 0.67)));
    col += tint * disc * 0.05;
  }
  // halo ring
  float halo = smoothstep(0.03, 0.0, abs(r - 0.32)) * 0.05;
  col += vec3(0.55, 0.7, 1.0) * halo;
  return col * vis;
}

void main() {
  vec2 uv = vUv;
  vec2 c = uv - 0.5; float e2 = dot(c, c);
  // slight lateral chromatic fringe toward the corners
  vec2 off = c * e2 * uCA;
  vec3 hdr = vec3(texture2D(tDiffuse, uv - off).r, texture2D(tDiffuse, uv).g, texture2D(tDiffuse, uv + off).b);
  // a NaN or Inf pixel (a degenerate triangle, a half-float overflow in a grazing highlight) must never reach bloom
  // or the tone map: there it spreads into a hard-edged black box
  if (any(isnan(hdr)) || any(isinf(hdr))) hdr = vec3(0.0);
  hdr = clamp(hdr, 0.0, 6.0e4);
  // contrast-adaptive sharpening (AMD CAS style) on the HDR image: crisp regolith grain and hardware edges at any
  // resolution, weighted down where local contrast is already high so edges do not ring
  if (uSharpen > 0.0) {
    vec3 a = texture2D(tDiffuse, uv + vec2(0.0, uTexel.y)).rgb, b = texture2D(tDiffuse, uv - vec2(0.0, uTexel.y)).rgb;
    vec3 c2 = texture2D(tDiffuse, uv + vec2(uTexel.x, 0.0)).rgb, d = texture2D(tDiffuse, uv - vec2(uTexel.x, 0.0)).rgb;
    vec3 mn = min(hdr, min(min(a, b), min(c2, d))), mx = max(hdr, max(max(a, b), max(c2, d)));
    vec3 amp = sqrt(clamp(min(mn, 2.0 * max(mx, 1e-4) - mx) / max(mx, 1e-4), 0.0, 1.0));
    vec3 w = -amp * uSharpen * 0.2;
    vec3 sh = (hdr + w * (a + b + c2 + d)) / (1.0 + 4.0 * w);
    if (!(any(isnan(sh)) || any(isinf(sh)))) hdr = clamp(sh, mn, mx);
  }
  if (uAO > 0.0) {
    float ao = texture2D(tAO, uv).r;
    if (isnan(ao)) ao = 1.0;
    // ambient occlusion darkens the fill, not direct sun: fade it out on brightly lit pixels
    float lit = smoothstep(0.05, 0.5, dot(hdr, vec3(0.2126, 0.7152, 0.0722)));
    hdr *= mix(1.0, ao, uAO * (1.0 - 0.75 * lit));
  }
  float vis = sunVisible();
  hdr += lens(uv, vis) * uFlare;
  hdr *= uExposure;
  vec3 col = AgXToneMapping(hdr);
  // punchy filmic contrast around mid grey and a little saturation back (AgX is soft)
  col = clamp(col, 0.0, 1.0);
  float L = dot(col, vec3(0.2126, 0.7152, 0.0722));
  col = mix(vec3(L), col, 1.12);
  col = max(col, 0.0);
  vec3 s = col * col * (3.0 - 2.0 * col);
  col = mix(col, s, 0.20);
  // Luminance-weighted split tone keeps space black and the lamp cores white.
  float shadow = 1.0 - smoothstep(0.015, 0.22, L);
  col *= mix(vec3(1.035,1.0,0.96), vec3(0.68,1.02,1.42), shadow);
  L = dot(col, vec3(0.2126, 0.7152, 0.0722));
  // vignette (cinema lens falloff)
  col *= 1.0 - uVignette * smoothstep(0.12, 0.62, e2 * 1.6);
  vec3 o = toSRGB(clamp(col, 0.0, 1.0));
  // film grain, strongest in the mid tones, plus dither
  float g = hash(uv * 1733.0 + fract(uTime) * 91.0) - 0.5;
  o += g * uGrain * (0.4 + 0.6 * (1.0 - abs(L * 2.0 - 1.0))) + (hash(uv * 977.0 + uTime) - 0.5) / 255.0;
  gl_FragColor = vec4(o, 1.0);
}
`;

export class Post {
  readonly target: THREE.WebGLRenderTarget;
  private readonly gtao: GTAOPass;
  private readonly bloom: UnrealBloomPass;
  private readonly quad: FullScreenQuad;
  private readonly scene: THREE.Scene; private readonly camera: THREE.PerspectiveCamera;
  readonly grade: THREE.ShaderMaterial;
  private w = 1; private h = 1;
  private aoMode: 0 | 1 | 2 = 0; private bloomOn = false;
  exposure = 1;
  /** sun position in uv and whether it is in front */
  readonly sun = new THREE.Vector3();

  private readonly renderer: THREE.WebGLRenderer;

  constructor(renderer: THREE.WebGLRenderer, scene: THREE.Scene, camera: THREE.PerspectiveCamera, samples: number) {
    this.renderer = renderer;
    this.scene = scene; this.camera = camera;
    const depth = new THREE.DepthTexture(1, 1);
    depth.type = THREE.UnsignedIntType;
    this.target = new THREE.WebGLRenderTarget(1, 1, { type: THREE.HalfFloatType, samples, depthTexture: depth, depthBuffer: true, stencilBuffer: false });
    this.target.texture.minFilter = THREE.LinearFilter; this.target.texture.generateMipmaps = false;
    this.gtao = new GTAOPass(scene, camera, 1, 1);
    this.gtao.updateGtaoMaterial({ radius: 1.8, distanceExponent: 1.6, thickness: 2.0, scale: 1.25, samples: 16, distanceFallOff: 1.0, screenSpaceRadius: false });
    this.gtao.updatePdMaterial({ lumaPhi: 10, depthPhi: 2, normalPhi: 3, radius: 6, rings: 2, samples: 16 });
    this.gtao.setGBuffer(depth);
    this.gtao.output = GTAOPass.OUTPUT.Off;
    this.bloom = new UnrealBloomPass(new THREE.Vector2(256, 256), 0.32, 0.42, 2.2);
    // NaN/Inf guard at bloom's input: one bad texel blurred over five mips becomes a ~1000 px black rectangle
    const hp = this.bloom.materialHighPassFilter;
    hp.fragmentShader = hp.fragmentShader.replace('vec4 texel = texture2D( tDiffuse, vUv );',
      'vec4 texel = texture2D( tDiffuse, vUv ); if (any(isnan(texel.rgb)) || any(isinf(texel.rgb))) texel.rgb = vec3(0.0); texel.rgb = clamp(texel.rgb, 0.0, 64.0);');
    hp.needsUpdate = true;
    this.grade = new THREE.ShaderMaterial({
      uniforms: {
        tDiffuse: { value: this.target.texture }, tDepth: { value: depth }, tAO: { value: this.gtao.gtaoMap },
        uExposure: { value: 1 }, uTime: { value: 0 }, uAO: { value: 0 }, uAspect: { value: 1 }, uFlare: { value: 1 },
        uGrain: { value: 0.009 }, uVignette: { value: 0.23 }, uCA: { value: 0.001 }, uSharpen: { value: 0 },
        uSun: { value: this.sun }, uTexel: { value: new THREE.Vector2() },
      },
      vertexShader: GRADE_VERT, fragmentShader: GRADE_FRAG, depthTest: false, depthWrite: false, toneMapped: false, // own AgX call below
    });
    this.quad = new FullScreenQuad(this.grade);
  }

  setTier(t: Tier): void {
    this.aoMode = t.ao; this.bloomOn = t.bloom;
    this.grade.uniforms.uAO!.value = t.ao > 0 ? 0.9 : 0;
    this.grade.uniforms.uSharpen!.value = t.name === 'max' || t.name === 'ultra' ? 0.5 : t.name === 'high' ? 0.45 : 0;
    this.setSize(this.w, this.h);
  }

  /** Drawing-buffer size in pixels. */
  setSize(w: number, h: number): void {
    this.w = w; this.h = h;
    this.target.setSize(w, h);
    const k = this.aoMode === 2 ? 1 : 0.5;
    this.gtao.setSize(Math.max(1, Math.round(w * k)), Math.max(1, Math.round(h * k)));
    this.bloom.setSize(w, h);
    this.grade.uniforms.uAspect!.value = w / Math.max(1, h);
    (this.grade.uniforms.uTexel!.value as THREE.Vector2).set(1 / w, 1 / h);
  }

  render(timeS: number): void {
    const r = this.renderer;
    r.setRenderTarget(this.target);
    r.clear();
    r.render(this.scene, this.camera);
    if (this.aoMode > 0) this.gtao.render(r, this.target, this.target, 0, false);
    if (this.bloomOn) this.bloom.render(r, this.target, this.target, 0, false);
    const u = this.grade.uniforms;
    u.uExposure!.value = this.exposure; u.uTime!.value = timeS;
    r.setRenderTarget(null);
    this.quad.render(r);
  }

  dispose(): void {
    this.target.dispose(); this.gtao.gtaoMaterial.dispose(); this.gtao.dispose(); this.bloom.dispose(); this.grade.dispose(); this.quad.dispose();
  }
}
