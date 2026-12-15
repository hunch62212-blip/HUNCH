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
uniform sampler2D tDepth;
uniform vec3 uSun; // xy = sun in uv, z = 1 when in front of the camera
uniform float uAspect;
varying vec2 vUv;
varying float vSunVis;
// how much of the sun disc is unblocked: depth samples around its centre (far plane = sky). The same for every pixel,
// so it runs per vertex (3 vertices) instead of per pixel (2 million).
float sunVisible() {
  if (uSun.z < 0.5) return 0.0;
  // a sun well outside the frame throws no ghosts or halo (and the grade skips the lens work for every pixel)
  vec2 out2 = max(max(-uSun.xy, uSun.xy - 1.0), 0.0);
  float edge = 1.0 - smoothstep(0.0, 0.08, max(out2.x, out2.y));
  if (edge <= 0.0) return 0.0;
  float v = 0.0;
  for (int i = 0; i < 12; i++) {
    float a = float(i) * 2.39996, r = 0.004 + 0.0025 * float(i);
    vec2 p = uSun.xy + vec2(cos(a) * r / uAspect, sin(a) * r);
    if (p.x < 0.0 || p.x > 1.0 || p.y < 0.0 || p.y > 1.0) { v += 0.5; continue; }
    v += step(1.0, textureLod(tDepth, p, 0.0).x); // only the far plane (sky) counts; massifs at 10 km no longer leak
  }
  return v / 12.0 * edge;
}
void main() { vUv = uv; vSunVis = sunVisible(); gl_Position = vec4(position.xy, 0.0, 1.0); }
`;

const GRADE_FRAG = /* glsl */ `
#include <common>
#include <tonemapping_pars_fragment>
uniform sampler2D tDiffuse, tDepth, tAO, tBloom;
uniform float uExposure, uTime, uAO, uAspect, uFlare, uGrain, uVignette, uCA, uSharpen, uBloom, uNear, uFar;
uniform vec3 uSun; // xy = sun in uv, z = 1 when in front of the camera
uniform vec2 uTexel, uAOTexel;
varying vec2 vUv;
varying float vSunVis;

float hash(vec2 p) { vec3 p3 = fract(vec3(p.xyx) * 0.1031); p3 += dot(p3, p3.yzx + 33.33); return fract((p3.x + p3.y) * p3.z); }
vec3 toSRGB(vec3 c) { return mix(c * 12.92, 1.055 * pow(c, vec3(1.0 / 2.4)) - 0.055, step(0.0031308, c)); }

float viewZ(float d) { return uNear * uFar / (uFar - d * (uFar - uNear)); }

// AO is computed at half resolution; a joint bilateral upsample (the four nearest AO texels, weighted by how close
// their depth is to this pixel's) keeps it from bleeding across silhouettes (rover legs against far ground)
float aoUp(vec2 uv) {
  if (uAOTexel.x <= 0.0) return texture2D(tAO, uv).r;
  vec2 st = uv / uAOTexel - 0.5, f = fract(st), b = (floor(st) + 0.5) * uAOTexel;
  float z = viewZ(texture2D(tDepth, uv).x);
  float sum = 0.0, wsum = 0.0;
  for (int i = 0; i < 4; i++) {
    vec2 o = vec2(float(i & 1), float(i >> 1));
    vec2 t = b + o * uAOTexel;
    float w = (o.x > 0.5 ? f.x : 1.0 - f.x) * (o.y > 0.5 ? f.y : 1.0 - f.y) + 1e-3;
    float dz = abs(viewZ(texture2D(tDepth, t).x) - z) / z;
    w *= 1.0 / (1e-3 + dz * dz * 400.0 + dz);
    float a = texture2D(tAO, t).r;
    if (isnan(a)) a = 1.0;
    sum += a * w; wsum += w;
  }
  return sum / wsum;
}

vec3 lens(vec2 uv, float vis) {
  if (vis <= 0.0) return vec3(0.0);
  vec2 d = uv - uSun.xy; d.x *= uAspect;
  float r = length(d), a = r < 1e-4 ? 0.0 : atan(d.y, d.x);
  // starburst: six-blade aperture diffraction spikes plus fine streaks
  float spikes = pow(abs(cos(a * 3.0)), 220.0) + 0.5 * pow(abs(cos(a * 3.0 + 0.52)), 400.0);
  float fine = pow(abs(sin(a * 37.0 + 1.3)), 60.0) * 0.25;
  // diffraction spikes come from the sun's own image in the aperture: once the disc leaves the frame there is nothing
  // to diffract, so the starburst fades to zero at the frame edge (the halo keeps its softer edge fade)
  vec2 in2 = min(uSun.xy, 1.0 - uSun.xy);
  float inside = smoothstep(0.0, 0.05, min(in2.x, in2.y));
  vec3 col = vec3(1.0, 0.95, 0.88) * (spikes + fine) * exp(-r * 5.5) * 1.6 * inside;
  // ghosts along the line through the screen centre. They are internal reflections of the sun's own image, so like the
  // starburst they need the disc in frame: a sun just past the edge otherwise threw faint tinted discs onto the ground
  vec2 axis = vec2(0.5) - uSun.xy;
  if (inside > 0.0)
  for (int i = 0; i < 6; i++) {
    float k = 0.35 + float(i) * 0.33 - (i > 2 ? 1.25 : 0.0);
    vec2 gp = uSun.xy + axis * 2.0 * k;
    vec2 gd = uv - gp; gd.x *= uAspect;
    float size = 0.025 + 0.018 * float(i % 3);
    float disc = smoothstep(size, size * 0.65, length(gd));
    vec3 tint = 0.5 + 0.5 * cos(6.2831 * (float(i) * 0.23 + vec3(0.0, 0.33, 0.67)));
    col += tint * disc * 0.05 * inside;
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
    float ao = aoUp(uv);
    if (isnan(ao)) ao = 1.0;
    // ambient occlusion darkens the fill, not direct sun: fade it out on brightly lit pixels
    float lit = smoothstep(0.05, 0.5, dot(hdr, vec3(0.2126, 0.7152, 0.0722)));
    hdr *= mix(1.0, ao, uAO * (1.0 - 0.75 * lit));
  }
  // bloom was rendered from the HDR target; adding it here spares a full-screen blend back into the multisampled
  // target (which would reload and resolve all 4 samples a second time)
  if (uBloom > 0.0) {
    vec3 bl = texture2D(tBloom, uv).rgb;
    if (!(any(isnan(bl)) || any(isinf(bl)))) hdr += bl;
  }
  hdr += lens(uv, vSunVis) * uFlare;
  hdr *= uExposure;
  vec3 col = AgXToneMapping(hdr);
  // a little saturation back (AgX is soft), then a mid-tone lift: x + k x (1 - x) opens the regolith greys and
  // eases into white (slope stays > 0, no clipping); the toe term keeps near-black (space, shadow cores) untouched.
  // (A smoothstep S-curve here pulled every tone under 0.5 down, which made the mids muddy.)
  col = clamp(col, 0.0, 1.0);
  float L = dot(col, vec3(0.2126, 0.7152, 0.0722));
  col = mix(vec3(L), col, 1.12);
  col = max(col, 0.0);
  col += 0.32 * col * (1.0 - col) * smoothstep(0.004, 0.06, col);
  // Luminance-weighted split tone keeps space black and the lamp cores white. Lunar shadow fill is grey regolith
  // bounce (plus faint earthshine), so shadows stay near-neutral grey with only a hint of cool, not a blue cast.
  float shadow = 1.0 - smoothstep(0.015, 0.22, L);
  col *= mix(vec3(1.035,1.0,0.96), vec3(0.96,1.0,1.06), shadow);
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

const BLUR_X = new THREE.Vector2(1, 0), BLUR_Y = new THREE.Vector2(0, 1);

/** The UnrealBloomPass members renderBloom drives (public in the JS, partly untyped in the .d.ts). */
interface BloomInternals {
  highPassUniforms: Record<string, THREE.IUniform>; materialHighPassFilter: THREE.ShaderMaterial; threshold: number;
  fsQuad: FullScreenQuad; renderTargetBright: THREE.WebGLRenderTarget; nMips: number;
  separableBlurMaterials: THREE.ShaderMaterial[]; renderTargetsHorizontal: THREE.WebGLRenderTarget[]; renderTargetsVertical: THREE.WebGLRenderTarget[];
  compositeMaterial: THREE.ShaderMaterial; strength: number; radius: number; bloomTintColors: THREE.Vector3[];
}

export class Post {
  readonly target: THREE.WebGLRenderTarget;
  private readonly gtao: GTAOPass;
  private readonly bloom: UnrealBloomPass;
  private readonly quad: FullScreenQuad;
  private readonly scene: THREE.Scene; private readonly camera: THREE.PerspectiveCamera;
  readonly grade: THREE.ShaderMaterial;
  private w = 1; private h = 1;
  private aoMode: 0 | 1 | 2 = 0; private bloomOn = false;
  private readonly clear = new THREE.Color();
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
    this.bloom = new UnrealBloomPass(new THREE.Vector2(256, 256), 0.5, 0, 2.2);
    // NaN/Inf guard at bloom's input: one bad texel blurred over five mips becomes a ~1000 px black rectangle
    const hp = this.bloom.materialHighPassFilter;
    hp.fragmentShader = hp.fragmentShader.replace('vec4 texel = texture2D( tDiffuse, vUv );',
      'vec4 texel = texture2D( tDiffuse, vUv ); if (any(isnan(texel.rgb)) || any(isinf(texel.rgb))) texel.rgb = vec3(0.0); texel.rgb = clamp(texel.rgb, 0.0, 64.0);')
      // Only the energy above the threshold blooms, and that excess is soft-capped: a small lamp lens or sun glint
      // (luminance ~9) used to push all of itself through five mips and come out as a flat, squarish blob.
      .replace('gl_FragColor = mix( outputColor, texel, alpha );',
        // Divide by the brighter of luminance and half the peak channel: a saturated red lens (R 14, luminance ~3)
        // otherwise passed its whole red channel and smeared a wide halo over the tail-lamp bezel; white glows keep v.
        'float ex = max(v - luminosityThreshold, 0.0); float kn = ex / (1.0 + ex / 5.0);\n\t\t\tfloat pk = max(texel.r, max(texel.g, texel.b));\n\t\t\tgl_FragColor = mix( outputColor, vec4(texel.rgb * (kn / max(max(v, 0.5 * pk), 1e-4)), 1.0), alpha );');
    hp.needsUpdate = true;
    // Weight the tight mips: the wide 1/16 and 1/32 mips upsample into square halos around point sources.
    (this.bloom as unknown as { compositeMaterial: THREE.ShaderMaterial }).compositeMaterial.uniforms.bloomFactors!.value = [1.0, 0.6, 0.32, 0.14, 0.06];
    this.grade = new THREE.ShaderMaterial({
      uniforms: {
        tDiffuse: { value: this.target.texture }, tDepth: { value: depth }, tAO: { value: this.gtao.gtaoMap },
        uExposure: { value: 1 }, uTime: { value: 0 }, uAO: { value: 0 }, uAspect: { value: 1 }, uFlare: { value: 1 },
        uGrain: { value: 0.009 }, uVignette: { value: 0.23 }, uCA: { value: 0.001 }, uSharpen: { value: 0 },
        uSun: { value: this.sun }, uTexel: { value: new THREE.Vector2() }, uAOTexel: { value: new THREE.Vector2() },
        tBloom: { value: this.bloom.renderTargetsHorizontal[0]!.texture }, uBloom: { value: 0 },
        uNear: { value: camera.near }, uFar: { value: camera.far },
      },
      vertexShader: GRADE_VERT, fragmentShader: GRADE_FRAG, depthTest: false, depthWrite: false, toneMapped: false, // own AgX call below
    });
    this.quad = new FullScreenQuad(this.grade);
  }

  setTier(t: Tier): void {
    this.aoMode = t.ao; this.bloomOn = t.bloom;
    this.grade.uniforms.uBloom!.value = t.bloom ? 1 : 0;
    this.grade.uniforms.uAO!.value = t.ao > 0 ? 0.9 : 0;
    this.grade.uniforms.uSharpen!.value = t.name === 'max' || t.name === 'ultra' ? 0.5 : t.name === 'high' ? 0.45 : 0;
    this.setSize(this.w, this.h);
  }

  /** Drawing-buffer size in pixels. */
  setSize(w: number, h: number): void {
    this.w = w; this.h = h;
    this.target.setSize(w, h);
    const k = this.aoMode === 2 ? 1 : 0.5;
    const aw = Math.max(1, Math.round(w * k)), ah = Math.max(1, Math.round(h * k));
    this.gtao.setSize(aw, ah);
    (this.grade.uniforms.uAOTexel!.value as THREE.Vector2).set(k < 1 ? 1 / aw : 0, k < 1 ? 1 / ah : 0);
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
    if (this.bloomOn) this.renderBloom();
    const u = this.grade.uniforms;
    u.uNear!.value = this.camera.near; u.uFar!.value = this.camera.far;
    u.uExposure!.value = this.exposure; u.uTime!.value = timeS;
    r.setRenderTarget(null);
    this.quad.render(r);
  }

  /** UnrealBloomPass without its last step (the additive blend into the input): the grade pass adds the result. */
  private renderBloom(): void {
    const r = this.renderer, b = this.bloom as unknown as BloomInternals;
    const autoClear = r.autoClear; r.autoClear = false;
    r.getClearColor(this.clear); const clearA = r.getClearAlpha();
    r.setClearColor(0x000000, 0);
    b.highPassUniforms.tDiffuse!.value = this.target.texture;
    b.highPassUniforms.luminosityThreshold!.value = b.threshold;
    b.fsQuad.material = b.materialHighPassFilter;
    r.setRenderTarget(b.renderTargetBright); r.clear(); b.fsQuad.render(r);
    let input = b.renderTargetBright;
    for (let i = 0; i < b.nMips; i++) {
      const m = b.separableBlurMaterials[i]!;
      b.fsQuad.material = m;
      m.uniforms.colorTexture!.value = input.texture; m.uniforms.direction!.value = BLUR_X;
      r.setRenderTarget(b.renderTargetsHorizontal[i]!); r.clear(); b.fsQuad.render(r);
      m.uniforms.colorTexture!.value = b.renderTargetsHorizontal[i]!.texture; m.uniforms.direction!.value = BLUR_Y;
      r.setRenderTarget(b.renderTargetsVertical[i]!); r.clear(); b.fsQuad.render(r);
      input = b.renderTargetsVertical[i]!;
    }
    const c = b.compositeMaterial.uniforms;
    c.bloomStrength!.value = b.strength; c.bloomRadius!.value = b.radius; c.bloomTintColors!.value = b.bloomTintColors;
    b.fsQuad.material = b.compositeMaterial;
    r.setRenderTarget(b.renderTargetsHorizontal[0]!); r.clear(); b.fsQuad.render(r);
    r.setClearColor(this.clear, clearA); r.autoClear = autoClear;
  }

  dispose(): void {
    this.target.dispose(); this.gtao.gtaoMaterial.dispose(); this.gtao.dispose(); this.bloom.dispose(); this.grade.dispose(); this.quad.dispose();
  }
}
