// Wheel dust in vacuum. With no air there is no billowing cloud: every grain flies a clean ballistic arc under lunar
// gravity and lands, so the spray is a crisp rooster tail that falls back fast. Particles live in a ring buffer of
// spawn states (position, velocity, time); the vertex shader integrates p0 + v t + g t^2 / 2, so the CPU only writes
// the few new particles per frame (partial buffer updates, no per-frame allocation).
import * as THREE from 'three';

const VERT = /* glsl */ `
#include <packing>
attribute vec4 aP0; // xyz spawn, w spawn time
attribute vec4 aV;  // xyz velocity, w size (m)
attribute float aH; // release height above the ground under the wheel (m)
uniform float uTime, uPx, uLife;
uniform sampler2D uShadow; uniform mat4 uShadowM; uniform float uHasShadow; uniform float uBias;
varying float vA; varying float vLit; varying float vSun;
void main() {
  float t = uTime - aP0.w;
  vec3 p = aP0.xyz + aV.xyz * t + vec3(0.0, -0.81, 0.0) * t * t;
  vec4 mv = viewMatrix * vec4(p, 1.0);
  bool alive = t >= 0.0 && t < uLife && p.y > aP0.y - aH - 0.04;
  vA = alive ? (1.0 - smoothstep(uLife * 0.6, uLife, t)) * smoothstep(0.0, 0.05, t) : 0.0;
  vLit = fract(aV.w * 97.0);
  // sun visibility from the sun's shadow map (the grain flies through the rover's and the rocks' shadows)
  vSun = 1.0;
  if (uHasShadow > 0.5 && alive) {
    vec4 sc = uShadowM * vec4(p, 1.0); sc.xyz /= sc.w;
    if (sc.x > 0.0 && sc.x < 1.0 && sc.y > 0.0 && sc.y < 1.0 && sc.z < 1.0)
      vSun = step(sc.z - uBias, unpackRGBAToDepth(texture2D(uShadow, sc.xy)));
  }
  gl_PointSize = alive ? min(max(1.5, aV.w * uPx / max(-mv.z, 0.5)), 64.0) : 0.0;
  gl_Position = alive ? projectionMatrix * mv : vec4(2.0, 2.0, 2.0, 1.0);
}
`;

const FRAG = /* glsl */ `
uniform vec3 uColor; uniform vec3 uAmb; uniform vec3 uSunV;
varying float vA; varying float vLit; varying float vSun;
void main() {
  if (vA <= 0.0) discard;
  vec2 c = gl_PointCoord - 0.5; float d = dot(c, c);
  if (d > 0.25) discard;
  // each grain is a little lit sphere: lambert from the sun's view-space direction, hard terminator (no air)
  vec3 n = vec3(c.x * 2.0, -c.y * 2.0, sqrt(max(0.0, 1.0 - d * 4.0)));
  float lam = max(dot(n, uSunV), 0.0) * 0.8 + 0.2 * max(uSunV.z, 0.0);
  vec3 col = uColor * (0.7 + 0.6 * vLit) * lam * vSun + uAmb;
  gl_FragColor = vec4(col, vA * (1.0 - smoothstep(0.12, 0.25, d)) * 0.9);
}
`;

const _dir = new THREE.Vector3();

export class Dust {
  readonly points: THREE.Points;
  private readonly p0: THREE.BufferAttribute;
  private readonly v: THREE.BufferAttribute;
  private readonly h: THREE.BufferAttribute;
  readonly uniforms: Record<string, THREE.IUniform>;
  private cap: number;
  private head = 0; private seed = 12345; private carry = 0;
  private lo = Infinity; private hi = -1;

  constructor(capacity = 12000) {
    this.cap = capacity;
    const geo = new THREE.BufferGeometry();
    this.p0 = new THREE.BufferAttribute(new Float32Array(capacity * 4).fill(-1e6), 4);
    this.v = new THREE.BufferAttribute(new Float32Array(capacity * 4), 4);
    this.h = new THREE.BufferAttribute(new Float32Array(capacity), 1);
    this.p0.setUsage(THREE.DynamicDrawUsage); this.v.setUsage(THREE.DynamicDrawUsage); this.h.setUsage(THREE.DynamicDrawUsage);
    geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(capacity * 3), 3));
    geo.setAttribute('aP0', this.p0); geo.setAttribute('aV', this.v); geo.setAttribute('aH', this.h);
    this.uniforms = {
      uTime: { value: 0 }, uPx: { value: 800 }, uLife: { value: 2.4 }, uColor: { value: new THREE.Color(0.5, 0.48, 0.45) },
      uAmb: { value: new THREE.Color(0.02, 0.02, 0.022) }, uSunV: { value: new THREE.Vector3(0, 0, 1) },
      uShadow: { value: null }, uShadowM: { value: new THREE.Matrix4() }, uHasShadow: { value: 0 }, uBias: { value: 0.001 },
    };
    this.points = new THREE.Points(geo, new THREE.ShaderMaterial({
      uniforms: this.uniforms, vertexShader: VERT, fragmentShader: FRAG, transparent: true, depthWrite: false,
    }));
    this.points.frustumCulled = false;
    this.points.renderOrder = 3;
    // the sun is found once in the scene (the brightest directional light); its shadow map and direction are read
    // every frame just before the draw, after the shadow pass has run
    this.points.onBeforeRender = (_r, scene, camera) => {
      if (!this.sun || this.sun.parent === null) {
        this.sun = null;
        scene.traverse((o) => { const l = o as THREE.DirectionalLight; if (l.isDirectionalLight && (!this.sun || l.intensity > this.sun.intensity)) this.sun = l; });
      }
      const u = this.uniforms, l = this.sun;
      if (!l) return;
      _dir.subVectors(l.position, l.target.position).normalize().transformDirection(camera.matrixWorldInverse);
      (u.uSunV!.value as THREE.Vector3).copy(_dir);
      const map = l.castShadow ? l.shadow.map : null;
      u.uHasShadow!.value = map ? 1 : 0;
      u.uShadow!.value = map ? map.texture : null;
      if (map) {
        (u.uShadowM!.value as THREE.Matrix4).copy(l.shadow.matrix);
        const c = l.shadow.camera; u.uBias!.value = 0.25 / Math.max(1, c.far - c.near); // 25 cm along the light
      }
    };
  }
  private sun: THREE.DirectionalLight | null = null;

  /** Active particle budget from the tier (0 hides the system). */
  setBudget(n: number): void { this.cap = Math.min(n, this.p0.count); this.points.visible = n > 0; if (this.head >= this.cap) this.head = 0; }

  private rnd(): number { this.seed = (this.seed * 1664525 + 1013904223) >>> 0; return this.seed / 4294967296; }

  /** Emits from one wheel contact moving with velocity (vx, vz), slip 0..1, wheel radius r. `dt` is wall seconds.
   *  Most grains ride the tread and leave its trailing quarter on the rim tangent (ground frame: hub velocity plus the
   *  rim's own spin, so they rise up and back relative to the rover and fall straight down in vacuum); the rest is a
   *  low skid spray at the contact patch. */
  emit(t: number, x: number, y: number, z: number, vx: number, vz: number, slip: number, dt: number, r = 0.5): void {
    if (this.cap <= 0) return;
    const sp = Math.hypot(vx, vz);
    if (sp < 0.05) return;
    const rate = Math.min(this.cap / 6, (sp * 420 + slip * 900) * (this.cap / 12000));
    this.carry += rate * dt;
    const n = Math.floor(this.carry); this.carry -= n;
    const ux = vx / sp, uz = vz / sp;
    const P = this.p0.array as Float32Array, V = this.v.array as Float32Array, H = this.h.array as Float32Array;
    const rim = sp * (1 + 1.5 * slip); // tread surface speed relative to the hub
    for (let k = 0; k < n; k++) {
      const i = this.head; this.head = (this.head + 1) % this.cap;
      const age = (k + this.rnd()) * dt / n;
      const coarse = this.rnd() ** 2, offset = (this.rnd() - 0.5) * 0.39;
      let fwd: number, up: number, side: number, rel: number, hgt: number;
      if (this.rnd() < 0.7) {
        // flung off the tread at angle th behind the contact; lugs add a 0.9..1.8 kick, coarse clasts leave slower
        const th = 0.3 + 1.5 * this.rnd() ** 1.5, c = Math.cos(th), s = Math.sin(th);
        const fl = rim * (0.9 + 0.9 * this.rnd()) * (1 - 0.4 * coarse);
        fwd = sp - fl * c; up = fl * s + 0.1; side = fl * (this.rnd() - 0.5) * 0.5;
        rel = -r * s; hgt = r * (1 - c);
      } else {
        const kick = (0.22 + 0.45 * Math.min(sp, 2) + 1.2 * slip) * (1 - 0.5 * coarse);
        fwd = -kick * (0.55 + this.rnd()); side = kick * (this.rnd() - 0.5) * 0.95;
        up = Math.min(1.85, 0.18 + kick * (0.35 + this.rnd()));
        rel = 0; hgt = 0.05;
      }
      P[4 * i] = x - vx * age + ux * rel + uz * offset; P[4 * i + 1] = y + hgt;
      P[4 * i + 2] = z - vz * age + uz * rel - ux * offset; P[4 * i + 3] = t - age;
      V[4 * i] = ux * fwd + uz * side; V[4 * i + 1] = up; V[4 * i + 2] = uz * fwd - ux * side;
      V[4 * i + 3] = 0.014 + 0.032 * coarse;
      H[i] = hgt;
      if (i < this.lo) this.lo = i; if (i > this.hi) this.hi = i;
    }
  }

  /** Uploads what changed and advances the clock. `px` is the drawing-buffer height over 2 tan(fov/2). */
  update(t: number, px: number, sunFrac: number): void {
    this.uniforms.uTime!.value = t; this.uniforms.uPx!.value = px;
    // lit grains: regolith albedo x E, plus the fine fraction's strong backscatter so a sunlit spray reads over the soil; the shadowed side only sees earthshine and the ground's bounce
    (this.uniforms.uColor!.value as THREE.Color).setRGB(0.85 * sunFrac, 0.82 * sunFrac, 0.78 * sunFrac);
    (this.uniforms.uAmb!.value as THREE.Color).setRGB(0.018 + 0.03 * sunFrac, 0.018 + 0.029 * sunFrac, 0.021 + 0.027 * sunFrac);
    if (this.hi >= this.lo) {
      for (const a of [this.p0, this.v]) { a.clearUpdateRanges(); a.addUpdateRange(this.lo * 4, (this.hi - this.lo + 1) * 4); a.needsUpdate = true; }
      this.h.clearUpdateRanges(); this.h.addUpdateRange(this.lo, this.hi - this.lo + 1); this.h.needsUpdate = true;
      this.lo = Infinity; this.hi = -1;
    }
  }
}
