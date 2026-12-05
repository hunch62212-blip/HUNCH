// Wheel dust in vacuum. With no air there is no billowing cloud: every grain flies a clean ballistic arc under lunar
// gravity and lands, so the spray is a crisp rooster tail that falls back fast. Particles live in a ring buffer of
// spawn states (position, velocity, time); the vertex shader integrates p0 + v t + g t^2 / 2, so the CPU only writes
// the few new particles per frame (partial buffer updates, no per-frame allocation).
import * as THREE from 'three';

const VERT = /* glsl */ `
attribute vec4 aP0; // xyz spawn, w spawn time
attribute vec4 aV;  // xyz velocity, w size (m)
uniform float uTime, uPx, uLife;
varying float vA; varying float vLit;
void main() {
  float t = uTime - aP0.w;
  vec3 p = aP0.xyz + aV.xyz * t + vec3(0.0, -0.81, 0.0) * t * t;
  vec4 mv = viewMatrix * vec4(p, 1.0);
  bool alive = t >= 0.0 && t < uLife && p.y > aP0.y - 0.35;
  vA = alive ? (1.0 - smoothstep(uLife * 0.6, uLife, t)) * smoothstep(0.0, 0.05, t) : 0.0;
  vLit = fract(aV.w * 97.0);
  gl_PointSize = alive ? min(max(1.0, aV.w * uPx / max(-mv.z, 0.5)), 64.0) : 0.0;
  gl_Position = alive ? projectionMatrix * mv : vec4(2.0, 2.0, 2.0, 1.0);
}
`;

const FRAG = /* glsl */ `
uniform vec3 uColor;
varying float vA; varying float vLit;
void main() {
  if (vA <= 0.0) discard;
  vec2 c = gl_PointCoord - 0.5; float d = dot(c, c);
  if (d > 0.25) discard;
  float a = vA * (1.0 - d * 4.0);
  gl_FragColor = vec4(uColor * (0.7 + 0.6 * vLit), a * 0.85);
}
`;

export class Dust {
  readonly points: THREE.Points;
  private readonly p0: THREE.BufferAttribute;
  private readonly v: THREE.BufferAttribute;
  readonly uniforms: Record<string, THREE.IUniform>;
  private cap: number;
  private head = 0; private seed = 12345; private carry = 0;
  private lo = Infinity; private hi = -1;

  constructor(capacity = 12000) {
    this.cap = capacity;
    const geo = new THREE.BufferGeometry();
    this.p0 = new THREE.BufferAttribute(new Float32Array(capacity * 4).fill(-1e6), 4);
    this.v = new THREE.BufferAttribute(new Float32Array(capacity * 4), 4);
    this.p0.setUsage(THREE.DynamicDrawUsage); this.v.setUsage(THREE.DynamicDrawUsage);
    geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(capacity * 3), 3));
    geo.setAttribute('aP0', this.p0); geo.setAttribute('aV', this.v);
    this.uniforms = { uTime: { value: 0 }, uPx: { value: 800 }, uLife: { value: 2.4 }, uColor: { value: new THREE.Color(0.5, 0.48, 0.45) } };
    this.points = new THREE.Points(geo, new THREE.ShaderMaterial({
      uniforms: this.uniforms, vertexShader: VERT, fragmentShader: FRAG, transparent: true, depthWrite: false,
    }));
    this.points.frustumCulled = false;
    this.points.renderOrder = 3;
  }

  /** Active particle budget from the tier (0 hides the system). */
  setBudget(n: number): void { this.cap = Math.min(n, this.p0.count); this.points.visible = n > 0; if (this.head >= this.cap) this.head = 0; }

  private rnd(): number { this.seed = (this.seed * 1664525 + 1013904223) >>> 0; return this.seed / 4294967296; }

  /** Emits from one wheel contact moving with velocity (vx, vz), slip 0..1. `dt` is wall seconds. */
  emit(t: number, x: number, y: number, z: number, vx: number, vz: number, slip: number, dt: number): void {
    if (this.cap <= 0) return;
    const sp = Math.hypot(vx, vz);
    if (sp < 0.05) return;
    const rate = Math.min(this.cap / 6, (sp * 260 + slip * 900) * (this.cap / 12000));
    this.carry += rate * dt;
    const n = Math.floor(this.carry); this.carry -= n;
    const ux = vx / sp, uz = vz / sp;
    const P = this.p0.array as Float32Array, V = this.v.array as Float32Array;
    for (let k = 0; k < n; k++) {
      const i = this.head; this.head = (this.head + 1) % this.cap;
      const back = 0.4 + 1.1 * this.rnd() * (0.4 + sp * 0.5 + slip * 2), side = (this.rnd() - 0.5) * 1.1, up = 0.6 + 1.8 * this.rnd() * (0.5 + sp * 0.35 + slip);
      P[4 * i] = x + (this.rnd() - 0.5) * 0.4; P[4 * i + 1] = y + 0.05; P[4 * i + 2] = z + (this.rnd() - 0.5) * 0.4; P[4 * i + 3] = t - this.rnd() * dt;
      V[4 * i] = -ux * back + uz * side + vx * 0.3; V[4 * i + 1] = up; V[4 * i + 2] = -uz * back - ux * side + vz * 0.3;
      V[4 * i + 3] = 0.012 + 0.03 * this.rnd() ** 2;
      if (i < this.lo) this.lo = i; if (i > this.hi) this.hi = i;
    }
  }

  /** Uploads what changed and advances the clock. `px` is the drawing-buffer height over 2 tan(fov/2). */
  update(t: number, px: number, sunFrac: number): void {
    this.uniforms.uTime!.value = t; this.uniforms.uPx!.value = px;
    (this.uniforms.uColor!.value as THREE.Color).setRGB(0.04 + 0.55 * sunFrac, 0.04 + 0.53 * sunFrac, 0.045 + 0.5 * sunFrac);
    if (this.hi >= this.lo) {
      for (const a of [this.p0, this.v]) { a.clearUpdateRanges(); a.addUpdateRange(this.lo * 4, (this.hi - this.lo + 1) * 4); a.needsUpdate = true; }
      this.lo = Infinity; this.hi = -1;
    }
  }
}
