// Black lunar sky: a fixed star field (one draw), the hard sun disc, and Earth low over the horizon at a polar site,
// lit from the sun's direction so it shows its true phase. Everything rides with the camera beyond the far massifs
// (which end at 8.2 km), so ridges occlude the sky by depth.
import * as THREE from 'three';
import { EARTHV } from '../../params/env.ts';

function glowTexture(inner: string, outer: string): THREE.Texture | null {
  if (typeof document === 'undefined') return null;
  const c = document.createElement('canvas'); c.width = c.height = 128;
  const g = c.getContext('2d')!;
  const grd = g.createRadialGradient(64, 64, 0, 64, 64, 64);
  // no atmosphere: a hard disc with a thin limb falloff, no aureole (bloom and the lens make the only glare)
  grd.addColorStop(0, inner); grd.addColorStop(0.08, inner); grd.addColorStop(0.1, outer); grd.addColorStop(0.13, 'rgba(0,0,0,0)'); grd.addColorStop(1, 'rgba(0,0,0,0)');
  g.fillStyle = grd; g.fillRect(0, 0, 128, 128);
  return new THREE.CanvasTexture(c);
}

function earthTexture(): THREE.Texture | null {
  if (typeof document === 'undefined') return null;
  const c = document.createElement('canvas'); c.width = 256; c.height = 128;
  const g = c.getContext('2d')!;
  g.fillStyle = '#0d2c5e'; g.fillRect(0, 0, 256, 128); // open ocean is dark (albedo ~0.06); clouds carry the brightness
  // deterministic blotches: continents and cloud bands
  let s = 12345;
  const rnd = (): number => ((s = (s * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff);
  g.fillStyle = '#66683f'; // land from orbit: muted olive and tan
  for (let i = 0; i < 40; i++) { g.beginPath(); g.ellipse(rnd() * 256, 20 + rnd() * 88, 6 + rnd() * 22, 4 + rnd() * 12, rnd() * 3, 0, 7); g.fill(); }
  g.fillStyle = 'rgba(255,255,255,0.75)';
  for (let i = 0; i < 70; i++) { g.beginPath(); g.ellipse(rnd() * 256, rnd() * 128, 8 + rnd() * 30, 1.5 + rnd() * 4, rnd() * 0.4, 0, 7); g.fill(); }
  g.fillStyle = '#f4f6f8'; g.fillRect(0, 0, 256, 9); g.fillRect(0, 119, 256, 9);
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

// Earth: Lambert day side lit by the sun (constant irradiance: Earth is in sunlight whatever the local horizon
// does), a narrow twilight band at the terminator, black night side (it hides the stars behind it) and a thin
// Rayleigh-blue limb on the lit side. Radiance in the terrain's units (albedo x E, sun E = 3.2).
const EARTH_VERT = /* glsl */ `
varying vec3 vN; varying vec3 vV; varying vec2 vUv;
void main() {
  vec4 w = modelMatrix * vec4(position, 1.0);
  vN = normalize(mat3(modelMatrix) * normal); vV = normalize(cameraPosition - w.xyz); vUv = uv;
  gl_Position = projectionMatrix * viewMatrix * w;
}
`;
const EARTH_FRAG = /* glsl */ `
uniform sampler2D uMap; uniform vec3 uSun; uniform float uE, uHasMap;
varying vec3 vN; varying vec3 vV; varying vec2 vUv;
void main() {
  vec3 N = normalize(vN), V = normalize(vV);
  float c = dot(N, uSun);
  vec3 alb = uHasMap > 0.5 ? texture2D(uMap, vUv).rgb : vec3(0.3);
  vec3 col = alb * max(c, 0.0) + vec3(0.016, 0.007, 0.003) * smoothstep(-0.05, 0.0, c) * smoothstep(0.06, 0.0, c);
  float limb = pow(1.0 - max(dot(N, V), 0.0), 3.0);
  col += vec3(0.12, 0.24, 0.6) * limb * smoothstep(-0.15, 0.35, c);
  gl_FragColor = vec4(col * uE, 1.0);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}
`;

export class Sky {
  readonly root = new THREE.Group();
  private readonly sun: THREE.Sprite; private readonly glare: THREE.Sprite;
  readonly earthDir: THREE.Vector3;
  private readonly R = 10000;
  private readonly starMat: THREE.ShaderMaterial;
  private readonly earthU: Record<string, THREE.IUniform>;

  constructor() {
    // stars: fixed seed. A power-law brightness spread (few bright, many faint, like a magnitude count), a colour
    // spread from blue-white to orange, and a denser, fainter Milky Way band tilted across the sky.
    const NS = 5000, NM = 9000, N = NS + NM, pos = new Float32Array(N * 3), col = new Float32Array(N * 3);
    let s = 987654;
    const rnd = (): number => ((s = (s * 1664525 + 1013904223) >>> 0) / 4294967296);
    const gal = new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(1.05, 0.4, 0.3));
    const v = new THREE.Vector3();
    for (let i = 0; i < N; i++) {
      if (i < NS) { const u = rnd() * 2 - 1, a = rnd() * Math.PI * 2, r = Math.sqrt(1 - u * u); v.set(r * Math.cos(a), u, r * Math.sin(a)); }
      else { const a = rnd() * Math.PI * 2, w = (rnd() + rnd() + rnd() - 1.5) * 0.16 * (1 + 0.6 * Math.sin(a * 2.0)); v.set(Math.cos(a), w, Math.sin(a)).normalize().applyMatrix4(gal); }
      v.multiplyScalar(this.R * 0.95); pos[3 * i] = v.x; pos[3 * i + 1] = v.y; pos[3 * i + 2] = v.z;
      const b = i < NS ? 0.05 + Math.pow(rnd(), 9) * 1.2 : 0.04 + Math.pow(rnd(), 5) * 0.3, t = rnd();
      const warm = t > 0.85 ? 1 : 0, cool = t < 0.35 ? 1 : 0;
      col[3 * i] = b * (warm ? 1.05 : cool ? 0.78 : 0.92); col[3 * i + 1] = b * (warm ? 0.82 : 0.9); col[3 * i + 2] = b * (warm ? 0.6 : cool ? 1.1 : 0.85);
    }
    const sg = new THREE.BufferGeometry();
    sg.setAttribute('position', new THREE.BufferAttribute(pos, 3)); sg.setAttribute('color', new THREE.BufferAttribute(col, 3));
    // per-star size from brightness: bright stars get a larger round core with a soft edge (a point-spread), faint
    // ones stay at ~1.6 px, so the field reads at 1080p instead of a uniform dust of 1.5 px squares
    const sizes = new Float32Array(N);
    for (let i = 0; i < N; i++) { const b = Math.max(col[3 * i]!, col[3 * i + 1]!, col[3 * i + 2]!); sizes[i] = 1.6 + 4.2 * Math.sqrt(Math.min(1, b)); }
    sg.setAttribute('size', new THREE.BufferAttribute(sizes, 1));
    this.starMat = new THREE.ShaderMaterial({
      uniforms: { opacity: { value: 1 } },
      vertexShader: /* glsl */ `
        attribute float size; varying vec3 vC;
        void main() { vC = color; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); gl_PointSize = size; }`,
      fragmentShader: /* glsl */ `
        uniform float opacity; varying vec3 vC;
        void main() {
          float r = length(gl_PointCoord - 0.5) * 2.0;
          float a = exp(-r * r * 3.5) * (1.0 - smoothstep(0.85, 1.0, r));
          gl_FragColor = vec4(vC * a * 2.2 * opacity, 1.0);
        }`,
      vertexColors: true, depthWrite: false, toneMapped: false, transparent: true, blending: THREE.AdditiveBlending,
    });
    const stars = new THREE.Points(sg, this.starMat);
    stars.frustumCulled = false; stars.renderOrder = -2;
    this.root.add(stars);
    const glow = glowTexture('rgba(255,255,250,1)', 'rgba(255,240,215,0.25)');
    this.sun = new THREE.Sprite(new THREE.SpriteMaterial({ map: glow, color: 0xffffff, depthWrite: false, blending: THREE.AdditiveBlending, toneMapped: false, fog: false }));
    this.sun.scale.setScalar(this.R * 0.11);
    this.glare = new THREE.Sprite(new THREE.SpriteMaterial({ map: glow, color: 0x665c4c, depthWrite: false, blending: THREE.AdditiveBlending, toneMapped: false, opacity: 0.6 }));
    this.glare.scale.setScalar(this.R * 0.7);
    this.sun.renderOrder = this.glare.renderOrder = -1;
    this.root.add(this.glare, this.sun);
    // Earth: fixed in the sky (azimuth, elevation from params), lit from the sun direction
    this.earthDir = new THREE.Vector3(Math.sin(EARTHV.az) * Math.cos(EARTHV.el), Math.sin(EARTHV.el), -Math.cos(EARTHV.az) * Math.cos(EARTHV.el)).normalize();
    // true size: 12 742 km at 384 400 km is 1.90 deg across, so radius = distance x tan(0.95 deg)
    const map = earthTexture();
    this.earthU = { uMap: { value: map }, uHasMap: { value: map ? 1 : 0 }, uSun: { value: new THREE.Vector3(0, 1, 0) }, uE: { value: 3.2 } };
    // transparent only for the draw order: after the additive stars, so its night side covers them; the massifs and
    // terrain (opaque, drawn first) still hide it by depth
    const earth = new THREE.Mesh(new THREE.SphereGeometry(this.R * 0.95 * Math.tan(0.95 * Math.PI / 180), 64, 32),
      new THREE.ShaderMaterial({ uniforms: this.earthU, vertexShader: EARTH_VERT, fragmentShader: EARTH_FRAG, transparent: true, depthWrite: false }));
    earth.renderOrder = -1;
    earth.frustumCulled = false;
    earth.position.copy(this.earthDir).multiplyScalar(this.R * 0.95);
    earth.rotation.z = 0.4;
    this.root.add(earth);
    this.root.traverse((o) => { o.castShadow = false; o.receiveShadow = false; });
  }

  update(camPos: THREE.Vector3, sx: number, sy: number, sz: number, frac: number): void {
    this.root.position.copy(camPos);
    this.sun.position.set(sx, sy, sz).multiplyScalar(this.R * 0.9);
    this.glare.position.copy(this.sun.position);
    this.sun.visible = frac > 0.001 || sy > -0.02;
    (this.earthU.uSun!.value as THREE.Vector3).set(sx, sy, sz).normalize();
    this.glare.visible = false; // an aureole is an atmosphere cue
    // HDR sun core (well above the bloom threshold) and stars that fade as the eye adapts to daylight
    const sm = this.sun.material as THREE.SpriteMaterial;
    sm.opacity = Math.max(0.05, frac); sm.color.setScalar(1 + 24 * frac);
    // A separate sky exposure preserves the brightest stars in the cinematic view.
    this.starMat.uniforms.opacity!.value = 1 - 0.82 * THREE.MathUtils.smoothstep(frac, 0, 0.5);
    (this.glare.material as THREE.SpriteMaterial).opacity = 0.6 * frac;
  }
}
