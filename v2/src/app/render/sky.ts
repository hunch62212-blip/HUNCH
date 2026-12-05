// Black lunar sky: a fixed star field (one draw), the sun disc with a soft glare, and Earth low over the horizon at a
// polar site. Everything rides with the camera so it sits at infinity.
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
  g.fillStyle = '#1d4f91'; g.fillRect(0, 0, 256, 128);
  // deterministic blotches: continents and cloud bands
  let s = 12345;
  const rnd = (): number => ((s = (s * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff);
  g.fillStyle = '#5b7a3a';
  for (let i = 0; i < 40; i++) { g.beginPath(); g.ellipse(rnd() * 256, 20 + rnd() * 88, 6 + rnd() * 22, 4 + rnd() * 12, rnd() * 3, 0, 7); g.fill(); }
  g.fillStyle = 'rgba(255,255,255,0.75)';
  for (let i = 0; i < 70; i++) { g.beginPath(); g.ellipse(rnd() * 256, rnd() * 128, 8 + rnd() * 30, 1.5 + rnd() * 4, rnd() * 0.4, 0, 7); g.fill(); }
  g.fillStyle = '#f4f6f8'; g.fillRect(0, 0, 256, 9); g.fillRect(0, 119, 256, 9);
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

export class Sky {
  readonly root = new THREE.Group();
  private readonly sun: THREE.Sprite; private readonly glare: THREE.Sprite;
  readonly earthDir: THREE.Vector3;
  private readonly R = 4000;
  private readonly starMat: THREE.PointsMaterial;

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
    this.starMat = new THREE.PointsMaterial({ size: 1.5, sizeAttenuation: false, vertexColors: true, depthWrite: false, toneMapped: false, transparent: true, blending: THREE.AdditiveBlending });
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
    const earth = new THREE.Mesh(new THREE.SphereGeometry(this.R * 0.017, 48, 24), new THREE.MeshLambertMaterial({ map: earthTexture(), emissive: 0x000000, depthWrite: false }));
    earth.renderOrder = -1; // sky layer: the far massifs draw over it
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
    this.glare.visible = false; // an aureole is an atmosphere cue
    // HDR sun core (well above the bloom threshold) and stars that fade as the eye adapts to daylight
    const sm = this.sun.material as THREE.SpriteMaterial;
    sm.opacity = Math.max(0.05, frac); sm.color.setScalar(1 + 24 * frac);
    // a camera exposed for sunlit regolith cannot record stars: they show only once the sun is down
    this.starMat.opacity = frac > 0.005 ? 0 : 1;
    (this.glare.material as THREE.SpriteMaterial).opacity = 0.6 * frac;
  }
}
