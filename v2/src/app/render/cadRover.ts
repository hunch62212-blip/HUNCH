// The rover as the team's CAD: AEGIS_VEX_1_1 (cad/fusion/vex) triangulated by 90_export.py and packed by
// scripts/cad-to-model.ts into public/models/aegis_vex.{json,bin}, already at full scale (x K) in metres. Each moving
// part was re-origined on its own pivot, so posing is one transform per part from the frame:
//   rocker  - rotates about the rocker pivot P by the change in angle P -> front wheel;
//   bogie   - sits on the frame's bogie pivot and rotates by the change in angle B -> rear wheel;
//   ties    - follow the rocker ears (x, y), the differential bar seesaws between them;
//   wheels  - one template per side, at each wheel centre, spinning;
//   carriage - drops by the lift travel.
// Materials are PBR with an object-space dust layer (regolith settles on up-facing surfaces, edges stay worn).
import * as THREE from 'three';
import { G } from '../../params/vehicle.ts';
import { F, CARGO_STRIDE } from '../worker/frame.ts';

const K = 8.16, MM = K / 1000;
const P = { x: 0, y: 183.8 * MM };                       // rocker pivot
const B0 = { x: -120 * MM, y: 116.4 * MM };              // bogie pivot at rest
const WF0 = { x: 240 * MM, y: 65 * MM }, WR0 = { x: -240 * MM, y: 65 * MM };
const D = { x: -50 * MM, y: 578 * MM };                  // differential axle
const EAR = -50 * MM;                                     // rocker ear, x offset from P
const TIE_Z = 284.5 * MM;
const CAD_PLATE_Y = 3.918; // measured from aegis_vex.json (carriage plate underside, m)
const ROCK0 = Math.atan2(WF0.y - P.y, WF0.x - P.x), BOG0 = Math.atan2(WR0.y - B0.y, WR0.x - B0.x);

type Entry = { mat: string; vtx: number; pos: number; nrm: number; idx: number; count: number; u32: boolean; min: number[]; ext: number[] };
type Manifest = { K: number; groups: Record<string, Entry[]> };

/** Object-space dust and wear: regolith on up-facing faces, broken up by a value noise, rougher where dusty. */
function dusty(m: THREE.MeshStandardMaterial, amount: number): THREE.MeshStandardMaterial {
  m.onBeforeCompile = (sh) => {
    sh.uniforms.uDust = { value: amount };
    sh.vertexShader = sh.vertexShader
      .replace('#include <common>', '#include <common>\nvarying vec3 vOP; varying vec3 vON;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nvOP = position; vON = objectNormal;');
    sh.fragmentShader = sh.fragmentShader
      .replace('#include <common>', `#include <common>
varying vec3 vOP; varying vec3 vON; uniform float uDust;
float dh(vec3 p){ return fract(sin(dot(p, vec3(127.1, 311.7, 74.7))) * 43758.5453); }
float dn(vec3 p){ vec3 i = floor(p), f = fract(p); f = f * f * (3.0 - 2.0 * f);
  return mix(mix(mix(dh(i), dh(i + vec3(1,0,0)), f.x), mix(dh(i + vec3(0,1,0)), dh(i + vec3(1,1,0)), f.x), f.y),
             mix(mix(dh(i + vec3(0,0,1)), dh(i + vec3(1,0,1)), f.x), mix(dh(i + vec3(0,1,1)), dh(i + vec3(1,1,1)), f.x), f.y), f.z); }
float gDust = 0.0; float gN = 0.5;`)
      .replace('#include <color_fragment>', `#include <color_fragment>
gN = dn(vOP * 9.0) * 0.6 + dn(vOP * 37.0) * 0.4;
gDust = uDust * smoothstep(0.35, 0.95, normalize(vON + vec3(0.0, 1e-4, 0.0)).y) * smoothstep(0.25, 0.75, gN + 0.15);
gDust += uDust * 0.18 * smoothstep(0.55, 0.9, dn(vOP * 4.0));
diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.42, 0.40, 0.37), clamp(gDust, 0.0, 0.85));`)
      .replace('#include <roughnessmap_fragment>', `#include <roughnessmap_fragment>
roughnessFactor = clamp(mix(roughnessFactor * (0.85 + 0.3 * gN), 0.95, gDust), 0.12, 1.0);`)
      .replace('#include <metalnessmap_fragment>', `#include <metalnessmap_fragment>
metalnessFactor *= 1.0 - clamp(gDust * 1.2, 0.0, 1.0);`);
  };
  m.customProgramCacheKey = () => 'dusty'; // same source for every amount (it is a uniform)
  return m;
}

const pbr = (color: number, roughness: number, metalness: number, dust = 0.55, extra: THREE.MeshStandardMaterialParameters = {}): THREE.MeshStandardMaterial =>
  dusty(new THREE.MeshStandardMaterial({ color, roughness, metalness, ...extra }), dust);

const MATS: Record<string, () => THREE.Material> = {
  alu: () => pbr(0xc4c9cf, 0.34, 0.92, 0.6),
  steel: () => pbr(0x9ea4ac, 0.28, 1.0, 0.4),
  v5: () => pbr(0x1c1e21, 0.48, 0.05, 0.6),
  v5grey: () => pbr(0x55595d, 0.5, 0.1, 0.5),
  v5cap: () => pbr(0xd6d2bc, 0.5, 0.0, 0.4),
  orange: () => pbr(0xe35a12, 0.42, 0.0, 0.55, { emissive: 0x000000 }),
  white: () => pbr(0xe8e8e2, 0.5, 0.0, 0.5),
  darkgrey: () => pbr(0x3e3f44, 0.62, 0.1, 0.65),
  black: () => pbr(0x151517, 0.5, 0.05, 0.5),
  grey: () => pbr(0x8c8c91, 0.5, 0.2, 0.5),
  gold: () => pbr(0xd9b24a, 0.26, 1.0, 0.3),
  red: () => pbr(0xb8161a, 0.38, 0.0, 0.35),
  yellow: () => pbr(0xf2c200, 0.4, 0.0, 0.45),
  pcb: () => pbr(0x13643a, 0.45, 0.1, 0.2),
  green: () => new THREE.MeshBasicMaterial({ color: new THREE.Color(0.3, 4.5, 0.8) }),
  blue: () => new THREE.MeshStandardMaterial({ color: 0x0b1838, roughness: 0.18, metalness: 0.7, envMapIntensity: 2 }),
};
function material(key: string): THREE.Material {
  const mk = MATS[key];
  if (mk) return mk();
  const m = /^c(\d+)_(\d+)_(\d+)$/.exec(key);
  const c = m ? (Number(m[1]) << 16) | (Number(m[2]) << 8) | Number(m[3]) : 0x888888;
  return pbr(c, 0.5, 0.05, 0.45);
}

/** Decodes one packed entry (u16 positions over a box, i8 normals, u16/u32 indices) into a geometry. */
function decode(bin: ArrayBuffer, e: Entry): THREE.BufferGeometry {
  const q = new Uint16Array(bin, e.pos, e.vtx * 3), p = new Float32Array(e.vtx * 3);
  for (let i = 0; i < p.length; i++) { const c = i % 3; p[i] = e.min[c]! + (q[i]! / 65535) * e.ext[c]!; }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(p, 3));
  // a few welded/simplified triangles came out with zero normals: give them +y so normalize() never returns NaN
  const n8 = new Int8Array(bin, e.nrm, e.vtx * 4).slice();
  for (let i = 0; i < e.vtx; i++) if (n8[4 * i] === 0 && n8[4 * i + 1] === 0 && n8[4 * i + 2] === 0) n8[4 * i + 1] = 127;
  g.setAttribute('normal', new THREE.InterleavedBufferAttribute(new THREE.InterleavedBuffer(n8, 4), 3, 0, true));
  g.setIndex(new THREE.BufferAttribute(e.u32 ? new Uint32Array(bin, e.idx, e.count) : new Uint16Array(bin, e.idx, e.count), 1));
  g.computeBoundingSphere();
  return g;
}

export class CadRover {
  readonly root = new THREE.Group();
  private readonly part = new Map<string, THREE.Group>();
  private readonly wheels: THREE.Object3D[] = [];
  private readonly spin: THREE.Object3D[] = [];
  readonly lamps: THREE.Mesh[] = [];
  private beacon: THREE.Mesh | null = null;
  private lastLift = 0;
  ready = false;

  /** Fetches and builds the model; resolves false (and stays hidden) if the asset is missing. */
  async load(url = 'models/aegis_vex'): Promise<boolean> {
    try {
      const [man, bin] = await Promise.all([
        fetch(`${url}.json`).then((r) => { if (!r.ok) throw new Error(String(r.status)); return r.json() as Promise<Manifest>; }),
        fetch(`${url}.bin`).then((r) => { if (!r.ok) throw new Error(String(r.status)); return r.arrayBuffer(); }),
      ]);
      const mats = new Map<string, THREE.Material>();
      const mat = (k: string): THREE.Material => { let m = mats.get(k); if (!m) { m = material(k); mats.set(k, m); } return m; };
      const build = (name: string): THREE.Group => {
        const g = new THREE.Group(); g.name = name;
        for (const e of man.groups[name] ?? []) {
          const m = new THREE.Mesh(decode(bin, e), mat(e.mat));
          const emissive = m.material instanceof THREE.MeshBasicMaterial;
          m.castShadow = !emissive; m.receiveShadow = !emissive;
          g.add(m);
        }
        return g;
      };
      for (const n of ['body', 'rockerL', 'rockerR', 'bogieL', 'bogieR', 'diff', 'tieL', 'tieR', 'carriage']) {
        const g = build(n); this.part.set(n, g); this.root.add(g);
      }
      const tpl = { L: build('wheelL'), R: build('wheelR') };
      for (let i = 0; i < 6; i++) {
        const side = i % 2 === 0 ? 'L' : 'R';
        const w = new THREE.Group(), s = i < 2 ? tpl[side] : tpl[side].clone();
        w.add(s); w.position.z = (i % 2 === 0 ? -1 : 1) * G.halfTrack;
        this.wheels.push(w); this.spin.push(s); this.root.add(w);
      }
      this.dress();
      this.ready = true;
      return true;
    } catch (err) {
      console.warn('CAD rover not loaded, keeping the procedural model:', err);
      return false;
    }
  }

  /** Emissive bits the CAD carries only as plain colours: headlight lenses, amber beacon, V5 Brain screen. */
  private dress(): void {
    const body = this.part.get('body')!;
    const lampM = new THREE.MeshBasicMaterial({ color: new THREE.Color(9, 8.6, 7.6) });
    const lg = new THREE.CircleGeometry(11.2 * MM, 24); lg.rotateY(Math.PI / 2);
    for (const sz of [-1, 1]) { const l = new THREE.Mesh(lg, lampM); l.position.set(301.2 * MM, 484 * MM, sz * 150 * MM); l.visible = false; this.lamps.push(l); body.add(l); }
    const yt = 551.5;
    this.beacon = new THREE.Mesh(new THREE.CylinderGeometry(11.3 * MM, 11.3 * MM, 22.4 * MM, 20), new THREE.MeshBasicMaterial({ color: new THREE.Color(6, 1.6, 0.2) }));
    this.beacon.position.set(-90 * MM, (yt + 23) * MM, 230 * MM); body.add(this.beacon);
    const scr = new THREE.Mesh(new THREE.PlaneGeometry(88 * MM, 66 * MM), new THREE.MeshStandardMaterial({ color: 0x050a14, roughness: 0.08, metalness: 0.2, emissive: 0x2a64c8, emissiveIntensity: 1.3 }));
    scr.rotation.x = -Math.PI / 2; scr.position.set(176 * MM, (yt + 8 + 31.9) * MM, -75 * MM); body.add(scr);
  }

  /** Poses every part from a (blended) frame, in the rover body frame. Allocation free. */
  update(f: Float64Array, night: boolean, t: number): void {
    if (!this.ready) return;
    for (let i = 0; i < 6; i++) {
      const w = this.wheels[i]!;
      w.position.x = f[F.wheel + 2 * i]!; w.position.y = f[F.wheel + 2 * i + 1]!;
      this.spin[i]!.rotation.z = -f[F.spin + i]!;
    }
    const dy = [0, 0];
    for (let s = 0; s < 2; s++) {
      const n = s === 0 ? 'L' : 'R';
      const fx = f[F.wheel + 2 * s]!, fy = f[F.wheel + 2 * s + 1]!;
      const th = Math.atan2(fy - P.y, fx - P.x) - ROCK0;
      const rk = this.part.get('rocker' + n)!; rk.position.set(P.x, P.y, 0); rk.rotation.z = th;
      const bx = f[F.piv + 2 * s]!, by = f[F.piv + 2 * s + 1]!, rx = f[F.wheel + 2 * (4 + s)]!, ry = f[F.wheel + 2 * (4 + s) + 1]!;
      const bg = this.part.get('bogie' + n)!; bg.position.set(bx, by, 0); bg.rotation.z = Math.atan2(ry - by, rx - bx) - BOG0;
      const ex = P.x + EAR * Math.cos(th), ey = P.y + EAR * Math.sin(th);
      dy[s] = ey - P.y;
      this.part.get('tie' + n)!.position.set(ex - (P.x + EAR), ey - P.y, 0);
    }
    const df = this.part.get('diff')!;
    df.position.set(D.x, D.y, 0);
    df.rotation.x = Math.asin(Math.max(-1, Math.min(1, (dy[0]! - dy[1]!) / (2 * TIE_Z))));
    // the CAD plate underside sits 82 mm high (3.918 m); seat it on deckUnderY so it meets the pad at engagement
    this.part.get('carriage')!.position.y = G.deckUnderY - CAD_PLATE_Y - f[F.lift]!;
    for (const l of this.lamps) l.visible = night;
    if (this.beacon) {
      // beacon by state: E-stop solid red, lift moving fast amber, carrying slow amber, docked green breathing,
      // driving amber rotating, idle dim amber
      const c = (this.beacon.material as THREE.MeshBasicMaterial).color, lift = f[F.lift]!, dl = Math.abs(lift - this.lastLift);
      this.lastLift = lift;
      let carrying = false;
      for (let k = 0; k < f[F.nCargo]!; k++) if ((f[F.cargo + k * CARGO_STRIDE + 4]! | 0) === 1) carrying = true;
      if (f[F.estop]) c.setRGB(8, 0.2, 0.1);
      else if (dl > 1e-5) c.setRGB(6, 1.6, 0.2).multiplyScalar(Math.sin(t * 18) > 0 ? 1 : 0.05);
      else if (f[F.docked]) c.setRGB(0.3, 5, 0.8).multiplyScalar(0.35 + 0.65 * (0.5 + 0.5 * Math.sin(t * 2)));
      else if (carrying) c.setRGB(6, 1.6, 0.2).multiplyScalar(Math.sin(t * 4) > 0 ? 1 : 0.08);
      else if (Math.abs(f[F.speed]!) > 0.05) c.setRGB(6, 1.6, 0.2).multiplyScalar(0.15 + 0.85 * Math.max(0, Math.sin(t * 9)) ** 3);
      else c.setRGB(1.2, 0.35, 0.05);
    }
  }
}
