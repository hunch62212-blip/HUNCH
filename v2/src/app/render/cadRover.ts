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

/** Surface families the shader dresses differently (one program, a uniform picks the branch). */
const KIND = { paint: 0, metal: 1, pla: 2, tyre: 3, foil: 4, moulded: 5 } as const;
type Kind = (typeof KIND)[keyof typeof KIND];

/** Shared by every CAD material: the rover root (world) and its up axis, for height-above-ground grime. */
const ROOT = { pos: { value: new THREE.Vector3() }, up: { value: new THREE.Vector3(0, 1, 0) } };

/**
 * Game-style surface dressing in object space (the CAD carries no UVs):
 *  - regolith dust that settles on world-up faces and cakes the lower body where the wheels throw it;
 *  - edge wear from screen-space curvature (anodise worn to bright bare metal, paint and plastic scuffed lighter);
 *  - micro-normals: PLA layer lines, crinkled foil, the woven-steel tyre with its chevron grousers;
 *  - roughness breakup everywhere so highlights never read as flat plastic.
 * Every high-frequency term fades out by its own screen footprint, so nothing shimmers at distance.
 */
function dusty(m: THREE.MeshStandardMaterial, amount: number, kind: Kind, wheel: boolean): THREE.MeshStandardMaterial {
  m.onBeforeCompile = (sh) => {
    sh.uniforms.uDust = { value: amount };
    sh.uniforms.uKind = { value: kind };
    sh.uniforms.uWheel = { value: wheel ? 1 : 0 };
    sh.uniforms.uRootPos = ROOT.pos; sh.uniforms.uRootUp = ROOT.up;
    sh.vertexShader = sh.vertexShader
      .replace('#include <common>', '#include <common>\nvarying vec3 vOP; varying vec3 vON; varying vec3 vWN; varying float vHg; uniform vec3 uRootPos; uniform vec3 uRootUp;')
      .replace('#include <begin_vertex>', `#include <begin_vertex>
vOP = position; vON = objectNormal;
vWN = normalize(mat3(modelMatrix) * objectNormal);
vHg = dot((modelMatrix * vec4(position, 1.0)).xyz - uRootPos, uRootUp);`);
    sh.fragmentShader = sh.fragmentShader
      .replace('#include <common>', `#include <common>
varying vec3 vOP; varying vec3 vON; varying vec3 vWN; varying float vHg; uniform float uDust; uniform float uKind; uniform float uWheel;
float dh(vec3 p){ return fract(sin(dot(p, vec3(127.1, 311.7, 74.7))) * 43758.5453); }
float dn(vec3 p){ vec3 i = floor(p), f = fract(p); f = f * f * (3.0 - 2.0 * f);
  return mix(mix(mix(dh(i), dh(i + vec3(1,0,0)), f.x), mix(dh(i + vec3(0,1,0)), dh(i + vec3(1,1,0)), f.x), f.y),
             mix(mix(dh(i + vec3(0,0,1)), dh(i + vec3(1,0,1)), f.x), mix(dh(i + vec3(0,1,1)), dh(i + vec3(1,1,1)), f.x), f.y), f.z); }
float gDust = 0.0; float gN = 0.5; float gF = 0.5; float gWear = 0.0; float gHt = 0.0; float gCav = 1.0; float gPx = 1.0;`)
      .replace('#include <color_fragment>', `#include <color_fragment>
{
  gPx = length(fwidth(vOP)) + 1e-6;                     // metres per pixel here
  gN = dn(vOP * 9.0) * 0.6 + dn(vOP * 37.0) * 0.4;
  float fine = dn(vOP * 160.0); gF = fine;
  // edge wear: curvature = normal change per metre in screen space; only where triangles are bigger than pixels
  vec3 vn = normalize(vNormal);
  float curv = length(fwidth(vn)) / max(length(fwidth(vViewPosition)), 1e-5);
  gWear = smoothstep(18.0, 70.0, curv) * smoothstep(0.3, 0.7, dn(vOP * 21.0) * 0.7 + fine * 0.3) * (1.0 - smoothstep(0.004, 0.02, gPx));
  if (uWheel > 0.5) {
    // wheels: dust packed into the tyre (object space, it turns with the wheel), lighter on the hub
    float r = length(vOP.xy);
    gDust = uDust * (0.15 + 0.45 * smoothstep(0.38, 0.5, r)) * smoothstep(0.2, 0.75, gN + 0.15 * fine);
  } else {
    float up = smoothstep(0.35, 0.9, normalize(vWN).y);
    // spray from the wheels films the lower body: a soft height gradient, streaked a little, no blotches
    float low = 1.0 - smoothstep(0.15, 1.5, vHg + 0.25 * (dn(vec3(vOP.x * 6.0, vOP.y * 0.8, vOP.z * 6.0)) - 0.5));
    // a settled film on every up face, thicker in drifts (low-frequency), broken by fine grain
    float drift = dn(vOP * 2.3);
    gDust = uDust * (up * (0.5 + 0.35 * drift + 0.15 * fine) * 0.85
          + 0.32 * low * (0.75 + 0.25 * fine)
          + 0.08 * smoothstep(0.6, 0.9, dn(vOP * 3.0)));
  }
  if (uKind > 2.5 && uKind < 3.5) {
    // woven steel hoop tyre: diamond weave on the running surface, chevron grousers, dark gaps into the carcass
    float r = length(vOP.xy);
    if (r > 0.46 && abs(vON.z) < 0.6) {
      float u = atan(vOP.y, vOP.x) * 0.52, w = vOP.z, p = 0.045;
      float w1 = 1.0 - abs(fract((u + w) / p) - 0.5) * 2.0, w2 = 1.0 - abs(fract((u - w) / p) - 0.5) * 2.0;
      float wire = max(smoothstep(0.55, 0.95, w1), smoothstep(0.55, 0.95, w2));
      float chev = fract(u / 0.2 + abs(w) * 1.2);
      float gr = smoothstep(0.0, 0.03, chev) * (1.0 - smoothstep(0.12, 0.15, chev));
      float aa = 1.0 - smoothstep(0.006, 0.018, gPx);
      gCav = mix(1.0, mix(0.3, 1.0, max(wire, gr)), aa);
      gHt = (wire * 0.0025 + gr * 0.006) * aa;
      gWear = max(gWear, gr * 0.6 * aa);
    }
  } else if (uKind > 1.5 && uKind < 2.5) {
    // printed PLA: 0.2 mm layers at 8.16x = 1.63 mm, along the part's build axis (object y)
    float ph = vOP.y / 0.00163;
    float aa = 1.0 - smoothstep(0.25, 0.6, fwidth(ph));
    gHt = (sin(ph * 6.2831853) * 0.00012 + (fine - 0.5) * 0.0001) * aa;
  } else if (uKind > 3.5 && uKind < 4.5) {
    // crinkled foil: ridged noise
    float c = abs(dn(vOP * 34.0) - 0.5) + 0.5 * abs(dn(vOP * 91.0) - 0.5);
    gHt = c * 0.004 * (1.0 - smoothstep(0.004, 0.015, gPx));
  } else if (uKind > 4.5) {
    // moulded V5 plastic: fine stipple texture
    gHt = (fine - 0.5) * 0.00025 * (1.0 - smoothstep(0.002, 0.008, gPx));
  }
  gWear *= 1.0 - smoothstep(0.2, 0.6, gDust);
  vec3 bare = uKind > 0.5 && uKind < 1.5 ? vec3(0.93, 0.93, 0.92) : diffuseColor.rgb * 1.35 + 0.05;
  diffuseColor.rgb = mix(diffuseColor.rgb, bare, gWear * (uKind > 0.5 && uKind < 1.5 ? 0.8 : 0.45));
  diffuseColor.rgb *= gCav * (0.95 + 0.1 * gN);
  diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.2, 0.192, 0.178) * (0.88 + 0.24 * fine), clamp(gDust, 0.0, 0.9));
}`)
      .replace('#include <roughnessmap_fragment>', `#include <roughnessmap_fragment>
roughnessFactor = roughnessFactor * (0.93 + 0.14 * gF) - gWear * 0.15;
roughnessFactor = clamp(mix(roughnessFactor, 0.96, clamp(gDust, 0.0, 1.0)), 0.14, 1.0);`)
      .replace('#include <metalnessmap_fragment>', `#include <metalnessmap_fragment>
metalnessFactor *= 1.0 - clamp(gDust * 1.15, 0.0, 1.0);`)
      .replace('#include <normal_fragment_maps>', `#include <normal_fragment_maps>
if (gHt != 0.0) {
  // derivative bump (Mikkelsen): height in metres over the view-space surface
  vec3 dpx = dFdx(-vViewPosition), dpy = dFdy(-vViewPosition);
  float hx = dFdx(gHt), hy = dFdy(gHt);
  vec3 r1 = cross(dpy, normal), r2 = cross(normal, dpx);
  float det = dot(dpx, r1);
  vec3 grad = sign(det) * (hx * r1 + hy * r2);
  normal = normalize(abs(det) * normal - grad);
}`);
  };
  m.customProgramCacheKey = () => 'dusty2'; // same source for every material (amount, kind, wheel are uniforms)
  return m;
}

const pbr = (color: number, roughness: number, metalness: number, dust: number, kind: Kind, extra: THREE.MeshStandardMaterialParameters = {}) =>
  (wheel: boolean): THREE.Material => dusty(new THREE.MeshStandardMaterial({ color, roughness, metalness, ...extra }), dust, kind, wheel);

const K_ = KIND;
// Albedos are linear and physically plausible (anodised Al ~0.6-0.7 F0, PLA 0.3-0.6, V5 black ~0.03).
const MATS: Record<string, (wheel: boolean) => THREE.Material> = {
  alu: pbr(0xc2c6cc, 0.55, 1.0, 0.55, K_.metal),         // bead-blasted clear anodise
  steel: pbr(0xa4a9b0, 0.3, 1.0, 0.4, K_.metal),
  v5: pbr(0x1a1b1e, 0.56, 0.0, 0.6, K_.moulded),
  v5grey: pbr(0x50545a, 0.55, 0.0, 0.5, K_.moulded),
  v5cap: pbr(0xcfcab4, 0.52, 0.0, 0.4, K_.moulded),
  orange: pbr(0xe0581a, 0.5, 0.0, 0.55, K_.pla),
  white: pbr(0xe4e4de, 0.55, 0.0, 0.5, K_.pla),
  darkgrey: pbr(0x3b3c41, 0.66, 0.0, 0.65, K_.pla),
  black: pbr(0x141416, 0.6, 0.0, 0.5, K_.moulded),
  grey: pbr(0x8c8c91, 0.5, 0.2, 0.5, K_.paint),
  gold: pbr(0xe0b85a, 0.24, 1.0, 0.3, K_.foil),
  red: pbr(0xb0141a, 0.42, 0.0, 0.35, K_.moulded),
  yellow: pbr(0xf0c000, 0.48, 0.0, 0.45, K_.pla),
  pcb: pbr(0x13643a, 0.45, 0.1, 0.2, K_.paint),
  green: () => new THREE.MeshBasicMaterial({ color: new THREE.Color(0.3, 4.5, 0.8) }),
  c255_0_0: () => new THREE.MeshBasicMaterial({ color: new THREE.Color(5.5, 0.25, 0.12) }), // V5 motor status LEDs
  blue: () => new THREE.MeshStandardMaterial({ color: 0x0b1838, roughness: 0.12, metalness: 0.7, envMapIntensity: 2 }),
};
function material(key: string, wheel: boolean): THREE.Material {
  // the hoop tyre is the aluminium-tagged body of the wheel: woven steel, heavier dust
  if (wheel && key === 'alu') return pbr(0xb4b8bc, 0.42, 1.0, 0.6, K_.tyre)(true);
  const mk = MATS[key];
  if (mk) return mk(wheel);
  const m = /^c(\d+)_(\d+)_(\d+)$/.exec(key);
  const c = m ? (Number(m[1]) << 16) | (Number(m[2]) << 8) | Number(m[3]) : 0x888888;
  return pbr(c, 0.52, 0.0, 0.45, K_.pla)(wheel);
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

/**
 * Soil contact under each tyre: a soft dark footprint (occlusion where the hoop presses into the regolith), so the
 * wheels sit in the soil instead of floating on it. Flat in the wheel's frame (does not spin), shared by all six wheels.
 */
function contactPatch(): { geo: THREE.BufferGeometry; mat: THREE.Material } {
  const geo = new THREE.PlaneGeometry(G.wheelR * 3.0, G.wheelW * 2.3); geo.rotateX(-Math.PI / 2); geo.translate(0, -G.wheelR + 0.05, 0);
  const n = 128, cv = typeof document !== 'undefined' ? document.createElement('canvas') : null;
  let map: THREE.CanvasTexture | null = null;
  if (cv) {
    cv.width = cv.height = n; const g = cv.getContext('2d')!, img = g.createImageData(n, n);
    for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) {
      const u = (x + 0.5) / n * 2 - 1, v = (y + 0.5) / n * 2 - 1, r = Math.hypot(u * 1.05, v);
      const a = Math.min(0.92, Math.max(0, 1 - r / 0.4) ** 1.2 * 0.75 + Math.max(0, 1 - r) ** 2 * 0.6); // tight contact line + wide soft occlusion
      const k = (y * n + x) * 4; img.data[k] = img.data[k + 1] = img.data[k + 2] = 0; img.data[k + 3] = a * 255;
    }
    g.putImageData(img, 0, 0); map = new THREE.CanvasTexture(cv); map.colorSpace = THREE.SRGBColorSpace;
  }
  const mat = new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4, ...(map ? { map } : { visible: false }) });
  return { geo, mat };
}

export class CadRover {
  readonly root = new THREE.Group();
  private readonly part = new Map<string, THREE.Group>();
  private readonly wheels: THREE.Object3D[] = [];
  private readonly spin: THREE.Object3D[] = [];
  readonly lamps: THREE.Mesh[] = [];
  private beacon: THREE.Mesh | null = null;
  private readonly lampM = new THREE.MeshBasicMaterial({ color: new THREE.Color(0.035, 0.036, 0.04) });
  private readonly q = new THREE.Quaternion();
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
      const mat = (k: string, wheel: boolean): THREE.Material => {
        const key = (wheel ? 'w:' : '') + k;
        let m = mats.get(key); if (!m) { m = material(k, wheel); mats.set(key, m); } return m;
      };
      const build = (name: string): THREE.Group => {
        const g = new THREE.Group(); g.name = name;
        for (const e of man.groups[name] ?? []) {
          const m = new THREE.Mesh(decode(bin, e), mat(e.mat, name.startsWith('wheel')));
          const emissive = m.material instanceof THREE.MeshBasicMaterial;
          m.castShadow = !emissive; m.receiveShadow = !emissive;
          g.add(m);
        }
        return g;
      };
      for (const n of ['body', 'rockerL', 'rockerR', 'bogieL', 'bogieR', 'diff', 'tieL', 'tieR', 'carriage']) {
        const g = build(n); this.part.set(n, g); this.root.add(g);
      }
      this.emphasiseSuspension();
      const tpl = { L: build('wheelL'), R: build('wheelR') };
      const patch = contactPatch();
      for (let i = 0; i < 6; i++) {
        const side = i % 2 === 0 ? 'L' : 'R';
        const w = new THREE.Group(), s = i < 2 ? tpl[side] : tpl[side].clone();
        w.add(s, new THREE.Mesh(patch.geo, patch.mat)); w.position.z = (i % 2 === 0 ? -1 : 1) * G.halfTrack;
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

  /**
   * Makes the rocker-bogie read at a glance: the links' aluminium channel becomes hard-anodised orange (rocker) and
   * burnt orange (bogie), and each pivot gets a large bearing housing with a bright race. Geometry is the CAD's own.
   */
  private emphasiseSuspension(): void {
    const rockM = pbr(0xd4561e, 0.36, 0.55, 0.35, K_.paint)(false), bogM = pbr(0xa8401a, 0.4, 0.55, 0.35, K_.paint)(false);
    const hubM = pbr(0x24262a, 0.4, 0.7, 0.3, K_.metal)(false), raceM = pbr(0xd0d4da, 0.25, 1.0, 0.2, K_.metal)(false);
    const bb = new THREE.Box3(), c = new THREE.Vector3();
    for (const n of ['rockerL', 'rockerR', 'bogieL', 'bogieR']) {
      const g = this.part.get(n); if (!g) continue;
      const m = n.startsWith('rocker') ? rockM : bogM;
      g.traverse((o) => { if (o instanceof THREE.Mesh && o.material instanceof THREE.MeshStandardMaterial && o.material.metalness > 0.5) o.material = m; });
      bb.setFromObject(g); bb.getCenter(c);
      // bearing housing on the pivot (the part origin), on the outboard face of the link
      const z = c.z, hub = new THREE.Mesh(new THREE.CylinderGeometry(0.36, 0.36, 0.34, 32), hubM); hub.rotation.x = Math.PI / 2; hub.position.set(0, 0, z);
      const race = new THREE.Mesh(new THREE.TorusGeometry(0.27, 0.04, 10, 40), raceM); race.position.set(0, 0, z + Math.sign(z) * 0.18);
      hub.castShadow = true; g.add(hub, race);
    }
  }

  /** Emissive bits the CAD carries only as plain colours: headlight lenses, amber beacon, V5 Brain screen. */
  private dress(): void {
    const body = this.part.get('body')!;
    // headlight lenses: always there (dark glass by day), lit at night; nudged off the bezel so they never z-fight
    this.lampM.polygonOffset = true; this.lampM.polygonOffsetFactor = -2; this.lampM.polygonOffsetUnits = -2;
    const lg = new THREE.CircleGeometry(11.2 * MM, 24); lg.rotateY(Math.PI / 2);
    for (const sz of [-1, 1]) { const l = new THREE.Mesh(lg, this.lampM); l.position.set(301.6 * MM, 484 * MM, sz * 150 * MM); this.lamps.push(l); body.add(l); }
    const yt = 551.5;
    this.beacon = new THREE.Mesh(new THREE.CylinderGeometry(11.3 * MM, 11.3 * MM, 22.4 * MM, 20), new THREE.MeshBasicMaterial({ color: new THREE.Color(6, 1.6, 0.2) }));
    this.beacon.position.set(-90 * MM, (yt + 23) * MM, 230 * MM); body.add(this.beacon);
    const scr = new THREE.Mesh(new THREE.PlaneGeometry(88 * MM, 66 * MM), new THREE.MeshStandardMaterial({ color: 0x050a14, roughness: 0.08, metalness: 0.2, emissive: 0x2a64c8, emissiveIntensity: 1.3, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }));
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
    this.lampM.color.setRGB(night ? 9 : 0.035, night ? 8.6 : 0.036, night ? 7.6 : 0.04);
    // dust and grime reference: the rover root in world space and its up axis
    ROOT.pos.value.set(f[F.x]!, f[F.y]!, f[F.z]!);
    this.q.set(f[F.qx]!, f[F.qy]!, f[F.qz]!, f[F.qw]!);
    ROOT.up.value.set(0, 1, 0).applyQuaternion(this.q);
    if (this.beacon) {
      // beacon by state: E-stop solid red, lift moving fast amber, carrying slow amber, docked green breathing,
      // driving amber rotating, idle dim amber
      const c = (this.beacon.material as THREE.MeshBasicMaterial).color, lift = f[F.lift]!, dl = Math.abs(lift - this.lastLift);
      this.lastLift = lift;
      let carrying = false;
      for (let k = 0; k < f[F.nCargo]!; k++) if ((f[F.cargo + k * CARGO_STRIDE + 4]! | 0) === 1) carrying = true;
      if (f[F.estop]) c.setRGB(8, 0.2, 0.1);
      else if (dl > 1e-5) c.setRGB(6, 1.6, 0.2).multiplyScalar(0.08 + 0.92 * (0.5 - 0.5 * Math.cos(t * 14)) ** 2);
      else if (f[F.docked]) c.setRGB(0.3, 5, 0.8).multiplyScalar(0.35 + 0.65 * (0.5 + 0.5 * Math.sin(t * 2)));
      else if (carrying) c.setRGB(6, 1.6, 0.2).multiplyScalar(0.08 + 0.92 * (0.5 - 0.5 * Math.cos(t * 4)) ** 2);
      else if (Math.abs(f[F.speed]!) > 0.05) c.setRGB(6, 1.6, 0.2).multiplyScalar(0.15 + 0.85 * Math.max(0, Math.sin(t * 9)) ** 3);
      else c.setRGB(1.2, 0.35, 0.05);
    }
  }
}
