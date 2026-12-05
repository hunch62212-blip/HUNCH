// Procedural models built from the same parameters the physics uses (wheel stations, pivots, deck height, cargo
// sizes, habitat and port geometry), so what is drawn is what is simulated. Low draw-call counts: shared geometries
// and materials, no textures except two small canvases.
import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { CARGO_TYPES } from '../../params/cargo.ts';
import { G, LIFT_DERIVED, P as PT } from '../../params/vehicle.ts';
import { W as WP } from '../../params/world.ts';
import { F, MAX_CARGO, CARGO_STRIDE } from '../worker/frame.ts';
import type { StaticScene } from '../worker/protocol.ts';

const std = (color: number, roughness = 0.6, metalness = 0.1, extra: THREE.MeshStandardMaterialParameters = {}): THREE.MeshStandardMaterial =>
  new THREE.MeshStandardMaterial({ color, roughness, metalness, ...extra });

export const MAT = {
  deck: std(0xd9d6cf, 0.55, 0.15),
  frame: std(0x5d6168, 0.45, 0.65),
  dark: std(0x24262a, 0.5, 0.5),
  gold: std(0xc9a646, 0.32, 0.95),
  white: std(0xeeeeea, 0.5, 0.05),
  hab: std(0xcfc8b8, 0.85, 0.05),
  glass: std(0x203040, 0.15, 0.6),
  panel: std(0x1b2a4a, 0.25, 0.7, { emissive: 0x050a18 }),
  orange: std(0xd2691e, 0.6, 0.1),
  lamp: new THREE.MeshBasicMaterial({ color: new THREE.Color(9, 8.6, 7.6) }),
  beacon: new THREE.MeshBasicMaterial({ color: new THREE.Color(6, 0.5, 0.3) }),
  window: std(0x221a10, 0.3, 0.1, { emissive: 0xffb060, emissiveIntensity: 2.2 }),
  tyre: std(0xa8a8a4, 0.45, 0.85, { alphaTest: 0.5, side: THREE.DoubleSide }),
};

/** Woven steel hoop tyre: a canvas diamond weave with see-through gaps. */
function weaveTexture(): THREE.CanvasTexture | null {
  if (typeof document === 'undefined') return null;
  const c = document.createElement('canvas'); c.width = 256; c.height = 64;
  const g = c.getContext('2d')!;
  g.clearRect(0, 0, 256, 64);
  g.strokeStyle = '#fff'; g.lineWidth = 5;
  for (let x = -64; x < 320; x += 16) {
    g.beginPath(); g.moveTo(x, 0); g.lineTo(x + 32, 64); g.stroke();
    g.beginPath(); g.moveTo(x + 32, 0); g.lineTo(x, 64); g.stroke();
  }
  g.fillStyle = '#fff'; g.fillRect(0, 0, 256, 5); g.fillRect(0, 59, 256, 5);
  // tread chevrons
  for (let x = 0; x < 256; x += 21) g.fillRect(x, 0, 6, 64);
  const t = new THREE.CanvasTexture(c);
  t.wrapS = THREE.RepeatWrapping; t.repeat.set(3, 1); t.anisotropy = 4;
  return t;
}
const weave = weaveTexture();
if (weave) MAT.tyre.alphaMap = weave;

/** Deterministic canvas noise helpers for the procedural surface maps (no texture files to ship). */
function canvasTex(w: number, h: number, draw: (g: CanvasRenderingContext2D, rnd: () => number) => void, srgb: boolean): THREE.CanvasTexture | null {
  if (typeof document === 'undefined') return null;
  const c = document.createElement('canvas'); c.width = w; c.height = h;
  let s = 424242;
  const rnd = (): number => ((s = (s * 1664525 + 1013904223) >>> 0) / 4294967296);
  draw(c.getContext('2d')!, rnd);
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping; t.anisotropy = 8;
  if (srgb) t.colorSpace = THREE.SRGBColorSpace;
  return t;
}
/** Crinkled multilayer insulation: a height field of creases turned into a normal map. */
function foilNormal(): THREE.CanvasTexture | null {
  return canvasTex(512, 512, (g, rnd) => {
    const N = 512, hgt = new Float32Array(N * N);
    for (let k = 0; k < 260; k++) {
      const x0 = rnd() * N, y0 = rnd() * N, a = rnd() * Math.PI, len = 40 + rnd() * 220, amp = (rnd() - 0.5) * 2;
      const ca = Math.cos(a), sa = Math.sin(a);
      for (let t = 0; t < len; t++) {
        const x = Math.floor(x0 + ca * t) & (N - 1), y = Math.floor(y0 + sa * t) & (N - 1);
        for (let w = -3; w <= 3; w++) { const xx = (x + Math.round(-sa * w)) & (N - 1), yy = (y + Math.round(ca * w)) & (N - 1); hgt[yy * N + xx] += amp * (1 - Math.abs(w) / 4); }
      }
    }
    const img = g.createImageData(N, N);
    for (let y = 0; y < N; y++) for (let x = 0; x < N; x++) {
      const dx = hgt[y * N + ((x + 1) & (N - 1))]! - hgt[y * N + ((x - 1) & (N - 1))]!, dy = hgt[((y + 1) & (N - 1)) * N + x]! - hgt[((y - 1) & (N - 1)) * N + x]!;
      const nx = -dx * 0.6, ny = -dy * 0.6, nz = 1, m = Math.hypot(nx, ny, nz), o = 4 * (y * N + x);
      img.data[o] = (nx / m * 0.5 + 0.5) * 255; img.data[o + 1] = (ny / m * 0.5 + 0.5) * 255; img.data[o + 2] = (nz / m * 0.5 + 0.5) * 255; img.data[o + 3] = 255;
    }
    g.putImageData(img, 0, 0);
  }, false);
}
/** Panel seams, rivet rows, scuffs and regolith grime as a colour multiplier (white = clean). */
function grimeMap(): THREE.CanvasTexture | null {
  return canvasTex(512, 512, (g, rnd) => {
    g.fillStyle = '#f4f4f4'; g.fillRect(0, 0, 512, 512);
    for (let i = 0; i < 2200; i++) { const v = 200 + rnd() * 55 | 0; g.fillStyle = `rgba(${v},${v - 4},${v - 10},0.25)`; g.fillRect(rnd() * 512, rnd() * 512, 1 + rnd() * 6, 1 + rnd() * 6); }
    // dust settles low: darker toward the bottom of each face
    const gr = g.createLinearGradient(0, 0, 0, 512); gr.addColorStop(0, 'rgba(120,112,100,0)'); gr.addColorStop(0.7, 'rgba(120,112,100,0.08)'); gr.addColorStop(1, 'rgba(110,100,88,0.38)');
    g.fillStyle = gr; g.fillRect(0, 0, 512, 512);
    g.strokeStyle = 'rgba(60,60,60,0.55)'; g.lineWidth = 2;
    for (const p of [128, 256, 384]) { g.beginPath(); g.moveTo(p, 0); g.lineTo(p, 512); g.stroke(); g.beginPath(); g.moveTo(0, p); g.lineTo(512, p); g.stroke(); }
    g.fillStyle = 'rgba(70,70,70,0.6)';
    for (const p of [128, 256, 384]) for (let t = 8; t < 512; t += 16) { g.fillRect(p + 5, t, 2, 2); g.fillRect(t, p + 5, 2, 2); }
    for (let i = 0; i < 40; i++) { g.strokeStyle = `rgba(90,85,78,${0.15 + rnd() * 0.25})`; g.lineWidth = 1; g.beginPath(); const x = rnd() * 512, y = rnd() * 512; g.moveTo(x, y); g.lineTo(x + (rnd() - 0.5) * 60, y + (rnd() - 0.5) * 20); g.stroke(); }
  }, true);
}
/** Roughness variation (smudges, polish on edges) so highlights break up. */
function roughMap(): THREE.CanvasTexture | null {
  return canvasTex(256, 256, (g, rnd) => {
    g.fillStyle = '#b0b0b0'; g.fillRect(0, 0, 256, 256);
    for (let i = 0; i < 900; i++) { const v = 120 + rnd() * 120 | 0; g.fillStyle = `rgba(${v},${v},${v},0.35)`; g.beginPath(); g.arc(rnd() * 256, rnd() * 256, 1 + rnd() * 9, 0, 7); g.fill(); }
  }, false);
}
const foil = foilNormal(), grime = grimeMap(), rough = roughMap();
if (foil) { MAT.gold.normalMap = foil; MAT.gold.normalScale.set(0.9, 0.9); MAT.gold.roughness = 0.22; MAT.gold.metalness = 1; }
for (const m of [MAT.deck, MAT.white, MAT.hab, MAT.frame, MAT.orange, MAT.dark]) { if (grime) m.map = grime; if (rough) m.roughnessMap = rough; }
MAT.panel.roughness = 0.12; MAT.panel.metalness = 0.85; MAT.panel.envMapIntensity = 1.6;
MAT.frame.metalness = 0.8; MAT.frame.roughness = 0.38;

const BOX = typeof document === 'undefined' ? new THREE.BoxGeometry(1, 1, 1) : new RoundedBoxGeometry(1, 1, 1, 2, 0.05);
const box = (m: THREE.Material, sx: number, sy: number, sz: number, x = 0, y = 0, z = 0): THREE.Mesh => {
  const o = new THREE.Mesh(BOX, m); o.scale.set(sx, sy, sz); o.position.set(x, y, z); o.castShadow = true; o.receiveShadow = true; return o;
};
const cylX = (m: THREE.Material, r: number, len: number, seg = 24, open = false): THREE.Mesh => {
  const g = new THREE.CylinderGeometry(r, r, len, seg, 1, open); g.rotateZ(Math.PI / 2);
  const o = new THREE.Mesh(g, m); o.castShadow = true; o.receiveShadow = true; return o;
};

// scratch (allocation free per frame)
const vA = new THREE.Vector3(), vB = new THREE.Vector3(), vD = new THREE.Vector3();
const X1 = new THREE.Vector3(1, 0, 0);

/** Places a unit box (along x) between two points in its parent's frame. */
function beam(o: THREE.Object3D, ax: number, ay: number, az: number, bx: number, by: number, bz: number): void {
  vA.set(ax, ay, az); vB.set(bx, by, bz);
  vD.subVectors(vB, vA);
  const len = vD.length();
  o.position.addVectors(vA, vB).multiplyScalar(0.5);
  o.scale.x = Math.max(1e-3, len);
  o.quaternion.setFromUnitVectors(X1, vD.multiplyScalar(1 / Math.max(1e-6, len)));
}

export class RoverModel {
  readonly root = new THREE.Group();
  private readonly wheels: THREE.Group[] = [];
  private readonly rockers: THREE.Mesh[] = []; private readonly bogies: THREE.Mesh[] = [];
  private readonly carriage: THREE.Group;
  private readonly screws: THREE.Mesh[] = [];
  readonly headlight: THREE.SpotLight;
  private readonly lamps: THREE.Mesh[] = [];

  constructor() {
    const r = this.root;
    const L = G.bodyLength, Wd = G.bodyWidth, yD = G.deckUnderY, tD = G.deckThick, zF = G.sideFrameZ;
    // deck: frame box with an avionics vault in gold foil and a white radiator
    r.add(box(MAT.deck, L, tD, Wd, 0, yD + tD / 2, 0));
    r.add(box(MAT.gold, 1.6, 0.7, 2.2, -0.9, yD + tD + 0.35, 0));
    r.add(box(MAT.white, 0.08, 1.6, 2.6, -2.1, yD + tD + 0.8, 0));
    r.add(box(MAT.panel, 1.4, 0.05, 2.0, 0.9, yD + tD + 0.03, 0)); // keep-alive blanket (stowed)
    // gantry side frames down to the rocker differential
    for (const s of [-1, 1]) {
      const z = s * zF;
      r.add(box(MAT.frame, 0.32, yD - G.rockerPivotY + 0.2, 0.32, G.rockerPivotX, (yD + G.rockerPivotY) / 2, z));
      const br1 = box(MAT.frame, 1, 0.16, 0.16); beam(br1, G.rockerPivotX, G.rockerPivotY + 0.6, z, L / 2 - 0.2, yD, z); r.add(br1);
      const br2 = box(MAT.frame, 1, 0.16, 0.16); beam(br2, G.rockerPivotX, G.rockerPivotY + 0.6, z, -L / 2 + 0.2, yD, z); r.add(br2);
      r.add(box(MAT.dark, 0.5, 0.5, 0.5, G.rockerPivotX, G.rockerPivotY, z));
    }
    // differential bar across the deck
    r.add(box(MAT.frame, 0.2, 0.2, 2 * zF + 0.4, 0.6, yD + tD + 0.15, 0));
    // rocker and bogie beams (posed every frame)
    for (let s = 0; s < 2; s++) {
      const rk = box(MAT.frame, 1, 0.34, 0.24); const rk2 = box(MAT.frame, 1, 0.3, 0.22);
      this.rockers.push(rk, rk2); r.add(rk, rk2);
      const bg1 = box(MAT.frame, 1, 0.28, 0.2), bg2 = box(MAT.frame, 1, 0.28, 0.2), bp = box(MAT.dark, 0.36, 0.36, 0.36);
      this.bogies.push(bg1, bg2, bp); r.add(bg1, bg2, bp);
    }
    // wheels: woven hoop tyre, hub drive, spokes
    const tyreG = new THREE.CylinderGeometry(G.wheelR, G.wheelR, G.wheelW, 40, 1, true); tyreG.rotateX(Math.PI / 2);
    const rimG = new THREE.TorusGeometry(G.wheelR - 0.02, 0.035, 6, 40);
    const hubG = new THREE.CylinderGeometry(0.24, 0.24, G.wheelW * 0.9, 16); hubG.rotateX(Math.PI / 2);
    const spokeG = new THREE.BoxGeometry(G.wheelR * 1.9, 0.05, 0.05);
    for (let i = 0; i < 6; i++) {
      const w = new THREE.Group();
      const spin = new THREE.Group(); spin.name = 'spin';
      const ty = new THREE.Mesh(tyreG, MAT.tyre); ty.castShadow = true;
      spin.add(ty);
      for (const zz of [-G.wheelW / 2, G.wheelW / 2]) { const rim = new THREE.Mesh(rimG, MAT.frame); rim.position.z = zz; spin.add(rim); }
      const hub = new THREE.Mesh(hubG, i === 2 || i === 3 ? MAT.frame : MAT.dark); hub.castShadow = true; spin.add(hub);
      for (let k = 0; k < 3; k++) for (const zz of [-G.wheelW * 0.35, G.wheelW * 0.35]) {
        const sp = new THREE.Mesh(spokeG, MAT.frame); sp.rotation.z = (k * Math.PI) / 3; sp.position.z = zz; spin.add(sp);
      }
      w.add(spin);
      w.position.z = i % 2 === 0 ? -G.halfTrack : G.halfTrack;
      this.wheels.push(w); r.add(w);
    }
    // belly lift carriage (moves with the lift travel) and its four screws
    this.carriage = new THREE.Group();
    this.carriage.add(box(MAT.dark, 4.6, 0.22, 2.2, 0, -0.11, 0));
    for (const x of [-1.6, 1.6]) this.carriage.add(box(MAT.orange, 0.5, 0.25, 0.5, x, -0.33, 0)); // pin housings
    r.add(this.carriage);
    for (const x of [-2.0, 2.0]) for (const z of [-0.95, 0.95]) {
      const sc = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.06, 1, 8), MAT.frame); sc.position.set(x, 0, z); this.screws.push(sc); r.add(sc);
    }
    // sensor mast: LiDAR puck, stereo camera bar, Earth-pointing antenna
    const mx = L / 2 - 0.4, top = yD + tD;
    r.add(box(MAT.frame, 0.14, 1.9, 0.14, mx, top + 0.95, -1.6));
    const lid = new THREE.Mesh(new THREE.CylinderGeometry(0.16, 0.16, 0.22, 20), MAT.dark); lid.position.set(mx, top + 2.0, -1.6); r.add(lid);
    r.add(box(MAT.dark, 0.16, 0.14, 0.9, mx + 0.05, top + 1.7, -1.6));
    const dish = new THREE.Mesh(new THREE.SphereGeometry(0.55, 20, 8, 0, Math.PI * 2, 0, 0.9), MAT.white);
    dish.position.set(-1.6, top + 1.6, 1.5); dish.rotation.x = -1.2; dish.castShadow = true; r.add(dish);
    r.add(box(MAT.frame, 0.1, 1.2, 0.1, -1.6, top + 0.6, 1.5));
    // amber status beacon on the mast and two red tail markers (always on: they bloom in the dark)
    const bg = new THREE.SphereGeometry(0.07, 10, 8);
    const beacon = new THREE.Mesh(bg, MAT.beacon); beacon.position.set(mx, top + 2.18, -1.6); r.add(beacon);
    for (const z of [-1.9, 1.9]) { const t = new THREE.Mesh(bg, MAT.beacon); t.position.set(-L / 2 - 0.05, yD + 0.15, z); r.add(t); }
    // headlights
    for (const z of [-1.9, 1.9]) { const l = box(MAT.lamp, 0.06, 0.18, 0.36, L / 2 + 0.03, yD + 0.15, z); l.castShadow = false; this.lamps.push(l); r.add(l); }
    this.headlight = new THREE.SpotLight(0xfff1d8, 0, 90, 0.55, 0.45, 1.2);
    this.headlight.position.set(L / 2 + 0.2, yD + 0.2, 0);
    this.headlight.target.position.set(L / 2 + 20, 0, 0);
    r.add(this.headlight, this.headlight.target);
  }

  /** World-space ground contact of wheel i (call after update). */
  contact(i: number, out: THREE.Vector3): THREE.Vector3 {
    const w = this.wheels[i]!;
    return out.set(w.position.x, w.position.y - G.wheelR, w.position.z).applyMatrix4(this.root.matrixWorld);
  }

  /** Poses the model from a (blended) frame. Allocation free. */
  update(f: Float64Array, night: boolean): void {
    const r = this.root;
    r.position.set(f[F.x]!, f[F.y]!, f[F.z]!);
    r.quaternion.set(f[F.qx]!, f[F.qy]!, f[F.qz]!, f[F.qw]!);
    for (let i = 0; i < 6; i++) {
      const w = this.wheels[i]!;
      w.position.x = f[F.wheel + 2 * i]!; w.position.y = f[F.wheel + 2 * i + 1]!;
      w.children[0]!.rotation.z = -f[F.spin + i]!;
    }
    const prx = G.rockerPivotX, pry = G.rockerPivotY;
    for (let s = 0; s < 2; s++) {
      const z = (s === 0 ? -1 : 1) * G.linkZ;
      const fx = f[F.wheel + 2 * s]!, fy = f[F.wheel + 2 * s + 1]!;
      const bx = f[F.piv + 2 * s]!, by = f[F.piv + 2 * s + 1]!;
      beam(this.rockers[2 * s]!, prx, pry, z, fx, fy, z);
      beam(this.rockers[2 * s + 1]!, prx, pry, z, bx, by, z);
      const mx = f[F.wheel + 2 * (2 + s)]!, my = f[F.wheel + 2 * (2 + s) + 1]!, rx = f[F.wheel + 2 * (4 + s)]!, ry = f[F.wheel + 2 * (4 + s) + 1]!;
      beam(this.bogies[3 * s]!, bx, by, z, mx, my, z);
      beam(this.bogies[3 * s + 1]!, bx, by, z, rx, ry, z);
      this.bogies[3 * s + 2]!.position.set(bx, by, z);
    }
    const s = f[F.lift]!, cy = G.deckUnderY - s;
    this.carriage.position.y = cy;
    for (const sc of this.screws) { sc.position.y = (G.deckUnderY + cy) / 2; sc.scale.y = Math.max(0.05, s + 0.3); }
    this.headlight.intensity = night ? 900 : 0;
    for (const l of this.lamps) l.visible = night;
    r.updateMatrixWorld();
  }
}

/** Cargo meshes by type, posed from the frame. */
export class CargoModels {
  readonly root = new THREE.Group();
  private readonly items: THREE.Object3D[] = [];

  constructor(sc: StaticScene) {
    for (const c of sc.cargo.slice(0, MAX_CARGO)) {
      const o = cargoMesh(c.type);
      o.name = c.id;
      this.items.push(o); this.root.add(o);
    }
  }

  update(f: Float64Array): void {
    const n = Math.min(this.items.length, f[F.nCargo]!);
    for (let k = 0; k < this.items.length; k++) {
      const o = this.items[k]!;
      if (k >= n) { o.visible = false; continue; }
      const b = F.cargo + k * CARGO_STRIDE;
      o.visible = f[b + 4] !== 2; // berthed modules are inside the habitat
      o.position.set(f[b]!, f[b + 1]!, f[b + 2]!);
      o.rotation.set(0, f[b + 3]!, 0);
    }
  }
}

function cargoMesh(type: string): THREE.Object3D {
  const T = CARGO_TYPES[type];
  const g = new THREE.Group();
  if (!T) return g;
  const body = std(T.color, 0.55, 0.15);
  if (T.shape === 'cylinder') {
    const L = T.length, R = T.radius;
    const c = cylX(body, R, L - 1.2, 40); g.add(c);
    for (const s of [-1, 1]) {
      const dome = new THREE.Mesh(new THREE.SphereGeometry(R, 32, 12, 0, Math.PI * 2, 0, Math.PI / 2), body);
      dome.scale.set(1, 0.4, 1); dome.rotation.z = -s * Math.PI / 2; dome.position.x = s * (L / 2 - 0.6); dome.castShadow = true; g.add(dome);
    }
    for (const x of [-L / 2 + 0.9, -L / 6, L / 6, L / 2 - 0.9]) { const ring = cylX(MAT.frame, R + 0.04, 0.25, 40); ring.position.x = x; g.add(ring); }
    // berthing collar on the leading end, spine pad on top
    const collar = cylX(MAT.dark, 0.9, 0.4, 24); collar.position.x = L / 2 - 0.1; g.add(collar);
    g.add(box(MAT.orange, 1.2, 0.08, 0.5, 0, R + 0.03, 0));
    // skids
    for (const z of [-0.9, 0.9]) g.add(box(MAT.frame, L - 2, 0.12, 0.18, 0, -R - 0.04, z));
  } else if (T.shape === 'box' || T.shape === 'podrack') {
    const L = T.length, H = T.height, Wd = T.width;
    if (T.shape === 'box') {
      g.add(box(body, L, H, Wd, 0, 0, 0));
      for (let x = -L / 2 + 0.3; x < L / 2; x += 0.6) g.add(box(body, 0.08, H * 0.92, Wd + 0.04, x, 0, 0)); // corrugation
    } else {
      g.add(box(MAT.frame, L, 0.15, Wd, 0, -H / 2 + 0.1, 0));
      for (let i = 0; i < 6; i++) for (let j = 0; j < 2; j++) for (let k = 0; k < 2; k++)
        g.add(box(body, 0.85, 1.1, 1.0, -L / 2 + 0.55 + i * 1.0, -H / 2 + 0.75 + k * 1.15, (j - 0.5) * 1.15));
    }
    // ring-adapter sled
    for (const x of [-L / 2 - 0.6, L / 2 + 0.6]) { const ring = cylX(MAT.frame, T.radius, 0.3, 32, true); ring.position.x = x; g.add(ring); }
    for (const z of [-1.0, 1.0]) g.add(box(MAT.frame, L + 1.6, 0.15, 0.2, 0, -T.radius + 0.1, z));
    g.add(box(MAT.orange, 1.2, 0.08, 0.5, 0, T.radius + 0.04, 0));
  } else {
    g.add(box(body, T.length, T.height, T.width, 0, 0, 0));
    g.add(box(MAT.frame, 0.2, 0.2, 0.2, 0, T.height / 2 + 0.1, 0));
  }
  g.traverse((o) => { if ((o as THREE.Mesh).isMesh) { o.castShadow = true; o.receiveShadow = true; } });
  return g;
}

const PORT_COLORS = [0x555555, 0xffc400, 0xff7a00, 0x2f7dff, 0x2fd4ff, 0x3ddc84];

/** Habitat with its berthing ports and vestibules, the power dock with its sun-tracking arrays, relay mast, lander. */
export class SiteModels {
  readonly root = new THREE.Group();
  private readonly portRings: THREE.Mesh[] = [];
  private readonly portMats: THREE.MeshStandardMaterial[] = [];
  private readonly arrays: THREE.Group[] = [];
  private readonly lastState: number[] = [];

  constructor(sc: StaticScene, heightAt: (x: number, z: number) => number) {
    const s = sc.site;
    // habitat
    const hab = new THREE.Group();
    const hy = heightAt(s.hab.x, s.hab.z);
    hab.position.set(s.hab.x, hy, s.hab.z); hab.rotation.y = s.heading;
    hab.add(box(MAT.hab, WP.habDepth, WP.habHeight, WP.habWidth, 0, WP.habHeight / 2, 0));
    hab.add(box(MAT.white, WP.habDepth * 0.9, 0.6, WP.habWidth * 0.9, 0, WP.habHeight + 0.3, 0));
    for (let i = -2; i <= 2; i++) hab.add(box(MAT.panel, 0.1, 2.6, 3.6, WP.habDepth / 2 + 0.05, WP.habHeight * 0.65, i * 5));
    for (let i = -2; i <= 2; i++) hab.add(box(MAT.window, 0.12, 0.5, 2.2, -WP.habDepth / 2 - 0.05, WP.habHeight * 0.55, i * 5)); // lit portholes on the back face
    this.root.add(hab);
    // ports: collar ring at the port centre, vestibule tube back to the face
    const P = sc.ports;
    const yaw = Math.atan2(-P.az, P.ax);
    const vestG = new THREE.CylinderGeometry(1.75, 1.75, PT.vestibuleLen, 28, 1, false); vestG.rotateZ(Math.PI / 2);
    const ringG = new THREE.TorusGeometry(1.65, 0.16, 10, 36); ringG.rotateY(Math.PI / 2);
    for (let k = 0; k < P.x.length; k++) {
      const g = new THREE.Group();
      g.position.set(P.x[k]!, P.y, P.z[k]!); g.rotation.y = yaw;
      const v = new THREE.Mesh(vestG, MAT.hab); v.position.x = PT.vestibuleLen / 2; v.castShadow = true; v.receiveShadow = true; g.add(v);
      const m = std(PORT_COLORS[0]!, 0.4, 0.3, { emissive: PORT_COLORS[0]!, emissiveIntensity: 1.6 });
      const ring = new THREE.Mesh(ringG, m); g.add(ring);
      this.portRings.push(ring); this.portMats.push(m); this.lastState.push(-1);
      this.root.add(g);
    }
    // power dock: pad slab, coupler post, two sun-tracking array masts
    const dz = s.flat.find((f) => f.id === 'dock');
    const dy = heightAt(s.dock.x, s.dock.z);
    const slab = new THREE.Mesh(new THREE.CylinderGeometry(dz ? Math.min(dz.r * 0.6, 9) : 7, dz ? Math.min(dz.r * 0.6, 9) + 0.3 : 7.3, 0.12, 40), std(0x9d9a94, 0.9));
    slab.position.set(s.dock.x, dy + 0.02, s.dock.z); slab.receiveShadow = true; this.root.add(slab);
    for (const m of s.dockMasts) {
      const g = new THREE.Group();
      const my = heightAt(m.x, m.z);
      g.position.set(m.x, my, m.z);
      g.add(box(MAT.frame, 0.4, 7, 0.4, 0, 3.5, 0));
      const arr = new THREE.Group(); arr.position.y = 7.2;
      arr.add(box(MAT.panel, 0.08, 5.5, 9, 0, 0, 0));
      arr.add(box(MAT.frame, 0.12, 5.7, 0.12, -0.08, 0, 0));
      g.add(arr); this.arrays.push(arr);
      this.root.add(g);
    }
    // comms relay mast with a dish toward Earth
    const ry = heightAt(s.relay.x, s.relay.z);
    const relay = new THREE.Group(); relay.position.set(s.relay.x, ry, s.relay.z);
    relay.add(box(MAT.frame, 0.5, 14, 0.5, 0, 7, 0));
    const rd = new THREE.Mesh(new THREE.SphereGeometry(1.4, 20, 8, 0, Math.PI * 2, 0, 0.9), MAT.white);
    rd.position.y = 14.4; rd.rotation.x = -1.35; rd.castShadow = true; relay.add(rd);
    this.root.add(relay);
    // lander on the pad
    const py = heightAt(s.pad.x, s.pad.z);
    const lander = new THREE.Group(); lander.position.set(s.pad.x, py, s.pad.z);
    const body = new THREE.Mesh(new THREE.CylinderGeometry(3.2, 3.6, 5, 8), MAT.gold); body.position.y = 4.5; body.castShadow = true; lander.add(body);
    const top = new THREE.Mesh(new THREE.CylinderGeometry(2.2, 3.2, 2.2, 8), MAT.white); top.position.y = 8.1; top.castShadow = true; lander.add(top);
    for (let k = 0; k < 4; k++) {
      const a = (k * Math.PI) / 2 + Math.PI / 4, lg = box(MAT.frame, 1, 0.25, 0.25);
      beam(lg, Math.cos(a) * 2.8, 3.5, Math.sin(a) * 2.8, Math.cos(a) * 6, 0.2, Math.sin(a) * 6); lander.add(lg);
      const foot = new THREE.Mesh(new THREE.CylinderGeometry(0.7, 0.8, 0.2, 12), MAT.frame); foot.position.set(Math.cos(a) * 6, 0.1, Math.sin(a) * 6); lander.add(foot);
    }
    for (let k = 0; k < 4; k++) { const a = (k * Math.PI) / 2; const nl = new THREE.Mesh(new THREE.SphereGeometry(0.12, 10, 8), MAT.beacon); nl.position.set(Math.cos(a) * 2.3, 9.3, Math.sin(a) * 2.3); lander.add(nl); }
    this.root.add(lander);
  }

  update(f: Float64Array): void {
    for (let k = 0; k < this.portRings.length; k++) {
      const st = f[F.port + k]! | 0;
      if (st === this.lastState[k]) continue;
      this.lastState[k] = st;
      const c = PORT_COLORS[st] ?? PORT_COLORS[0]!;
      this.portMats[k]!.color.setHex(c); this.portMats[k]!.emissive.setHex(c);
    }
    // arrays track the sun in azimuth: panel normal (+x local) toward the sun
    const az = f[F.mast]!;
    for (const a of this.arrays) a.rotation.y = Math.atan2(Math.cos(az), Math.sin(az));
  }
}

export class ScoutModel {
  readonly root = new THREE.Group();
  constructor() {
    const r = this.root;
    r.add(box(MAT.white, 1.2, 0.35, 0.8, 0, 0.55, 0));
    r.add(box(MAT.panel, 1.0, 0.04, 0.7, 0, 0.75, 0));
    r.add(box(MAT.frame, 0.06, 0.5, 0.06, 0.45, 0.95, 0));
    r.add(box(MAT.dark, 0.14, 0.1, 0.2, 0.47, 1.2, 0));
    const wg = new THREE.CylinderGeometry(0.2, 0.2, 0.14, 14); wg.rotateX(Math.PI / 2);
    for (const x of [-0.45, 0, 0.45]) for (const z of [-0.47, 0.47]) { const w = new THREE.Mesh(wg, MAT.dark); w.position.set(x, 0.2, z); w.castShadow = true; r.add(w); }
  }
  update(f: Float64Array): void {
    this.root.position.set(f[F.scout]!, f[F.scout + 1]!, f[F.scout + 2]!);
    this.root.rotation.set(0, f[F.scout + 3]!, 0);
  }
}

/** Height of the carried-module axis above the parked one (for overlays). */
export const LIFT_AXIS = LIFT_DERIVED.axisParked.value;
