// Procedural models built from the same parameters the physics uses (wheel stations, pivots, deck height, cargo
// sizes, habitat and port geometry), so what is drawn is what is simulated. Low draw-call counts: shared geometries
// and materials, no textures except two small canvases.
import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import { CARGO_TYPES } from '../../params/cargo.ts';
import { G, L as LV, LIFT_DERIVED, P as PT } from '../../params/vehicle.ts';
import { CARGO_PARAMS } from '../../params/cargo.ts';
import { W as WP } from '../../params/world.ts';
import { F, MAX_CARGO, CARGO_STRIDE } from '../worker/frame.ts';
import type { StaticScene } from '../worker/protocol.ts';
import { CadRover } from './cadRover.ts';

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
  window: std(0x221a10, 0.3, 0.1, { emissive: 0xffb060, emissiveIntensity: 4 }),
};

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
MAT.panel.roughness = 0.2; MAT.panel.metalness = 0.85; MAT.panel.envMapIntensity = 1.6;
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

// ---------------------------------------------------------------------------------------------- VEX + Pi 4 look
// The full-scale rover is drawn as the team's prototype grown 8.16x (cad/fusion/vex, AEGIS_VEX_1_1): perforated
// aluminium C-channel frame on the 0.5 in grid, printed PLA rocker/bogie links with bearing bosses, V5 motors in pods
// on the driven wheels, V5 Brain + battery + radio on the rear deck, Pi 4 + EXP Brain + power bank on the front deck,
// one camera on the nose, three range sensors (left, right, rear), smart cables along the arms. No LiDAR.
// Geometry stations (wheels, pivots, deck height, link plane) stay the physics' own, so what is drawn is what is
// simulated; only the dressing follows the CAD.
const PITCH = 0.0127 * 8.16; // VEX hole grid at full scale (m)

/** Square-hole perforation (alpha) for the C-channels: one hole per tile, UVs are in grid pitches. */
function perfTexture(): THREE.CanvasTexture | null {
  return canvasTex(64, 64, (g) => {
    g.fillStyle = '#fff'; g.fillRect(0, 0, 64, 64);
    g.fillStyle = '#000'; g.fillRect(20, 20, 24, 24);
  }, false);
}
const perf = perfTexture();
const VMAT = {
  alu: std(0xc9ccd0, 0.34, 0.9, { alphaTest: 0.5, side: THREE.DoubleSide }),
  aluSolid: std(0xc9ccd0, 0.34, 0.9),
  plaBlue: std(0x2f6fa8, 0.5, 0.05),
  plaOrange: std(0xe8621a, 0.5, 0.05),
  plaYellow: std(0xe8b820, 0.45, 0.05),
  v5: std(0x1b1c1f, 0.45, 0.2),
  v5Grey: std(0x5a5e66, 0.5, 0.3),
  screen: std(0x0b1830, 0.15, 0.2, { emissive: 0x2a5fb0, emissiveIntensity: 0.9 }),
  pcb: std(0x15703e, 0.45, 0.1),
  pin: std(0xd4af37, 0.25, 1.0),
  steel: std(0x9aa0a8, 0.3, 0.95),
  cable: std(0x0e0e10, 0.32, 0.0),
  cableRed: std(0x8a1414, 0.35, 0.0),
  cableGrey: std(0x8c9096, 0.4, 0.0),
  lens: std(0x05070a, 0.05, 0.9),
  ledG: new THREE.MeshBasicMaterial({ color: new THREE.Color(0.4, 5, 0.8) }),
  ledR: new THREE.MeshBasicMaterial({ color: new THREE.Color(6, 0.3, 0.2) }),
  rubber: std(0x18181a, 0.85, 0.0),
};
if (perf) { VMAT.alu.alphaMap = perf; VMAT.alu.map = grime; }
if (rough) { VMAT.alu.roughnessMap = rough; VMAT.aluSolid.roughnessMap = rough; }
for (const m of [VMAT.plaBlue, VMAT.plaOrange, VMAT.plaYellow, VMAT.v5]) if (grime) m.map = grime;

/** Box with world-scaled planar UVs (one UV unit = one VEX pitch) so the hole grid never stretches. */
function gridBox(sx: number, sy: number, sz: number): THREE.BoxGeometry {
  const g = new THREE.BoxGeometry(sx, sy, sz);
  const p = g.attributes.position!, n = g.attributes.normal!, uv = g.attributes.uv!;
  for (let i = 0; i < p.count; i++) {
    const ax = Math.abs(n.getX(i)), ay = Math.abs(n.getY(i));
    const x = p.getX(i) + sx / 2 + PITCH / 2, y = p.getY(i) + sy / 2 + PITCH / 2, z = p.getZ(i) + sz / 2 + PITCH / 2;
    if (ax > 0.5) uv.setXY(i, z / PITCH, y / PITCH);
    else if (ay > 0.5) uv.setXY(i, x / PITCH, z / PITCH);
    else uv.setXY(i, x / PITCH, y / PITCH);
  }
  return g;
}
/** Bake a group of static leaf meshes into one mesh per material (fewer draw calls, and fewer again in every shadow cascade). */
function bakeByMaterial(g: THREE.Group): [THREE.BufferGeometry, THREE.Material][] {
  const by = new Map<THREE.Material, THREE.BufferGeometry[]>();
  g.updateMatrix(); g.updateMatrixWorld(true);
  const inv = new THREE.Matrix4().copy(g.matrixWorld).invert();
  for (const c of g.children) {
    const m = c as THREE.Mesh;
    const geo = m.geometry.clone().applyMatrix4(new THREE.Matrix4().multiplyMatrices(inv, m.matrixWorld));
    for (const k of Object.keys(geo.attributes)) if (k !== 'position' && k !== 'normal' && k !== 'uv') geo.deleteAttribute(k);
    const mat = m.material as THREE.Material;
    by.set(mat, [...(by.get(mat) ?? []), geo]);
  }
  // rounded boxes are non-indexed, primitives are indexed: mergeGeometries needs one kind per set
  return [...by].map(([mat, gs]) => {
    const mixed = gs.some((x) => x.index) && gs.some((x) => !x.index);
    return [mergeGeometries(mixed ? gs.map((x) => (x.index ? x.toNonIndexed() : x)) : gs)!, mat];
  });
}
/** Replace a static group's leaf meshes with one baked mesh per material, in place. */
function bakeInPlace(g: THREE.Group, receive = true): THREE.Group {
  const baked = bakeByMaterial(g);
  g.clear();
  for (const [bg, bm] of baked) { const m = new THREE.Mesh(bg, bm); m.castShadow = !(bm instanceof THREE.MeshBasicMaterial); m.receiveShadow = receive; g.add(m); }
  return g;
}
const mesh = (g: THREE.BufferGeometry, m: THREE.Material, x = 0, y = 0, z = 0): THREE.Mesh => {
  const o = new THREE.Mesh(g, m); o.position.set(x, y, z); o.castShadow = true; o.receiveShadow = true; return o;
};
/** VEX C-channel along x: web (perforated) + two flanges; `up` puts the web on top (cross rails) or the side. */
function cChannel(len: number, w: number, d: number, webTop: boolean): THREE.Group {
  const g = new THREE.Group(), t = 0.016 * 8.16 * 0.8;
  if (webTop) {
    g.add(mesh(gridBox(len, t, w), VMAT.alu, 0, d / 2 - t / 2, 0));
    for (const s of [-1, 1]) g.add(mesh(gridBox(len, d, t), VMAT.alu, 0, 0, s * (w / 2 - t / 2)));
  } else {
    g.add(mesh(gridBox(len, w, t), VMAT.alu, 0, 0, 0));
    for (const s of [-1, 1]) g.add(mesh(gridBox(len, t, d), VMAT.alu, 0, s * (w / 2 - t / 2), d / 2));
  }
  return g;
}

const CYLZ = (() => { const g = new THREE.CylinderGeometry(1, 1, 1, 28); g.rotateX(Math.PI / 2); return g; })();
const CYLX = (() => { const g = new THREE.CylinderGeometry(1, 1, 1, 12); g.rotateZ(Math.PI / 2); return g; })();
const CYLY = new THREE.CylinderGeometry(1, 1, 1, 24);
const cylY = (m: THREE.Material, r: number, len: number, x = 0, y = 0, z = 0): THREE.Mesh => { const o = mesh(CYLY, m, x, y, z); o.scale.set(r, len, r); return o; };
const cylZ = (m: THREE.Material, r: number, len: number, x = 0, y = 0, z = 0): THREE.Mesh => { const o = mesh(CYLZ, m, x, y, z); o.scale.set(r, r, len); return o; };

/** One printed link: flat beam, a bearing boss at each end and a smart cable running alongside. */
class Link {
  readonly beam: THREE.Mesh; readonly a: THREE.Mesh; readonly b: THREE.Mesh; readonly ra: THREE.Mesh; readonly rb: THREE.Mesh;
  constructor(parent: THREE.Object3D, mat: THREE.Material, h: number, t: number, boss: number) {
    this.beam = box(mat, 1, h, t);
    this.a = cylZ(mat, boss, t * 1.25); this.b = cylZ(mat, boss, t * 1.25);
    this.ra = cylZ(VMAT.v5, boss * 0.55, t * 1.4); this.rb = cylZ(VMAT.v5, boss * 0.55, t * 1.4); // 608 bearings
    parent.add(this.beam, this.a, this.b, this.ra, this.rb);
  }
  pose(ax: number, ay: number, bx: number, by: number, z: number): void {
    beam(this.beam, ax, ay, z, bx, by, z);
    this.a.position.set(ax, ay, z); this.ra.position.set(ax, ay, z);
    this.b.position.set(bx, by, z); this.rb.position.set(bx, by, z);
  }
}

const SCREW_LEAD = 0.11; // m per revolution at full scale (about 8 turns over the stroke) [ASSUMED]
const SCREW_MAT = std(0x9aa0a8, 0.3, 0.95);
{
  const t = canvasTex(8, 64, (g) => { g.fillStyle = '#d0d4da'; g.fillRect(0, 0, 8, 64); g.fillStyle = '#5a5e66'; for (let y = 0; y < 64; y += 8) g.fillRect(0, y, 8, 3); }, true);
  if (t) { t.repeat.set(1, 6); SCREW_MAT.map = t; }
}

export class RoverModel {
  readonly root = new THREE.Group();
  /** procedural stand-in (low tier, and until the CAD model has loaded) */
  private readonly proc = new THREE.Group();
  /** the team's CAD (public/models/aegis_vex), shown on tiers with the post chain */
  readonly cad = new CadRover();
  private wantCad = true;
  private readonly wheels: THREE.Group[] = [];
  private readonly links: Link[] = [];          // per side: rocker front, rocker rear, bogie mid, bogie rear
  private readonly motors: THREE.Group[] = [];  // driven wheels 0,1,4,5
  private readonly axles: THREE.Mesh[] = [];
  private readonly cables: THREE.Mesh[] = [];   // per side: front motor -> pivot, rear motor -> bogie pivot, bogie -> pivot
  private readonly carriage: THREE.Group;
  private readonly screws: THREE.Mesh[] = [];
  readonly headlight: THREE.SpotLight;
  private readonly lamps: THREE.Mesh[] = [];
  private diffBar: THREE.Group | null = null;

  constructor() {
    const r = this.proc;
    this.root.add(this.proc, this.cad.root);
    this.cad.root.visible = false;
    if (typeof document !== 'undefined') void this.cad.load().then(() => this.setDetail(this.wantCad));
    const L = G.bodyLength, Wd = G.bodyWidth, yD = G.deckUnderY, tD = G.deckThick, zF = G.sideFrameZ;
    const top = yD + tD;
    // ---- frame: two 5x side channels standing on edge, 2x cross channels on top, corner gussets
    for (const s of [-1, 1]) {
      const sr = cChannel(L, tD, 0.12, false); sr.position.set(0, yD + tD / 2, s * (Wd / 2 - 0.06)); if (s < 0) sr.rotation.y = Math.PI; r.add(sr);
    }
    const nCross = 7;
    for (let i = 0; i < nCross; i++) {
      const x = -L / 2 + 0.12 + (i * (L - 0.24)) / (nCross - 1);
      const cr = cChannel(Wd, 0.21, 0.11, true); cr.rotation.y = Math.PI / 2; cr.position.set(x, top - 0.055, 0); r.add(cr);
    }
    for (const sx of [-1, 1]) for (const sz of [-1, 1]) r.add(box(VMAT.aluSolid, 0.55, 0.02, 0.55, sx * (L / 2 - 0.28), top + 0.01, sz * (Wd / 2 - 0.28)));
    // printed deck trays (front and rear) and their screws on the grid
    r.add(box(VMAT.plaBlue, 1.5, 0.04, Wd - 0.5, 1.4, top + 0.02, 0));
    r.add(box(VMAT.plaBlue, 1.5, 0.04, Wd - 0.5, -1.4, top + 0.02, 0));
    const headG = new THREE.CylinderGeometry(0.035, 0.035, 0.02, 6);
    for (let i = 0; i < nCross; i++) for (const s of [-1, 1]) for (const k of [-1, 1]) {
      const x = -L / 2 + 0.12 + (i * (L - 0.24)) / (nCross - 1) + k * PITCH * 0.6;
      const h = mesh(headG, VMAT.steel, x, top + 0.05, s * (Wd / 2 - 0.06)); r.add(h);
    }
    // ---- gantry posts from the deck to the rocker pivots (2x channels + gussets), pivot bosses
    for (const s of [-1, 1]) {
      const z = s * zF, hgt = yD - G.rockerPivotY + 0.2;
      for (const dx of [-0.16, 0.16]) {
        const post = cChannel(hgt, 0.21, 0.11, true); post.rotation.z = Math.PI / 2; post.position.set(G.rockerPivotX + dx, (yD + G.rockerPivotY) / 2, z); r.add(post);
      }
      const br1 = box(VMAT.aluSolid, 1, 0.12, 0.08); beam(br1, G.rockerPivotX, G.rockerPivotY + 0.7, z, L / 2 - 0.25, yD, z); r.add(br1);
      const br2 = box(VMAT.aluSolid, 1, 0.12, 0.08); beam(br2, G.rockerPivotX, G.rockerPivotY + 0.7, z, -L / 2 + 0.25, yD, z); r.add(br2);
      r.add(cylZ(VMAT.plaBlue, 0.3, 0.3, G.rockerPivotX, G.rockerPivotY, z));
      r.add(cylZ(VMAT.steel, 0.07, 0.6, G.rockerPivotX, G.rockerPivotY, z));
      // cable bundle down the post to the deck
      const cb = mesh(CYLX, VMAT.cable); beam(cb, G.rockerPivotX + 0.26, G.rockerPivotY + 0.3, z + s * 0.12, G.rockerPivotX + 0.26, top, z + s * 0.12); cb.scale.y = cb.scale.z = 0.045; r.add(cb);
    }
    // ---- differential: yellow printed rocker bar on a bridge across the deck, tie rods to the posts
    r.add(box(VMAT.plaYellow, 0.2, 0.5, 0.22, -0.1, top + 0.25, -Wd / 2 + 0.5));
    r.add(box(VMAT.plaYellow, 0.2, 0.5, 0.22, -0.1, top + 0.25, Wd / 2 - 0.5));
    r.add(box(VMAT.plaYellow, 0.22, 0.1, Wd - 0.9, -0.1, top + 0.55, 0));
    r.add(cylZ(VMAT.v5, 0.12, 0.3, -0.1, top + 0.6, 0));
    // the differential bar seesaws with the rockers (F.rho), pivoting on its centre post
    this.diffBar = new THREE.Group(); this.diffBar.position.set(-0.3, top + 0.62, 0);
    this.diffBar.add(box(VMAT.plaYellow, 0.14, 0.14, 2 * zF - 0.2, 0, 0, 0)); r.add(this.diffBar);
    for (const s of [-1, 1]) {
      const rod = box(VMAT.plaYellow, 1, 0.09, 0.09); beam(rod, -0.3, top + 0.62, s * (zF - 0.1), -0.1, yD - 0.2, s * zF); r.add(rod);
      const ball = new THREE.Mesh(new THREE.SphereGeometry(0.07, 14, 10), VMAT.steel); ball.position.set(-0.3, top + 0.62, s * (zF - 0.1)); r.add(ball);
    }
    // ---- rocker and bogie links (posed every frame)
    for (let s = 0; s < 2; s++) {
      this.links.push(new Link(r, VMAT.plaBlue, 0.34, 0.2, 0.22), new Link(r, VMAT.plaBlue, 0.3, 0.2, 0.2),
        new Link(r, VMAT.plaOrange, 0.28, 0.18, 0.18), new Link(r, VMAT.plaOrange, 0.28, 0.18, 0.18));
      for (let k = 0; k < 3; k++) { const c = mesh(CYLX, VMAT.cable); c.scale.y = c.scale.z = 0.04; this.cables.push(c); r.add(c); }
    }
    // ---- wheels: 4 in VEX traction wheel look (grey hub, spokes, treaded tyre); axle stub to the link plane
    // VEX traction tyre: a black rubber core with 30 raised tread bars (real silhouette, not a texture)
    const treadD = 0.035, core = G.wheelR - treadD;
    const tyreG = new THREE.CylinderGeometry(core, core, G.wheelW * 0.96, 60, 1, false); tyreG.rotateX(Math.PI / 2);
    const bars: THREE.BufferGeometry[] = [];
    for (let k = 0; k < 30; k++) {
      const a = (k / 30) * Math.PI * 2, b = new THREE.BoxGeometry(treadD * 1.4, 0.05, G.wheelW * 0.9);
      b.translate(core + treadD * 0.45, 0, 0); b.rotateZ(a); bars.push(b);
    }
    const barsG = mergeGeometries(bars)!;
    const rimG = new THREE.TorusGeometry(G.wheelR - 0.03, 0.04, 8, 48);
    const discG = new THREE.CylinderGeometry(G.wheelR - 0.06, G.wheelR - 0.06, 0.04, 40); discG.rotateX(Math.PI / 2);
    const hubG = new THREE.CylinderGeometry(0.16, 0.16, G.wheelW * 1.05, 6); hubG.rotateX(Math.PI / 2);
    const spokeG = new THREE.BoxGeometry(G.wheelR * 1.8, 0.06, 0.05);
    let baked: [THREE.BufferGeometry, THREE.Material][] | undefined;
    for (let i = 0; i < 6; i++) {
      const w = new THREE.Group();
      const spin = new THREE.Group(); spin.name = 'spin';
      const ty = new THREE.Mesh(tyreG, VMAT.rubber); ty.castShadow = true; spin.add(ty);
      const tb = new THREE.Mesh(barsG, VMAT.rubber); tb.castShadow = true; spin.add(tb);
      for (const zz of [-G.wheelW / 2, G.wheelW / 2]) { const rim = new THREE.Mesh(rimG, VMAT.v5Grey); rim.position.z = zz; rim.castShadow = true; spin.add(rim); }
      const disc = new THREE.Mesh(discG, VMAT.v5); disc.castShadow = true; spin.add(disc);
      spin.add(mesh(hubG, VMAT.v5Grey));
      for (let k = 0; k < 5; k++) for (const zz of [-G.wheelW * 0.3, G.wheelW * 0.3]) {
        const sp = new THREE.Mesh(spokeG, VMAT.v5Grey); sp.rotation.z = (k * Math.PI) / 5; sp.position.z = zz; sp.castShadow = true; spin.add(sp);
      }
      // the spin group never changes shape: bake its 16 parts into 3 meshes, shared by all six wheels
      baked ??= bakeByMaterial(spin);
      spin.clear();
      for (const [bg, bm] of baked) { const bmesh = new THREE.Mesh(bg, bm); bmesh.castShadow = true; spin.add(bmesh); }
      w.add(spin);
      w.position.z = i % 2 === 0 ? -G.halfTrack : G.halfTrack;
      this.wheels.push(w); r.add(w);
      const ax = cylZ(VMAT.steel, 0.05, 1); this.axles.push(ax); r.add(ax);
      if (i === 2 || i === 3) continue;
      // V5 motor pod outboard of the link (motor body, cap, cartridge ring, port + cable stub)
      const m = new THREE.Group();
      m.add(box(VMAT.plaBlue, 0.62, 0.62, 0.12, 0, 0, 0));
      m.add(box(VMAT.v5, 0.47, 0.6, 0.27, 0, 0, 0.19));
      m.add(cylZ(VMAT.v5Grey, 0.2, 0.06, 0, 0, 0.34));
      m.add(box(VMAT.ledR, 0.05, 0.03, 0.02, 0.15, 0.24, 0.33));
      this.motors.push(m); r.add(m);
    }
    // ---- belly lift carriage (moves with the lift travel) and its four screws
    this.carriage = new THREE.Group();
    // plate underside at cy (= pad top at engagement), so it hides in the deck when retracted; pins at the sim pitch
    this.carriage.add(box(VMAT.v5, 4.6, 0.22, 2.2, 0, 0.11, 0));
    for (const x of [-LV.pinPitch / 2, LV.pinPitch / 2]) {
      const pin = new THREE.Mesh(new THREE.CylinderGeometry(LV.pinDia / 2, LV.pinDia / 2, 0.2, 16), VMAT.steel);
      pin.position.set(x, -0.1, 0); pin.castShadow = true; this.carriage.add(pin);
      this.carriage.add(box(VMAT.plaOrange, 0.42, 0.06, 0.42, x, -0.03, 0));
    }
    r.add(this.carriage);
    for (const x of [-2.0, 2.0]) for (const z of [-0.95, 0.95]) {
      // fixed-length lead screws from the deck to below full stroke; they turn with the lift (striped so it reads)
      const len = LV.stroke + 0.3, sc = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.06, len, 10, 1), SCREW_MAT);
      sc.position.set(x, G.deckUnderY - len / 2 + 0.2, z); sc.castShadow = true; this.screws.push(sc); r.add(sc);
    }
    // ---- rear deck: V5 Brain (screen up), V5 battery in velcro straps, V5 radio
    r.add(box(VMAT.v5, 1.14, 0.26, 0.82, -1.5, top + 0.17, -0.6));
    r.add(box(VMAT.screen, 0.78, 0.02, 0.52, -1.52, top + 0.31, -0.6));
    for (let k = 0; k < 10; k++) r.add(box(VMAT.v5Grey, 0.06, 0.05, 0.04, -1.98 + k * 0.1, top + 0.2, -0.6 - 0.43));
    r.add(box(VMAT.v5, 1.32, 0.25, 0.38, -1.5, top + 0.165, 0.75));
    r.add(box(VMAT.cableRed, 0.04, 0.26, 0.4, -1.0, top + 0.17, 0.75));
    for (const x of [-1.9, -1.2]) r.add(box(VMAT.v5, 0.14, 0.28, 0.42, x, top + 0.17, 0.75));
    r.add(box(VMAT.v5, 0.3, 0.15, 0.28, -1.5, top + 0.11, 0.1));
    r.add(box(VMAT.ledG, 0.05, 0.02, 0.05, -1.58, top + 0.19, 0.04));
    // ---- front deck: Pi 4 on standoffs (heatsink, GPIO header, USB/Ethernet stack), EXP Brain, power bank
    const px = 1.3, pz = 0.0, py = top + 0.1;
    r.add(box(VMAT.pcb, 0.69, 0.015, 0.46, px, py, pz));
    for (const dx of [-0.3, 0.3]) for (const dz of [-0.2, 0.2]) r.add(box(VMAT.pin, 0.03, 0.08, 0.03, px + dx, py - 0.045, pz + dz));
    r.add(box(VMAT.aluSolid, 0.16, 0.02, 0.14, px - 0.08, py + 0.02, pz));
    for (let k = 0; k < 6; k++) r.add(box(VMAT.aluSolid, 0.16, 0.08, 0.012, px - 0.08, py + 0.06, pz - 0.06 + k * 0.024));
    r.add(box(VMAT.v5, 0.42, 0.07, 0.05, px - 0.05, py + 0.04, pz + 0.2));
    r.add(box(VMAT.pin, 0.41, 0.05, 0.03, px - 0.05, py + 0.09, pz + 0.2));
    r.add(box(VMAT.steel, 0.18, 0.12, 0.4, px + 0.27, py + 0.07, pz));
    r.add(box(VMAT.ledR, 0.02, 0.01, 0.015, px - 0.32, py + 0.012, pz - 0.18));
    r.add(box(VMAT.ledG, 0.02, 0.01, 0.015, px - 0.32, py + 0.012, pz - 0.15));
    r.add(box(VMAT.v5, 0.83, 0.23, 0.62, 1.3, top + 0.155, -1.0));
    r.add(box(VMAT.screen, 0.36, 0.02, 0.26, 1.25, top + 0.275, -1.0));
    r.add(box(VMAT.v5Grey, 0.82, 0.2, 0.53, 1.3, top + 0.14, 1.0));
    // ---- the one camera: printed mast on the nose, pitched down, CSI ribbon back to the Pi
    const cx = L / 2 - 0.12;
    r.add(box(VMAT.plaBlue, 0.12, 0.45, 0.12, cx, top + 0.225, 0));
    const cam = new THREE.Group(); cam.position.set(cx + 0.02, top + 0.5, 0); cam.rotation.z = -0.21;
    cam.add(box(VMAT.v5, 0.13, 0.26, 0.26, 0, 0, 0));
    const lens = cylZ(VMAT.lens, 0.04, 0.06, 0.08, 0, 0); lens.rotation.y = Math.PI / 2; cam.add(lens);
    r.add(cam);
    const rib = box(MAT.white, 1, 0.006, 0.13); beam(rib, cx - 0.06, top + 0.45, 0, px + 0.1, py + 0.03, 0); r.add(rib);
    // ---- three range sensors: left, right, rear (V5 Distance Sensor: black body, two lens windows)
    const ds = (x: number, z: number, yaw: number): void => {
      const g = new THREE.Group(); g.position.set(x, yD + 0.28, z); g.rotation.y = yaw;
      g.add(box(VMAT.v5, 0.19, 0.18, 0.41, 0, 0, 0));
      for (const dz of [-0.09, 0.09]) { const l = cylZ(VMAT.lens, 0.04, 0.02, 0.1, 0, dz); l.rotation.y = Math.PI / 2; g.add(l); }
      r.add(g);
    };
    ds(1.0, -Wd / 2 - 0.1, Math.PI / 2); ds(1.0, Wd / 2 + 0.1, -Math.PI / 2); ds(-L / 2 - 0.1, 0, Math.PI);
    // ---- cables on the deck: trunk along each side rail, USB arch from the Pi over the differential to the Brain
    for (const s of [-1, 1]) { const t = mesh(CYLX, VMAT.cable); beam(t, 0.9, top + 0.06, s * (Wd / 2 - 0.3), -1.0, top + 0.06, s * (Wd / 2 - 0.3)); t.scale.y = t.scale.z = 0.05; r.add(t); }
    const usbPts = [new THREE.Vector3(px + 0.36, py + 0.07, 0.1), new THREE.Vector3(0.8, top + 0.7, 0.0), new THREE.Vector3(-0.1, top + 0.85, -0.3), new THREE.Vector3(-0.9, top + 0.5, -0.6), new THREE.Vector3(-0.93, top + 0.2, -0.6)];
    r.add(mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(usbPts), 40, 0.025, 8), VMAT.cableGrey));
    const batPts = [new THREE.Vector3(-0.84, top + 0.17, 0.75), new THREE.Vector3(-0.75, top + 0.3, 0.3), new THREE.Vector3(-0.9, top + 0.25, -0.1), new THREE.Vector3(-1.0, top + 0.2, -0.2)];
    r.add(mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(batPts), 24, 0.03, 8), VMAT.cableRed));
    // ---- comms dish (Earth link) on a short mast, status beacon, tail markers, headlights
    const dish = new THREE.Mesh(new THREE.SphereGeometry(0.45, 20, 8, 0, Math.PI * 2, 0, 0.9), MAT.white);
    dish.position.set(-2.0, top + 1.2, 1.6); dish.rotation.x = -1.2; dish.castShadow = true; r.add(dish);
    r.add(box(VMAT.aluSolid, 0.08, 1.0, 0.08, -2.0, top + 0.5, 1.6));
    const bg = new THREE.SphereGeometry(0.06, 10, 8);
    const beacon = new THREE.Mesh(bg, MAT.beacon); beacon.position.set(cx, top + 0.72, 0); r.add(beacon);
    for (const z of [-1.9, 1.9]) { const t = new THREE.Mesh(bg, MAT.beacon); t.position.set(-L / 2 - 0.05, yD + 0.15, z); r.add(t); }
    for (const z of [-1.9, 1.9]) { const l = box(MAT.lamp, 0.06, 0.18, 0.36, L / 2 + 0.03, yD + 0.15, z); l.castShadow = false; this.lamps.push(l); r.add(l); }
    this.headlight = new THREE.SpotLight(0xfff1d8, 0, 90, 0.55, 0.45, 1.2);
    this.headlight.position.set(L / 2 + 0.2, yD + 0.2, 0);
    this.headlight.target.position.set(L / 2 + 20, 0, 0);
    this.root.add(this.headlight, this.headlight.target);
  }

  /** CAD model (true) or the light procedural one (false); the CAD shows once loaded. */
  setDetail(cad: boolean): void {
    this.wantCad = cad;
    const on = cad && this.cad.ready;
    this.cad.root.visible = on; this.proc.visible = !on;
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
    let mi = 0;
    for (let i = 0; i < 6; i++) {
      const w = this.wheels[i]!;
      const wx = f[F.wheel + 2 * i]!, wy = f[F.wheel + 2 * i + 1]!, sz = i % 2 === 0 ? -1 : 1;
      w.position.x = wx; w.position.y = wy;
      w.children[0]!.rotation.z = -f[F.spin + i]!;
      const ax = this.axles[i]!, z0 = sz * G.halfTrack, z1 = sz * (G.linkZ + 0.16);
      ax.position.set(wx, wy, (z0 + z1) / 2); ax.scale.z = Math.abs(z1 - z0);
      if (i === 2 || i === 3) continue;
      const m = this.motors[mi++]!;
      m.position.set(wx, wy, sz * (G.linkZ + 0.18)); m.rotation.y = sz < 0 ? Math.PI : 0;
    }
    const prx = G.rockerPivotX, pry = G.rockerPivotY;
    for (let s = 0; s < 2; s++) {
      const sz = s === 0 ? -1 : 1, z = sz * G.linkZ;
      const fx = f[F.wheel + 2 * s]!, fy = f[F.wheel + 2 * s + 1]!;
      const bx = f[F.piv + 2 * s]!, by = f[F.piv + 2 * s + 1]!;
      const mx = f[F.wheel + 2 * (2 + s)]!, my = f[F.wheel + 2 * (2 + s) + 1]!, rx = f[F.wheel + 2 * (4 + s)]!, ry = f[F.wheel + 2 * (4 + s) + 1]!;
      const L4 = this.links;
      L4[4 * s]!.pose(prx, pry, fx, fy, z);
      L4[4 * s + 1]!.pose(prx, pry, bx, by, z);
      L4[4 * s + 2]!.pose(bx, by, mx, my, z - sz * 0.2);
      L4[4 * s + 3]!.pose(bx, by, rx, ry, z - sz * 0.2);
      // smart cables ride 0.26 m above each link, outboard of it
      const cz = z + sz * 0.16, c = this.cables;
      beam(c[3 * s]!, fx, fy + 0.3, cz, prx + 0.1, pry + 0.32, cz);
      beam(c[3 * s + 1]!, rx, ry + 0.3, cz, bx, by + 0.3, cz);
      beam(c[3 * s + 2]!, bx, by + 0.3, cz, prx - 0.1, pry + 0.32, cz);
      for (let k = 0; k < 3; k++) c[3 * s + k]!.scale.y = c[3 * s + k]!.scale.z = 0.04;
    }
    if (this.diffBar) this.diffBar.rotation.x = Math.asin(0.3 * Math.sin(f[F.rho]!) / G.sideFrameZ); // 0.3 m ear lever
    const s = f[F.lift]!, cy = G.deckUnderY - s;
    this.carriage.position.y = cy;
    for (const sc of this.screws) sc.rotation.y = (s / SCREW_LEAD) * Math.PI * 2;
    this.headlight.intensity = night ? 900 : 0;
    for (const l of this.lamps) l.visible = night;
    if (this.cad.root.visible) this.cad.update(f, night, performance.now() / 1000);
    r.updateMatrixWorld();
  }
}

/** Cargo meshes by type, posed from the frame. */
export class CargoModels {
  readonly root = new THREE.Group();
  private readonly items: THREE.Object3D[] = [];
  private readonly lastPhase: number[] = [];
  private readonly settleFrom: THREE.Quaternion[] = [];
  private readonly settleT: number[] = [];
  /** cargo indices set down this frame (scene puts a dust puff under their skids) */
  readonly touchdowns: number[] = [];
  private readonly qLevel = new THREE.Quaternion(); private readonly yAxis = new THREE.Vector3(0, 1, 0);

  constructor(sc: StaticScene) {
    for (const c of sc.cargo.slice(0, MAX_CARGO)) {
      const o = cargoMesh(c.type); this.types.push(c.type);
      o.name = c.id;
      this.items.push(o); this.root.add(o);
      this.lastPhase.push(-1); this.settleFrom.push(new THREE.Quaternion()); this.settleT.push(-1);
    }
  }

  update(f: Float64Array, now = 0): void {
    const n = Math.min(this.items.length, f[F.nCargo]!);
    this.touchdowns.length = 0;
    for (let k = 0; k < this.items.length; k++) {
      const o = this.items[k]!;
      if (k >= n) { o.visible = false; continue; }
      const b = F.cargo + k * CARGO_STRIDE, ph = f[b + 4]! | 0;
      // berthed modules stay drawn at the port (the rover still straddles them while it backs out)
      o.visible = true;
      o.position.set(f[b]!, f[b + 1]!, f[b + 2]!);
      if (ph === 1 || ph === 3 || ph === 4) {
        // carried: pitches and rolls with the rover, so the 12 m module never clips the gantry on a grade
        o.quaternion.set(f[F.qx]!, f[F.qy]!, f[F.qz]!, f[F.qw]!);
        this.settleT[k] = -1;
      } else {
        this.qLevel.setFromAxisAngle(this.yAxis, f[b + 3]!);
        const was = this.lastPhase[k]!;
        if ((was === 1 || was === 3 || was === 4) && now > 0) { this.settleFrom[k]!.copy(o.quaternion); this.settleT[k] = now; if (ph === 0) this.touchdowns.push(k); }
        const t0 = this.settleT[k]!;
        if (t0 >= 0 && now - t0 < 0.4) {
          const u = (now - t0) / 0.4, e = u * u * (3 - 2 * u);
          o.quaternion.slerpQuaternions(this.settleFrom[k]!, this.qLevel, e);
        } else o.quaternion.copy(this.qLevel);
      }
      this.lastPhase[k] = ph;
    }
  }

  /** Length of cargo k (for the touchdown puff). */
  lengthOf(k: number): number { return CARGO_TYPES[this.types[k] ?? '']?.length ?? 6; }
  private readonly types: string[] = [];
}

/** Spine pad on the module top: the physics pad height, long enough for both pin sockets at the sim's pin pitch. */
function spinePad(g: THREE.Group, top: number): void {
  g.add(box(MAT.orange, LV.pinPitch + 0.9, LV.padH, 0.6, 0, top + LV.padH / 2, 0));
  for (const x of [-LV.pinPitch / 2, LV.pinPitch / 2]) {
    const s = new THREE.Mesh(new THREE.CylinderGeometry(LV.pinDia * 0.8, LV.pinDia * 0.8, 0.01, 20), MAT.dark);
    s.position.set(x, top + LV.padH + 0.004, 0); g.add(s);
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
    spinePad(g, R);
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
    // sled rails on the ground at the module's parked height (skid bottom = -(skidH + radius))
    for (const z of [-1.0, 1.0]) g.add(box(MAT.frame, CARGO_PARAMS.sledLength.value, 0.15, 0.2, 0, -(LV.skidH + T.radius) + 0.075, z));
    // spine: a beam from the container roof up to the pad the pins land in
    g.add(box(MAT.frame, LV.pinPitch + 0.6, T.radius - H / 2, 0.35, 0, (T.radius + H / 2) / 2, 0));
    spinePad(g, T.radius);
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
  private plug: THREE.Group | null = null; private couplerLed: THREE.MeshBasicMaterial | null = null;
  private dockedWas = 0; private dockT = -10;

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
    this.root.add(bakeInPlace(hab));
    // ports: collar ring at the port centre, vestibule tube back to the face
    const P = sc.ports;
    const yaw = Math.atan2(-P.az, P.ax);
    const vestG = new THREE.CylinderGeometry(1.75, 1.75, PT.vestibuleLen, 28, 1, false); vestG.rotateZ(Math.PI / 2);
    const ringG = new THREE.TorusGeometry(1.65, 0.16, 10, 36); ringG.rotateY(Math.PI / 2);
    for (let k = 0; k < P.x.length; k++) {
      const g = new THREE.Group();
      g.position.set(P.x[k]!, P.y, P.z[k]!); g.rotation.y = yaw;
      const v = new THREE.Mesh(vestG, MAT.hab); v.position.x = PT.vestibuleLen / 2; v.castShadow = true; v.receiveShadow = true; g.add(v);
      const m = std(PORT_COLORS[0]!, 0.4, 0.3, { emissive: PORT_COLORS[0]!, emissiveIntensity: 3.5 });
      const ring = new THREE.Mesh(ringG, m); g.add(ring);
      this.portRings.push(ring); this.portMats.push(m); this.lastState.push(-1);
      this.root.add(g);
    }
    // power dock: pad slab, coupler post, two sun-tracking array masts
    const dz = s.flat.find((f) => f.id === 'dock');
    const dy = heightAt(s.dock.x, s.dock.z);
    const slab = new THREE.Mesh(new THREE.CylinderGeometry(dz ? Math.min(dz.r * 0.6, 9) : 7, dz ? Math.min(dz.r * 0.6, 9) + 0.3 : 7.3, 0.12, 40), std(0x9d9a94, 0.9));
    slab.position.set(s.dock.x, dy + 0.02, s.dock.z); slab.receiveShadow = true; this.root.add(slab);
    // charge coupler: a housing on the pad centre whose plug rises to meet the rover's belly when it docks
    {
      const g = new THREE.Group(); g.position.set(s.dock.x, dy + 0.08, s.dock.z); g.rotation.y = s.heading;
      g.add(box(MAT.frame, 1.4, 0.5, 1.0, 0, 0.25, 0), box(MAT.dark, 1.0, 0.04, 0.6, 0, 0.51, 0));
      const plug = new THREE.Group();
      plug.add(cylY(MAT.frame, 0.16, 1.2, 0, 0.6, 0), cylY(MAT.gold, 0.22, 0.12, 0, 1.24, 0));
      g.add(plug); this.plug = plug;
      this.couplerLed = new THREE.MeshBasicMaterial({ color: new THREE.Color(5, 1.2, 0.1) });
      const led = new THREE.Mesh(new THREE.SphereGeometry(0.07, 10, 8), this.couplerLed); led.position.set(0.6, 0.45, 0.52); g.add(led);
      this.root.add(g);
    }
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
    // battery vault beside the dock: the night bank lives inside a regolith-bermed shelter (thermal mass + dust and
    // micrometeoroid cover), radiator fins on top, a buried cable run to each array mast and to the coupler
    const at = (o: { x: number; z: number }, dt: number, dl: number): [number, number] => [o.x + s.t.x * dt + s.l.x * dl, o.z + s.t.z * dt + s.l.z * dl];
    {
      const [vx, vz] = at(s.dock, 6, 20), vy = heightAt(vx, vz);
      const v = new THREE.Group(); v.position.set(vx, vy, vz); v.rotation.y = Math.atan2(-s.t.z, s.t.x);
      const berm = new THREE.Mesh(new THREE.CylinderGeometry(3.2, 5.2, 2.2, 28, 1), std(0x8c877e, 0.97, 0));
      berm.scale.set(1.5, 1, 1); berm.position.y = 1.0; berm.castShadow = true; berm.receiveShadow = true; v.add(berm);
      v.add(box(MAT.white, 5.0, 1.0, 3.4, 0, 2.4, 0));                     // vault lid
      for (let k = -4; k <= 4; k++) v.add(box(MAT.frame, 0.06, 0.55, 3.0, k * 0.5, 3.2, 0)); // radiator fins
      v.add(box(MAT.dark, 1.2, 1.6, 0.2, 2.6, 1.2, 1.9));                   // service hatch
      const led = new THREE.Mesh(new THREE.SphereGeometry(0.08, 8, 6), new THREE.MeshBasicMaterial({ color: new THREE.Color(0.4, 4, 0.8) }));
      led.position.set(2.6, 2.2, 2.02); v.add(led);
      this.root.add(bakeInPlace(v));
      for (const m of [...s.dockMasts, s.dock]) {                          // cable trenches (raised regolith strips)
        const tr = box(std(0x7d786f, 0.98, 0), 1, 0.08, 0.5); beam(tr, vx, heightAt(vx, vz) + 0.04, vz, m.x, heightAt(m.x, m.z) + 0.04, m.z); this.root.add(tr);
      }
    }
    // container drop-off next to the dock: a painted set-down box with corner reflector posts
    {
      const d = s.drop, ddy = heightAt(d.x, d.z), yaw = Math.atan2(-s.t.z, s.t.x);
      const g = new THREE.Group(); g.position.set(d.x, ddy + 0.03, d.z); g.rotation.y = yaw;
      const paint = std(0xd8c27a, 0.8, 0);
      // box sized for the 12.19 m module, posts clear of the rover's wheel rows (half-track 1.92 m + tyre)
      for (const sx of [-1, 1]) g.add(box(paint, 15, 0.02, 0.25, 0, 0, sx * 4.5), box(paint, 0.25, 0.02, 9, sx * 7.5, 0, 0));
      for (const sx of [-1, 1]) for (const sz of [-1, 1]) {
        g.add(box(MAT.frame, 0.12, 1.2, 0.12, sx * 7.8, 0.6, sz * 5.0));
        const cap = new THREE.Mesh(new THREE.SphereGeometry(0.1, 8, 6), MAT.beacon); cap.position.set(sx * 7.8, 1.25, sz * 5.0); g.add(cap);
      }
      this.root.add(bakeInPlace(g));
    }
    // comms relay mast with a dish toward Earth
    const ry = heightAt(s.relay.x, s.relay.z);
    const relay = new THREE.Group(); relay.position.set(s.relay.x, ry, s.relay.z);
    relay.add(box(MAT.frame, 0.5, 14, 0.5, 0, 7, 0));
    const rd = new THREE.Mesh(new THREE.SphereGeometry(1.4, 20, 8, 0, Math.PI * 2, 0, 0.9), MAT.white);
    rd.position.y = 14.4; rd.rotation.x = -1.35; rd.castShadow = true; relay.add(rd);
    this.root.add(relay);
    // ejecta berm around the pad: bulldozed regolith mounds, ~3 m high, outside the graded pad, open toward the haul road
    {
      const pz = s.flat.find((f) => f.id === 'pad'), R = (pz?.r ?? 70) + 8, road = Math.atan2(s.t.z, s.t.x);
      const g = new THREE.Group(), mound = new THREE.SphereGeometry(1, 14, 7, 0, Math.PI * 2, 0, Math.PI / 2), soil = std(0x6e6a63, 0.97, 0);
      const n = Math.round((2 * Math.PI * R) / 5);
      for (let i = 0; i < n; i++) {
        const a = (i / n) * Math.PI * 2, da = Math.atan2(Math.sin(a - road), Math.cos(a - road));
        if (Math.abs(da) < 22 / R) continue;                                  // 44 m gap for the haul road
        const x = s.pad.x + Math.cos(a) * R, z = s.pad.z + Math.sin(a) * R, w = ((i * 7919) % 13) / 13;
        const m = new THREE.Mesh(mound, soil); m.position.set(x, heightAt(x, z) - 0.4, z);
        m.scale.set(4.2 + w, 3.0 + w * 0.6, 5.5); m.rotation.y = -a; g.add(m);
      }
      this.root.add(bakeInPlace(g));
    }
    // lander on the pad
    const py = heightAt(s.lander.x, s.lander.z);
    const lander = new THREE.Group(); lander.position.set(s.lander.x, py, s.lander.z);
    const body = new THREE.Mesh(new THREE.CylinderGeometry(3.2, 3.6, 5, 8), MAT.gold); body.position.y = 4.5; body.castShadow = true; lander.add(body);
    const top = new THREE.Mesh(new THREE.CylinderGeometry(2.2, 3.2, 2.2, 8), MAT.white); top.position.y = 8.1; top.castShadow = true; lander.add(top);
    for (let k = 0; k < 4; k++) {
      const a = (k * Math.PI) / 2 + Math.PI / 4, lg = box(MAT.frame, 1, 0.25, 0.25);
      beam(lg, Math.cos(a) * 2.8, 3.5, Math.sin(a) * 2.8, Math.cos(a) * 6, 0.2, Math.sin(a) * 6); lander.add(lg);
      const foot = new THREE.Mesh(new THREE.CylinderGeometry(0.7, 0.8, 0.2, 12), MAT.frame); foot.position.set(Math.cos(a) * 6, 0.1, Math.sin(a) * 6); lander.add(foot);
    }
    for (let k = 0; k < 4; k++) { const a = (k * Math.PI) / 2; const nl = new THREE.Mesh(new THREE.SphereGeometry(0.12, 10, 8), MAT.beacon); nl.position.set(Math.cos(a) * 2.3, 9.3, Math.sin(a) * 2.3); lander.add(nl); }
    this.root.add(bakeInPlace(lander));
  }

  update(f: Float64Array, now = 0): void {
    // coupler plug eases up over 2 s after docking, down again on release; LED amber -> green when mated
    const docked = f[F.docked] ? 1 : 0;
    if (docked !== this.dockedWas) { this.dockedWas = docked; this.dockT = now; }
    const u = Math.min(1, Math.max(0, (now - this.dockT) / 2)), e = u * u * (3 - 2 * u);
    if (this.plug) this.plug.position.y = -0.7 + 0.7 * (docked ? e : 1 - e);
    if (this.couplerLed) this.couplerLed.color.setRGB(docked && e >= 1 ? 0.3 : 5, docked && e >= 1 ? 5 : 1.2, docked && e >= 1 ? 0.8 : 0.1);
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
