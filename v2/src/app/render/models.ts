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
import { textures, whenReady } from './textures.ts';
import { BEAMS } from '../../systems/optics.ts';
import { SN } from '../../params/sensors.ts';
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
// Shared trim on the two moving radiator covers. Keep the hinge as the origin
// and mirror the whole assembly so the lettering reads from either side.
function coverTrim(width: number, height: number): THREE.Group {
  const group = new THREE.Group();
  const bars: THREE.BufferGeometry[] = [];
  const rail = (w: number, h: number, x: number, y: number): void => {
    bars.push(new THREE.BoxGeometry(w, h, 0.045).translate(x, y, 0.031));
  };
  for (const sign of [-1, 1]) {
    rail(width, 0.065, 0, sign * (height - 0.065) / 2);
    rail(0.065, height - 0.13, sign * (width - 0.065) / 2, 0);
    rail(0.05, height - 0.13, sign * width / 4, 0);
  }
  const rim = new THREE.Mesh(mergeGeometries(bars)!, std(0x454b51, 0.38, 0.7));
  rim.castShadow = rim.receiveShadow = true;
  group.add(rim);
  const plate = canvasTex(768, 288, (g) => {
    g.fillStyle = '#171c22'; g.fillRect(0, 0, 768, 288);
    g.fillStyle = '#ed6924'; g.fillRect(36, 44, 26, 200);
    g.fillStyle = '#ebece7'; g.font = '900 146px Arial, sans-serif';
    g.fillText('AEGIS', 90, 166);
    g.font = 'bold 70px Arial, sans-serif'; g.fillText('V2', 614, 166);
    g.font = 'bold 43px monospace'; g.fillText('LUNAR CARGO ROVER', 100, 235);
    for (const x of [20, 748]) for (const y of [20, 268]) {
      g.fillStyle = '#969ca1'; g.beginPath(); g.arc(x, y, 7, 0, Math.PI * 2); g.fill();
    }
  }, true);
  if (plate) {
    const badge = new THREE.Mesh(new THREE.PlaneGeometry(1.92, 0.72), std(0xffffff, 0.75, 0, { map: plate }));
    badge.position.z = 0.03; badge.receiveShadow = true; group.add(badge);
  }
  return group;
}

const foil = foilNormal(), grime = grimeMap(), rough = roughMap();
if (foil) { MAT.gold.normalMap = foil; MAT.gold.normalScale.set(0.9, 0.9); MAT.gold.roughness = 0.22; MAT.gold.metalness = 1; }
for (const m of [MAT.deck, MAT.white, MAT.hab, MAT.frame, MAT.orange, MAT.dark]) { if (grime) m.map = grime; if (rough) m.roughnessMap = rough; }
MAT.panel.roughness = 0.2; MAT.panel.metalness = 0.85; MAT.panel.envMapIntensity = 1.6;
MAT.frame.metalness = 0.8; MAT.frame.roughness = 0.38;

// ---------------------------------------------------------------------------------------------- site dressing
// Hardware detail from a handful of shared canvas textures on world-scaled UVs (a texel is the same size on every
// face), merged into one draw per material by bakeInPlace: hull panels with seams, rivets and per-panel tone, quilted
// beta-cloth MLI, solar cells, a decal atlas (markings, hazard stripes), a lattice truss (alpha) and a soft contact
// shadow that grounds every structure on the regolith.
const TILE = 6; // metres per hull texture tile (4 x 4 panels of 1.5 m)
/** Hull panels: seams, rivet rows, a tone per panel, scuffs and streaks (colour, sRGB). */
function hullMap(): THREE.CanvasTexture | null {
  return canvasTex(1024, 1024, (g, rnd) => {
    const P = 256;
    for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) { const v = 228 + rnd() * 22 | 0; g.fillStyle = `rgb(${v},${v},${v - 3})`; g.fillRect(i * P, j * P, P, P); }
    for (let i = 0; i < 5000; i++) { const v = 190 + rnd() * 60 | 0; g.fillStyle = `rgba(${v},${v - 3},${v - 8},0.18)`; g.fillRect(rnd() * 1024, rnd() * 1024, 1 + rnd() * 5, 1 + rnd() * 5); }
    for (let i = 0; i < 70; i++) { // vertical grime streaks under fasteners
      const x = rnd() * 1024, y = rnd() * 1024, h = 30 + rnd() * 160, gr = g.createLinearGradient(0, y, 0, y + h);
      gr.addColorStop(0, 'rgba(110,104,96,0.22)'); gr.addColorStop(1, 'rgba(110,104,96,0)'); g.fillStyle = gr; g.fillRect(x, y, 2 + rnd() * 6, h);
    }
    g.fillStyle = 'rgba(40,40,42,0.85)';
    for (let p = 0; p <= 1024; p += P) { g.fillRect(p - 2, 0, 4, 1024); g.fillRect(0, p - 2, 1024, 4); }
    g.fillStyle = 'rgba(255,255,255,0.5)';
    for (let p = 0; p <= 1024; p += P) { g.fillRect(p + 2, 0, 1, 1024); g.fillRect(0, p + 2, 1024, 1); }
    g.fillStyle = 'rgba(70,70,72,0.75)';
    for (let p = 0; p < 1024; p += P) for (let t = 10; t < 1024; t += 24) { g.fillRect(p + 9, t, 3, 3); g.fillRect(t, p + 9, 3, 3); }
    for (let i = 0; i < 60; i++) { g.strokeStyle = `rgba(80,76,70,${0.12 + rnd() * 0.25})`; g.lineWidth = 1 + rnd(); g.beginPath(); const x = rnd() * 1024, y = rnd() * 1024; g.moveTo(x, y); g.lineTo(x + (rnd() - 0.5) * 90, y + (rnd() - 0.5) * 30); g.stroke(); }
  }, true);
}
/** Quilted beta-cloth MLI: pillowed squares between stitch lines, as a normal map. */
function quiltNormal(): THREE.CanvasTexture | null {
  return canvasTex(256, 256, (g, rnd) => {
    const N = 256, Q = 64, h = new Float32Array(N * N);
    for (let y = 0; y < N; y++) for (let x = 0; x < N; x++) {
      const u = (x % Q) / Q, v = (y % Q) / Q;
      h[y * N + x] = Math.pow(Math.sin(Math.PI * u) * Math.sin(Math.PI * v), 0.45) * 3 + (rnd() - 0.5) * 0.25;
    }
    const img = g.createImageData(N, N);
    for (let y = 0; y < N; y++) for (let x = 0; x < N; x++) {
      const dx = h[y * N + ((x + 1) & (N - 1))]! - h[y * N + ((x - 1) & (N - 1))]!, dy = h[((y + 1) & (N - 1)) * N + x]! - h[((y - 1) & (N - 1)) * N + x]!;
      const nx = -dx * 0.5, ny = dy * 0.5, m = Math.hypot(nx, ny, 1), o = 4 * (y * N + x);
      img.data[o] = (nx / m * 0.5 + 0.5) * 255; img.data[o + 1] = (ny / m * 0.5 + 0.5) * 255; img.data[o + 2] = (1 / m * 0.5 + 0.5) * 255; img.data[o + 3] = 255;
    }
    g.putImageData(img, 0, 0);
  }, false);
}
/** Solar cells (4 x 4 per tile): AR-coated cells, silver fingers and busbars, white backsheet in the gaps. */
function cellMap(): THREE.CanvasTexture | null {
  return canvasTex(256, 256, (g, rnd) => {
    g.fillStyle = '#9da2aa'; g.fillRect(0, 0, 256, 256);
    for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) {
      const x = i * 64 + 1, y = j * 64 + 1, v = rnd() * 6 | 0;
      g.fillStyle = `rgb(${8 + v},${12 + v},${30 + v * 2})`; g.fillRect(x, y, 62, 62);
      g.fillStyle = 'rgba(120,130,150,0.18)'; for (let k = 4; k < 62; k += 4) g.fillRect(x, y + k, 62, 1);
      g.fillStyle = 'rgba(190,196,205,0.75)'; g.fillRect(x + 19, y, 1.5, 62); g.fillRect(x + 41, y, 1.5, 62);
      g.fillStyle = '#9da2aa'; g.fillRect(x, y, 3, 3); g.fillRect(x + 59, y, 3, 3); g.fillRect(x, y + 59, 3, 3); g.fillRect(x + 59, y + 59, 3, 3);
    }
  }, true);
}
/** Decal atlas, 4 slots across: [0] stencil "AEGIS" + id band, [1] yellow/black hazard stripes, [2] dock marking, [3] arrows. */
function decalMap(): THREE.CanvasTexture | null {
  return canvasTex(1024, 256, (g) => {
    g.clearRect(0, 0, 1024, 256);
    g.fillStyle = '#1b1c1f'; g.font = 'bold 120px "Arial Narrow", Arial, sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
    g.fillText('AEGIS', 128, 100, 236);
    g.font = 'bold 44px Arial, sans-serif'; g.fillText('SUPPLY  01', 128, 196, 230);
    g.fillStyle = '#c8102e'; g.fillRect(16, 228, 224, 10);
    g.save(); g.beginPath(); g.rect(256, 0, 256, 256); g.clip();
    g.fillStyle = '#f2c200'; g.fillRect(256, 0, 256, 256); g.fillStyle = '#151515';
    for (let k = -256; k < 512; k += 64) { g.beginPath(); g.moveTo(256 + k, 0); g.lineTo(256 + k + 32, 0); g.lineTo(256 + k + 32 + 256, 256); g.lineTo(256 + k + 256, 256); g.fill(); }
    g.restore();
    g.fillStyle = '#f2f2ee'; g.font = 'bold 110px Arial, sans-serif'; g.fillText('PWR', 640, 90, 236); g.font = 'bold 60px Arial, sans-serif'; g.fillText('DOCK', 640, 190, 236);
    g.fillStyle = '#f2c200';
    for (const y of [40, 128, 216]) { g.beginPath(); g.moveTo(800, y - 30); g.lineTo(860, y - 30); g.lineTo(910, y); g.lineTo(860, y + 30); g.lineTo(800, y + 30); g.lineTo(850, y); g.fill(); }
  }, true);
}
/** Lattice truss for masts: chord edges and X bracing in alpha (one bay per tile). */
function trussAlpha(): THREE.CanvasTexture | null {
  return canvasTex(64, 64, (g) => {
    g.fillStyle = '#000'; g.fillRect(0, 0, 64, 64);
    g.strokeStyle = '#fff'; g.lineWidth = 5;
    g.strokeRect(2.5, -4, 59, 72); g.beginPath(); g.moveTo(0, 0); g.lineTo(64, 64); g.moveTo(64, 0); g.lineTo(0, 64); g.stroke();
    g.lineWidth = 6; g.beginPath(); g.moveTo(0, 2); g.lineTo(64, 2); g.stroke();
  }, false);
}
/** Soft contact shadow: a rounded box, fully dark over the central 60 %, fading out to the edge (alpha in G). */
function aoAlpha(): THREE.CanvasTexture | null {
  return canvasTex(128, 128, (g) => {
    const img = g.createImageData(128, 128), sm = (e0: number, e1: number, x: number): number => { const t = Math.min(1, Math.max(0, (x - e0) / (e1 - e0))); return t * t * (3 - 2 * t); };
    for (let y = 0; y < 128; y++) for (let x = 0; x < 128; x++) {
      const u = Math.abs(x / 127 - 0.5) * 2, v = Math.abs(y / 127 - 0.5) * 2;
      const a = (1 - sm(0.55, 1, u)) * (1 - sm(0.55, 1, v)), o = 4 * (y * 128 + x), c = Math.round(255 * a * a);
      img.data[o] = c; img.data[o + 1] = c; img.data[o + 2] = c; img.data[o + 3] = 255;
    }
    g.putImageData(img, 0, 0);
  }, false);
}
const hullTex = hullMap(), quilt = quiltNormal(), cells = cellMap(), decals = decalMap(), truss = trussAlpha(), aoTex = aoAlpha();
if (aoTex) aoTex.wrapS = aoTex.wrapT = THREE.ClampToEdgeWrapping;
if (decals) decals.wrapS = decals.wrapT = THREE.ClampToEdgeWrapping;
const SITE = {
  hull: std(0xf0efe9, 0.62, 0.0, hullTex ? { map: hullTex } : {}),
  mli: std(0xe9e6dc, 0.85, 0.0, { ...(hullTex ? { map: hullTex } : {}), ...(quilt ? { normalMap: quilt, normalScale: new THREE.Vector2(0.55, 0.55) } : {}) }),
  cells: std(0xffffff, 0.12, 0.0, { ...(cells ? { map: cells } : {}), envMapIntensity: 1.4 }),
  backsheet: std(0xd9d9d4, 0.7, 0.0),
  truss: std(0x8d9198, 0.42, 0.85, { ...(truss ? { alphaMap: truss } : {}), alphaTest: 0.5, side: THREE.DoubleSide }),
  rail: std(0xd9a91c, 0.42, 0.35),
  radiator: std(0xf4f4f0, 0.32, 0.0, { envMapIntensity: 1.2 }),
  nozzle: std(0x2a2b2e, 0.38, 0.9),
  regolith: std(0x6f6b64, 0.97, 0.0),
  decal: std(0xffffff, 0.6, 0.0, { ...(decals ? { map: decals } : {}), alphaTest: 0.4, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }),
  ao: new THREE.MeshBasicMaterial({ color: 0x000000, transparent: true, opacity: 0.6, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4, ...(aoTex ? { alphaMap: aoTex } : {}) }),
};
/** Scale a geometry's UVs (cylinders, tori: map 0..1 to metres / tile). */
function scaleUV<T extends THREE.BufferGeometry>(g: T, su: number, sv: number): T {
  const uv = g.attributes.uv!;
  for (let i = 0; i < uv.count; i++) uv.setXY(i, uv.getX(i) * su, uv.getY(i) * sv);
  return g;
}
/** Box with UVs in metres / tile on every face. */
function worldBoxGeo(sx: number, sy: number, sz: number, tile = TILE): THREE.BoxGeometry {
  const g = new THREE.BoxGeometry(sx, sy, sz);
  const p = g.attributes.position!, n = g.attributes.normal!, uv = g.attributes.uv!;
  for (let i = 0; i < p.count; i++) {
    const ax = Math.abs(n.getX(i)), ay = Math.abs(n.getY(i));
    const x = p.getX(i) + sx / 2, y = p.getY(i) + sy / 2, z = p.getZ(i) + sz / 2;
    if (ax > 0.5) uv.setXY(i, z / tile, y / tile); else if (ay > 0.5) uv.setXY(i, x / tile, z / tile); else uv.setXY(i, x / tile, y / tile);
  }
  return g;
}
const wbox = (m: THREE.Material, sx: number, sy: number, sz: number, x = 0, y = 0, z = 0, tile = TILE): THREE.Mesh => {
  const o = new THREE.Mesh(worldBoxGeo(sx, sy, sz, tile), m); o.position.set(x, y, z); o.castShadow = true; o.receiveShadow = true; return o;
};
/** A decal plane facing +z (rotate it onto a face) showing atlas slot `slot` (0..3). */
function decal(w: number, h: number, slot: number): THREE.Mesh {
  const geo = new THREE.PlaneGeometry(w, h), uv = geo.attributes.uv!;
  for (let i = 0; i < uv.count; i++) uv.setX(i, (slot + uv.getX(i)) / 4);
  const o = new THREE.Mesh(geo, SITE.decal); o.receiveShadow = true; return o;
}
/** A decal wrapped on a cylinder about x (radius r), facing +z, `w` along the axis, `h` of arc; `phi` raises it
 * around the barrel (radians, toward +y). Text runs along the axis. */
function decalCyl(r: number, w: number, h: number, slot: number, phi = 0): THREE.Mesh {
  const nu = 2, nv = 12, pos: number[] = [], uv: number[] = [], idx: number[] = [], a = h / r;
  for (let j = 0; j <= nv; j++) for (let i = 0; i < nu; i++) {
    const s = (i / (nu - 1) - 0.5) * w, f = phi + (j / nv - 0.5) * a;
    pos.push(s, r * Math.sin(f), r * Math.cos(f)); uv.push((slot + i / (nu - 1)) / 4, j / nv);
  }
  for (let j = 0; j < nv; j++) { const b = j * nu; idx.push(b, b + 1, b + 2, b + 1, b + 3, b + 2); }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); geo.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2)); geo.setIndex(idx);
  geo.computeVertexNormals();
  const o = new THREE.Mesh(geo, SITE.decal); o.receiveShadow = true; return o;
}
/** Soft ground contact shadow under a footprint (w along x, d along z), at local height y. */
function contactAO(w: number, d: number, y = 0.03, x = 0, z = 0): THREE.Mesh {
  const geo = new THREE.PlaneGeometry(w * 1.7, d * 1.7); geo.rotateX(-Math.PI / 2);
  const o = new THREE.Mesh(geo, SITE.ao); o.position.set(x, y, z); o.castShadow = false; o.renderOrder = 1; return o;
}
/** Handrail: a round bar on two standoffs, from a to b (in the parent frame), standing `off` out along (nx, nz). */
function handrail(g: THREE.Object3D, ax: number, ay: number, az: number, bx: number, by: number, bz: number, nx: number, nz: number, off = 0.12): void {
  const bar = new THREE.Mesh(CYLX_R, SITE.rail); beam(bar, ax + nx * off, ay, az + nz * off, bx + nx * off, by, bz + nz * off); bar.scale.y = bar.scale.z = 0.025; g.add(bar);
  for (const [x, y, z] of [[ax, ay, az], [bx, by, bz]] as const) { const s = new THREE.Mesh(CYLX_R, SITE.rail); beam(s, x, y, z, x + nx * off, y, z + nz * off); s.scale.y = s.scale.z = 0.02; g.add(s); }
}
const CYLX_R = (() => { const g = new THREE.CylinderGeometry(1, 1, 1, 8); g.rotateZ(Math.PI / 2); return g; })();
/** Deterministic lumpy displacement along the normal (soil mounds, berms). */
function lumpy<T extends THREE.BufferGeometry>(g: T, amp: number, freq: number): T {
  const p = g.attributes.position!, n = g.attributes.normal!;
  for (let i = 0; i < p.count; i++) {
    const x = p.getX(i), y = p.getY(i), z = p.getZ(i);
    const d = amp * (Math.sin(x * freq * 1.7 + z * freq * 0.9) * 0.5 + Math.sin(z * freq * 2.3 - y * freq * 1.3) * 0.3 + Math.sin((x + y + z) * freq * 4.1) * 0.2);
    p.setXYZ(i, x + n.getX(i) * d, y + Math.max(0, n.getY(i)) * d, z + n.getZ(i) * d);
  }
  g.computeVertexNormals();
  return g;
}

/**
 * One continuous bulldozed berm around a circle (centre cx, cz, radius R), open over +-gap rad around angle `road`:
 * a swept mound profile, steeper on the pad side (the blade face) and long on the outside (the spill slope), whose
 * height and width wander along the ring with periodic noise, tapering to nothing at the road ends and sitting on the
 * terrain. Small lumps break up the surface. Replaces a ring of identical mounds, which read as scallops.
 */
function bermRing(cx: number, cz: number, R: number, road: number, gap: number, heightAt: (x: number, z: number) => number): THREE.BufferGeometry {
  const span = 2 * Math.PI - 2 * gap, N = Math.ceil((span * R) / 0.9), M = 22;
  const per = (a: number, seed: number): number => {
    let v = 0;
    for (let k = 2; k < 18; k++) v += Math.sin(k * a + seed * 12.9898 * k) / k;
    return v * 0.55;
  };
  const hash = (n: number): number => { const s = Math.sin(n * 127.1 + 311.7) * 43758.5453; return s - Math.floor(s); };
  // The berm is built from blade passes: each push leaves its own heap (random length, height and reach), and the
  // heaps overlap, so the crest rises and dips, the footprint bulges and the ring never reads as one extrusion.
  const PASS = 8.5, arc = span * R, nP = Math.ceil(arc / PASS) + 2;
  const heaps = Array.from({ length: nP }, (_, k) => ({
    s: (k - 0.5 + (hash(k) - 0.5) * 0.7) * PASS, h: 0.55 + 0.75 * hash(k + 91), w: PASS * (0.7 + 0.45 * hash(k + 37)),
    reach: (hash(k + 53) - 0.5) * 3.2, lean: hash(k + 71),
  }));
  const pile = (s: number): { h: number; reach: number; lean: number } => {
    let h = 0, reach = 0, lean = 0, wsum = 1e-6;
    const k0 = Math.max(0, Math.floor(s / PASS) - 1);
    for (let k = k0; k <= Math.min(nP - 1, k0 + 3); k++) {
      const p = heaps[k]!, q = (s - p.s) / p.w, g = Math.exp(-q * q);
      h = Math.max(h, p.h * g) + 0.25 * p.h * g; reach += p.reach * g; lean += p.lean * g; wsum += g;
    }
    return { h: Math.min(1.45, h), reach: reach / wsum, lean: lean / wsum };
  };
  // lumpy soil: three octaves of incommensurate ridges (clods, slumps, blade scrapes), plus a ragged footprint
  const lump = (x: number, z: number): number =>
    Math.sin(x * 1.31 + z * 0.77) * Math.sin(z * 1.13 - x * 0.59) * 0.22 + Math.sin(x * 3.7 + z * 2.9) * Math.sin(z * 2.3 - x * 4.1) * 0.09 + Math.sin(x * 9.3 - z * 7.7) * 0.03;
  const pos = new Float32Array((N + 1) * M * 3), col = new Float32Array((N + 1) * M * 3), uv = new Float32Array((N + 1) * M * 2), idx: number[] = [];
  for (let i = 0; i <= N; i++) {
    const a = road + gap + (i / N) * span, ca = Math.cos(a), sa = Math.sin(a), s = (i / N) * arc;
    const e = Math.min(i, N - i) / N * arc;                                // metres from the nearest road end
    const taper = Math.min(1, e / 14), tp = taper * taper * (3 - 2 * taper);
    const P = pile(s);
    // crest height wanders slowly (heaps + low harmonics only): under a grazing sun every crest notch throws a long
    // spike, so fine crest noise read as a sawtooth shadow across the pad
    const H = 3.0 * (0.45 + 0.55 * (0.45 + 0.55 * P.h)) * (0.94 + 0.12 * per(a * 0.5, 1)) * tp;
    const Wd = 11 * (0.7 + 0.35 * P.h) * (0.9 + 0.15 * per(a, 2)) * (0.6 + 0.4 * tp), off = 1.0 * per(a, 3) + P.reach * 0.6;
    const kIn = 0.3 + 0.16 * P.lean, kOut = 0.7 - 0.18 * P.lean;           // where the blade stopped: face steepness varies
    for (let j = 0; j < M; j++) {
      const u = (j / (M - 1)) * 2 - 1;                                     // -1 pad side .. +1 outside
      // rounded crest (no ridge line), blade face on the pad side, long spill slope with a soft toe outside
      const f = u < 0 ? Math.pow(Math.cos(Math.min(1, -u) * Math.PI / 2), 1.5) : Math.pow(Math.cos(u * Math.PI / 2), 1.9);
      const x0 = cx + ca * R, z0 = cz + sa * R;
      const rag = (Math.sin(x0 * 0.37 + z0 * 0.23 + u * 1.3) * 0.65 + Math.sin(x0 * 0.91 - z0 * 0.71) * 0.35) * u * u * 0.8;
      const r = R + off + u * (u < 0 ? kIn : kOut) * Wd + rag;
      const x = cx + ca * r, z = cz + sa * r;
      // clods sit on the flanks, not the crest line (crest lumps cast the shadow teeth); the toe feathers into the
      // ground: it sinks gradually and its albedo fades to the darker undisturbed regolith, so no hard rim reads
      const au = Math.abs(u), flank = 0.2 + 0.8 * Math.min(1, au * 1.8), toe = Math.min(1, Math.max(0, (au - 0.6) / 0.4));
      const ts = toe * toe * (3 - 2 * toe);
      const y = heightAt(x, z) - 0.05 - 0.3 * ts + H * Math.max(0, f) + (H > 0.3 ? lump(x, z) * Math.min(1.2, H * 0.5) * flank * (1 - au * 0.4) : 0);
      const o = (i * M + j) * 3; pos[o] = x; pos[o + 1] = y; pos[o + 2] = z;
      const c = 1 - 0.32 * ts; col[o] = c; col[o + 1] = c * 0.99; col[o + 2] = c * 0.98;
      uv[(i * M + j) * 2] = (i / N) * span * R / 6; uv[(i * M + j) * 2 + 1] = u * Wd / 12;
    }
  }
  for (let i = 0; i < N; i++) for (let j = 0; j < M - 1; j++) {
    const a = i * M + j, b = a + M;
    idx.push(a, a + 1, b, b, a + 1, b + 1);
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  g.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
  g.setAttribute('color', new THREE.BufferAttribute(col, 3));
  g.setIndex(idx);
  g.computeVertexNormals();
  // the winding above faces down for this sweep direction: flip if the mean normal points down
  const nrm = g.attributes.normal!;
  let ny = 0; for (let i = 0; i < nrm.count; i++) ny += nrm.getY(i);
  if (ny < 0) {
    const ix = g.index!.array as Uint16Array | Uint32Array;
    for (let i = 0; i < ix.length; i += 3) { const t = ix[i + 1]!; ix[i + 1] = ix[i + 2]!; ix[i + 2] = t; }
    g.computeVertexNormals();
  }
  return g;
}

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

/** Rocker and bogie accent: hard-anodised aluminium box beams (orange rocker, darker bogie) so the suspension reads. */
export const ROCKER_MAT = std(0xd4561e, 0.34, 0.6);
export const BOGIE_MAT = std(0xa8401a, 0.38, 0.6);

const SCREW_LEAD = 0.11; // m per revolution at full scale (about 8 turns over the stroke) [ASSUMED]
const SCREW_MAT = std(0x9aa0a8, 0.3, 0.95);
{
  const t = canvasTex(8, 64, (g) => { g.fillStyle = '#d0d4da'; g.fillRect(0, 0, 8, 64); g.fillStyle = '#5a5e66'; for (let y = 0; y < 64; y += 8) g.fillRect(0, y, 8, 3); }, true);
  if (t) { t.repeat.set(1, 6); SCREW_MAT.map = t; }
}

// ---------------------------------------------------------------------------------------------- service kit
// What NASA asks of a vehicle that must work for years on the surface: radiators it can keep clean and units a suited
// crew member or a robot can swap. Vault radiators on both sides (mirror OSR panels behind louver blades) under hinged
// MLI dust covers that swing up into sun shades; a battery radiator canopy with its own lid; front-access LRU drawers
// in the deck faces with EVA handles, captive fasteners, placards and status lights (red: failed unit; amber, blinking:
// being swapped, the drawer slides out); yellow EVA handrails and tether rings. Driven by the UI state (louvers,
// covers, dust, faults, the swap under way) and eased per frame.
const DRAWERS: readonly (readonly [string, string])[] = [
  ['FC', 'A'], ['PDU', 'A'], ['IMU', 'A'], ['COM', 'P'], ['HTR', 'A'],
  ['FC', 'B'], ['PDU', 'B'], ['IMU', 'B'], ['COM', 'B'], ['HTR', 'B'],
  ['MC', 'FL'], ['MC', 'FR'], ['MC', 'RL'], ['MC', 'RR'],
];
const OSR_CLEAN = new THREE.Color(0xdfe6ee), DUSTY = new THREE.Color(0x8d8578);

export interface ServiceState {
  louverV: number; louverB: number; cover: number; dustV: number; dustB: number;
  failed: readonly string[]; swapping: string | null; swapFrac: number;
}

export class ServiceKit {
  readonly root = new THREE.Group();
  private readonly osr = std(0xdfe6ee, 0.08, 0.8);
  private readonly osrTop = std(0xdfe6ee, 0.08, 0.8);
  private readonly louvers: THREE.InstancedMesh;
  private readonly covers: THREE.Group[] = [];
  private readonly lid = new THREE.Group();
  private readonly drawers: THREE.InstancedMesh;
  private readonly handles: THREE.InstancedMesh;
  private readonly leds: THREE.InstancedMesh;
  private readonly rest: THREE.Matrix4[] = [];
  private readonly out: THREE.Vector3[] = [];
  private readonly slide = new Float64Array(DRAWERS.length);
  private readonly st: ServiceState = { louverV: 0, louverB: 0, cover: 0, dustV: 0, dustB: 0, failed: [], swapping: null, swapFrac: 0 };
  private louverA = -1; private coverA = -1;
  private lastT = 0; private blink = 0;
  private readonly m4 = new THREE.Matrix4(); private readonly q = new THREE.Quaternion(); private readonly v = new THREE.Vector3();
  private readonly one = new THREE.Vector3(1, 1, 1); private readonly col = new THREE.Color();
  private static readonly NB = 8; // louver blades per side panel

  constructor() {
    const g = this.root, L = G.bodyLength, Wd = G.bodyWidth, yD = G.deckUnderY, top = yD + G.deckThick, zF = G.sideFrameZ;
    const mli = std(0xba862d, 0.41, 0.92, foil ? { normalMap: foil } : {});
    const frame = VMAT.aluSolid, eva = std(0xf2c218, 0.42, 0.1), grey = std(0x666b73, 0.45, 0.6);
    // ---- vault radiators: one per side below the deck, on brackets from the gantry posts
    const RL = 4.2, RH = 1.3, yC = 3.25, zP = Wd / 2 + 0.14;
    const NB = ServiceKit.NB;
    const trim = coverTrim(RL + 0.15, RH + 0.15);
    this.louvers = new THREE.InstancedMesh(BOX, std(0xd5dbe2, 0.18, 0.95), 2 * NB);
    for (const s of [-1, 1]) {
      g.add(box(this.osr, RL, RH, 0.05, 0, yC, s * zP));
      for (const dy of [-RH / 2, RH / 2]) g.add(box(frame, RL + 0.1, 0.06, 0.08, 0, yC + dy, s * zP));
      for (const dx of [-RL / 2, RL / 2]) g.add(box(frame, 0.06, RH + 0.1, 0.08, dx, yC, s * zP));
      for (const dx of [-0.16, 0.16]) for (const yy of [yC - 0.45, yC + 0.45]) {
        const br = box(frame, 1, 0.07, 0.07); beam(br, G.rockerPivotX + dx, yy, s * zF, G.rockerPivotX + dx, yy, s * (zP - 0.03)); g.add(br);
      }
      // hinged MLI dust cover over the louvers (hinge on the top edge, swings up and out into a sun shade)
      const hinge = new THREE.Group(); hinge.position.set(0, yC + RH / 2 + 0.07, s * (zP + 0.2));
      hinge.add(box(mli, RL + 0.15, RH + 0.15, 0.04, 0, -(RH + 0.15) / 2, 0));
      const side = trim.clone();
      side.position.y = -(RH + 0.15) / 2;
      if (s < 0) side.rotation.y = Math.PI;
      hinge.add(side);
      hinge.add(cylX(frame, 0.035, RL + 0.2, 10));
      g.add(hinge); this.covers.push(hinge);
    }
    this.louvers.castShadow = true; g.add(this.louvers);
    // ---- battery radiator canopy on four posts over the rear deck, lid hinged on its rear edge
    const xB = -1.45, yB = top + 0.95, BL = 1.8, BW = 1.66;
    g.add(box(this.osrTop, BL, 0.05, BW, xB, yB, 0));
    for (const sx of [-1, 1]) for (const sz of [-1, 1]) g.add(box(frame, 0.08, yB - top, 0.08, xB + sx * (BL / 2 - 0.06), (yB + top) / 2, sz * (BW / 2 - 0.06)));
    this.lid.position.set(xB - BL / 2, yB + 0.05, 0);
    this.lid.add(box(mli, BL + 0.08, 0.04, BW + 0.08, BL / 2, 0, 0));
    g.add(this.lid);
    // ---- LRU drawers: avionics A side (z+) and B side (z-) in the deck faces, motor controllers front and rear
    const faceG = (() => {
      const parts: THREE.BufferGeometry[] = [new THREE.BoxGeometry(0.78, 0.28, 0.06)];
      for (const bx of [-0.33, 0.33]) for (const by of [-0.1, 0.1]) {
        const b = new THREE.CylinderGeometry(0.022, 0.022, 0.03, 6); b.rotateX(Math.PI / 2); b.translate(bx, by, 0.04); parts.push(b);
      }
      return mergeGeometries(parts)!;
    })();
    const handleG = (() => {
      const bar = new THREE.BoxGeometry(0.4, 0.045, 0.045); bar.translate(0, 0, 0.13);
      const a = new THREE.BoxGeometry(0.04, 0.04, 0.1); a.translate(-0.18, 0, 0.08);
      const b = new THREE.BoxGeometry(0.04, 0.04, 0.1); b.translate(0.18, 0, 0.08);
      return mergeGeometries([bar, a, b])!;
    })();
    const n = DRAWERS.length;
    this.drawers = new THREE.InstancedMesh(faceG, grey, n);
    this.handles = new THREE.InstancedMesh(handleG, eva, n);
    this.leds = new THREE.InstancedMesh(new THREE.BoxGeometry(0.06, 0.06, 0.02), new THREE.MeshBasicMaterial({ color: 0xffffff, toneMapped: false }), n);
    const yDr = yD + 0.2, yPl = yD + 0.42;
    const labelQuads: THREE.BufferGeometry[] = [];
    const atlas = canvasTex(1024, 256, (c) => {
      c.fillStyle = '#f4f1e8'; c.fillRect(0, 0, 1024, 256);
      c.fillStyle = '#111'; c.font = 'bold 34px sans-serif'; c.textAlign = 'center'; c.textBaseline = 'middle';
      DRAWERS.forEach(([id, inst], i) => {
        const cx = (i % 4) * 256 + 128, cy = Math.floor(i / 4) * 64 + 32;
        c.strokeStyle = '#111'; c.lineWidth = 3; c.strokeRect(cx - 124, cy - 30, 248, 60);
        c.fillText(`${id}-${inst}`, cx, cy);
      });
    }, true);
    DRAWERS.forEach(([id], i) => {
      let x: number, z: number, ry: number;
      if (id === 'MC') { const k = i - 10; x = (k < 2 ? 1 : -1) * (L / 2 + 0.03); z = (k % 2 === 0 ? -1 : 1) * 1.1; ry = k < 2 ? Math.PI / 2 : -Math.PI / 2; }
      else { const side = i < 5 ? 1 : -1, k = i % 5; x = -1.8 + k * 0.9; z = side * (Wd / 2 + 0.03); ry = side > 0 ? 0 : Math.PI; }
      this.q.setFromAxisAngle(this.v.set(0, 1, 0), ry);
      const m = new THREE.Matrix4().compose(new THREE.Vector3(x, yDr, z), this.q.clone(), this.one);
      this.rest.push(m); this.out.push(new THREE.Vector3(0, 0, 1).applyQuaternion(this.q));
      this.drawers.setMatrixAt(i, m); this.handles.setMatrixAt(i, m);
      const led = new THREE.Matrix4().compose(new THREE.Vector3(0.32, yPl - yDr, 0.035).applyQuaternion(this.q).add(new THREE.Vector3(x, yDr, z)), this.q, this.one);
      this.leds.setMatrixAt(i, led); this.leds.setColorAt(i, this.col.setRGB(0.2, 3, 0.5));
      // placard above the drawer: a quad mapped to its cell of the label atlas
      const pq = new THREE.PlaneGeometry(0.5, 0.11), uv = pq.attributes.uv!;
      const u0 = (i % 4) / 4, v0 = 1 - (Math.floor(i / 4) + 1) / 4;
      for (let k = 0; k < uv.count; k++) uv.setXY(k, u0 + uv.getX(k) / 4, v0 + uv.getY(k) / 4);
      pq.translate(-0.08, yPl - yDr, 0.035); pq.applyMatrix4(new THREE.Matrix4().makeRotationY(ry)); pq.translate(x, yDr, z);
      labelQuads.push(pq);
    });
    for (const im of [this.drawers, this.handles, this.leds]) { im.instanceMatrix.setUsage(THREE.DynamicDrawUsage); g.add(im); }
    this.drawers.castShadow = true; this.handles.castShadow = true;
    g.add(new THREE.Mesh(mergeGeometries(labelQuads)!, new THREE.MeshStandardMaterial({ map: atlas, roughness: 0.6, metalness: 0 })));
    // ---- EVA handrails along the deck top edges and tether rings at the corners (one merged mesh each)
    const rails: THREE.BufferGeometry[] = [], rings: THREE.BufferGeometry[] = [];
    for (const s of [-1, 1]) {
      const bar = new THREE.CylinderGeometry(0.03, 0.03, L - 0.6, 8); bar.rotateZ(Math.PI / 2); bar.translate(0, top + 0.22, s * (Wd / 2 - 0.05)); rails.push(bar);
      for (const x of [-(L / 2 - 0.4), -0.8, 0.8, L / 2 - 0.4]) { const p = new THREE.CylinderGeometry(0.025, 0.025, 0.22, 6); p.translate(x, top + 0.11, s * (Wd / 2 - 0.05)); rails.push(p); }
      for (const sx of [-1, 1]) { const r = new THREE.TorusGeometry(0.07, 0.016, 6, 14); r.translate(sx * (L / 2 - 0.12), top + 0.07, s * (Wd / 2 - 0.12)); rings.push(r); }
    }
    g.add(new THREE.Mesh(mergeGeometries(rails)!, eva), new THREE.Mesh(mergeGeometries(rings)!, VMAT.steel));
    this.frame(0);
  }

  /** From the UI state (5 Hz). */
  setState(s: ServiceState): void { Object.assign(this.st, s); }

  /** Per frame: ease louvers, covers and drawers toward the state; dust tint; status lights. */
  frame(now: number): void {
    const dt = this.lastT ? Math.min(0.1, (now - this.lastT) / 1000) : 0;
    this.lastT = now;
    const st = this.st, k = 1 - Math.exp(-dt * 4);
    const ease = (a: number, b: number): number => (a < 0 ? b : a + (b - a) * k);
    // louvers: blades turn edge-on (90 deg) as the louver opens
    const la = ease(this.louverA, st.louverV);
    if (Math.abs(la - this.louverA) > 1e-4) {
      this.louverA = la;
      const NB = ServiceKit.NB, Wd = G.bodyWidth, zP = Wd / 2 + 0.14, RH = 1.3, yC = 3.25;
      for (let s = 0; s < 2; s++) for (let b = 0; b < NB; b++) {
        const side = s ? 1 : -1;
        this.q.setFromAxisAngle(this.v.set(1, 0, 0), side * la * Math.PI * 0.45);
        this.m4.compose(this.v.set(0, yC - RH / 2 + (b + 0.5) * (RH / NB), side * (zP + 0.07)), this.q, this.v2.set(4.1, RH / NB - 0.015, 0.012));
        this.louvers.setMatrixAt(s * NB + b, this.m4);
      }
      this.louvers.instanceMatrix.needsUpdate = true;
    }
    // dust covers: 0 hanging shut, 1 swung up 110 deg into a sun shade; the battery lid opens 100 deg
    // Rate-limited hinge travel with soft starts and stops at the end stops.
    const ca = this.coverA < 0 ? st.cover : this.coverA + THREE.MathUtils.clamp(st.cover - this.coverA, -dt, dt);
    const swing = THREE.MathUtils.smootherstep(ca, 0, 1);
    if (Math.abs(ca - this.coverA) > 1e-4) {
      this.coverA = ca;
      this.covers.forEach((h, i) => { h.rotation.x = -(i ? 1 : -1) * swing * 1.92; });
      this.lid.rotation.z = swing * 1.75;
    }
    this.osr.color.copy(OSR_CLEAN).lerp(DUSTY, Math.min(1, st.dustV * 1.4)); this.osr.roughness = 0.08 + 0.8 * st.dustV;
    this.osrTop.color.copy(OSR_CLEAN).lerp(DUSTY, Math.min(1, st.dustB * 1.4)); this.osrTop.roughness = 0.08 + 0.8 * st.dustB;
    // drawers: status light, the one being swapped blinks amber and slides out
    this.blink += dt;
    const pulse = 0.12 + 0.88 * (0.5 - 0.5 * Math.cos(this.blink * 2.5 * Math.PI));
    let moved = false;
    DRAWERS.forEach(([id, inst], i) => {
      const key = `${id}:${inst}`, swapping = st.swapping === key, failed = st.failed.includes(key);
      this.leds.setColorAt(i, swapping ? this.col.setRGB(4, 2, 0.2).multiplyScalar(pulse) : failed ? this.col.setRGB(5, 0.25, 0.15) : this.col.setRGB(0.2, 3, 0.5));
      const want = swapping ? 0.35 * THREE.MathUtils.smootherstep(Math.min(st.swapFrac, 1 - st.swapFrac), 0, 0.16) : 0;
      const sl = this.slide[i]! + (want - this.slide[i]!) * k;
      if (Math.abs(sl - this.slide[i]!) > 1e-4) {
        this.slide[i] = sl; moved = true;
        this.m4.copy(this.rest[i]!); this.v.copy(this.out[i]!).multiplyScalar(sl);
        const e = this.m4.elements; e[12] += this.v.x; e[13] += this.v.y; e[14] += this.v.z;
        this.drawers.setMatrixAt(i, this.m4); this.handles.setMatrixAt(i, this.m4);
      }
    });
    if (this.leds.instanceColor) this.leds.instanceColor.needsUpdate = true;
    if (moved) { this.drawers.instanceMatrix.needsUpdate = true; this.handles.instanceMatrix.needsUpdate = true; }
  }
  private readonly v2 = new THREE.Vector3();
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
  readonly bay = new THREE.PointLight(0x34d6ff, 14, 7, 2);
  private readonly lamps: THREE.Mesh[] = [];
  private diffBar: THREE.Group | null = null;
  /** belly pickup clamps (both detail levels) */
  readonly clamps = new PickupClamps();
  /** radiators, dust covers, LRU drawers, handrails (both detail levels) */
  readonly service = new ServiceKit();
  private lastT = 0;

  constructor() {
    const r = this.proc;
    this.root.add(this.proc, this.cad.root, this.clamps.root, this.service.root);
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
      // rocker-bogie emphasised: deep anodised box beams, large bearing bosses
      this.links.push(new Link(r, ROCKER_MAT, 0.5, 0.3, 0.34), new Link(r, ROCKER_MAT, 0.44, 0.28, 0.3),
        new Link(r, BOGIE_MAT, 0.4, 0.26, 0.28), new Link(r, BOGIE_MAT, 0.4, 0.26, 0.28));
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
    const cam = new THREE.Group(); cam.position.set(cx + 0.02, top + 0.5, 0); cam.rotation.z = SN.camTilt;
    cam.add(box(VMAT.v5, 0.13, 0.26, 0.26, 0, 0, 0));
    const lens = cylZ(VMAT.lens, 0.04, 0.06, 0.08, 0, 0); lens.rotation.y = Math.PI / 2; cam.add(lens);
    r.add(cam);
    const rib = box(MAT.white, 1, 0.006, 0.13); beam(rib, cx - 0.06, top + 0.45, 0, px + 0.1, py + 0.03, 0); r.add(rib);
    // ---- three range sensors: left, right, rear (V5 Distance Sensor: black body, two lens windows)
    const ds = (x: number, z: number, yaw: number): void => {
      const g = new THREE.Group(); g.position.set(x, SN.tofHeight, z); g.rotation.y = yaw;
      g.add(box(VMAT.v5, 0.19, 0.18, 0.41, 0, 0, 0));
      for (const dz of [-0.09, 0.09]) { const l = cylZ(VMAT.lens, 0.04, 0.02, 0.1, 0, dz); l.rotation.y = Math.PI / 2; g.add(l); }
      // Proposed low mounts are render-only additions shared by both detail levels.
      const support = box(MAT.frame, 1, 0.055, 0.055);
      beam(support, x, SN.tofHeight, z, x * 0.9, 1.3, Math.sign(z) * G.linkZ);
      this.root.add(g, support);
    };
    for (const m of BEAMS) ds(m.x, m.z, Math.atan2(-m.dz, m.dx));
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
    this.headlight = new THREE.SpotLight(0xfff1d8, 0, 90, SN.lampHalfAngle, 0.45, 2);
    this.headlight.position.set(L / 2 + 0.2, yD + 0.2, 0);
    this.headlight.target.position.set(L / 2 + 20, 0, 0);
    this.bay.position.set(-1.6, yD - 0.5, 0);
    this.root.add(this.headlight, this.headlight.target, this.bay);
    // Segmented clearance lamps on the crossmember. All lenses share one draw.
    const lights: THREE.BufferGeometry[] = [], bezels: THREE.BufferGeometry[] = [];
    const addLens = (x: number, y: number, z: number, w: number, h: number, d: number, rgb: number[]) => {
      const g = new THREE.BoxGeometry(w, h, d).translate(x, y, z);
      const c = new THREE.Float32BufferAttribute(new Float32Array(g.attributes.position!.count * 3), 3);
      for (let i = 0; i < c.count; i++) c.setXYZ(i, rgb[0]!, rgb[1]!, rgb[2]!);
      g.setAttribute('color', c); lights.push(g);
    };
    for (const side of [-1, 1]) {
      const x = -L / 2, z = side * 1.95;
      bezels.push(new THREE.BoxGeometry(0.13, 0.23, 0.82).translate(x, yD + 0.31, z));
      for (let i = 0; i < 5; i++) addLens(x - 0.072, yD + 0.33, z + side * (i - 2) * 0.15, 0.03, 0.066, 0.123, [8, 0.08, 0.02]); // red 8 (was 14): narrow bloom; low green keeps it red, not pink
      addLens(x - 0.072, yD + 0.245, z + side * 0.24, 0.03, 0.035, 0.24, [10, 2.0, 0.07]);
      bezels.push(new THREE.BoxGeometry(0.15, 0.16, 0.91).translate(x, yD + 0.11, side * 0.52));
      addLens(x - 0.08, yD + 0.11, side * 0.52, 0.03, 0.048, 0.83, [0.05, 5, 10]);
      addLens(x, yD + 0.029, side * 0.52, 0.08, 0.025, 0.83, [0.12, 4, 8]);
    }
    const housing = new THREE.Mesh(mergeGeometries(bezels)!, MAT.dark);
    housing.receiveShadow = true;
    this.root.add(housing, new THREE.Mesh(mergeGeometries(lights)!, new THREE.MeshBasicMaterial({vertexColors: true})));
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
  update(f: Float64Array, night: boolean, now = performance.now() / 1000): void {
    this.service.frame(now * 1000);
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
    this.headlight.intensity = night ? 215 : 0;
    // Under-deck work lamp: a cyan accent at night; in daylight a weak, near-neutral fill so the sunlit
    // ground doesn't get a saturated cyan pool under the rover.
    this.bay.intensity = night ? 17 : 5;
    this.bay.color.setHex(night ? 0x34d6ff : 0xc4dcf0);
    for (let k = 0; k < f[F.nCargo]!; k++) {
      if (f[F.cargo + k * CARGO_STRIDE + 4] === 1) this.bay.intensity = 0;
    }
    for (const l of this.lamps) l.visible = night;
    const dt = Math.min(0.1, Math.max(0, now - this.lastT)); this.lastT = now;
    this.clamps.update(f, dt);
    if (this.cad.root.visible) this.cad.update(f, night, now);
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
      const ao = o.getObjectByName('ao'); if (ao) ao.visible = !(ph === 1 || ph === 3 || ph === 4);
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
          const e = THREE.MathUtils.smootherstep(now - t0, 0, 0.4);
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

/**
 * Cargo cradle (after the 40-ft logistics module reference): two box-section skid beams on the ground, a cross truss,
 * curved saddles (cylinder) or flat bearers (box) and four splayed end legs with foot pads. Everything stays inside
 * the rover's wheel lane (|z| < tunnelHalf) so the rover can straddle it; the legs splay fore and aft, not sideways.
 */
function cradle(g: THREE.Group, len: number, R: number, ground: number, saddle: boolean, boxBottom = 0): void {
  const zs = Math.min(1.05, G.tunnelHalf - 0.35), top = ground + LV.skidH + 0.02, half = len / 2;
  for (const z of [-zs, zs]) {
    g.add(box(MAT.frame, len, 0.14, 0.22, 0, ground + 0.07, z));                 // skid beam
    g.add(box(SITE.rail, len * 0.98, 0.02, 0.23, 0, ground + 0.145, z));         // wear strip
  }
  const nB = Math.max(3, Math.round(len / 2.4));
  for (let i = 0; i < nB; i++) {
    const x = -half + 0.3 + (i * (len - 0.6)) / (nB - 1);
    g.add(box(MAT.frame, 0.16, 0.1, 2 * zs, x, ground + 0.07, 0));               // cross member
    if (i < nB - 1) {                                                           // X-bracing between members
      const xn = -half + 0.3 + ((i + 1) * (len - 0.6)) / (nB - 1);
      for (const sz of [-1, 1]) { const d = box(MAT.frame, 1, 0.05, 0.05); beam(d, x, ground + 0.08, -sz * zs, xn, ground + 0.08, sz * zs); g.add(d); }
    }
    if (saddle) {
      // curved saddle block hugging the hull bottom between +-55 deg, on two posts from the skids
      const sg = new THREE.CylinderGeometry(R + 0.06, R + 0.06, 0.22, 24, 1, true, Math.PI - 0.96, 1.92); sg.rotateZ(Math.PI / 2);
      const sd = new THREE.Mesh(sg, MAT.dark); sd.position.x = x; sd.castShadow = true; g.add(sd);
      for (const sz of [-1, 1]) g.add(box(MAT.frame, 0.18, -R * 0.55 - ground, 0.16, x, (ground - R * 0.55) / 2, sz * Math.min(zs, R * 0.8)));
    } else {
      g.add(box(MAT.frame, 0.2, Math.max(0.02, boxBottom - top), 2 * zs, x, (boxBottom + top) / 2, 0)); // flat bearer
    }
  }
  // four end legs: hinge high on the cradle end, splayed out along x to a round foot pad on the ground
  const hy = saddle ? -R * 0.35 : boxBottom + 0.3;
  for (const sx of [-1, 1]) for (const sz of [-1, 1]) {
    const ax = sx * (half - 0.2), az = sz * (zs - 0.05), fx = sx * (half + 0.9), fz = sz * (zs + 0.1);
    const up = box(MAT.frame, 1, 0.16, 0.16); beam(up, ax, hy, az, fx, ground + 0.12, fz); g.add(up);
    const st = box(MAT.frame, 1, 0.08, 0.08); beam(st, ax - sx * 0.9, ground + 0.15, az, sx * (half + 0.45), (hy + ground) / 2, (az + fz) / 2); g.add(st);
    const foot = new THREE.Mesh(new THREE.CylinderGeometry(0.42, 0.5, 0.08, 20), MAT.dark); foot.position.set(fx, ground + 0.04, fz); foot.castShadow = true; g.add(foot);
    g.add(cylZ(MAT.dark, 0.11, 0.22, ax, hy, az));                               // leg hinge
  }
}

/**
 * Belly pickup mechanism (render), shared by the CAD and procedural rovers. Everything hangs from the lift carriage
 * (root y = plate underside, it travels with the lift screws):
 * - a spreader: two box-section beams under the plate edges carrying the hinge brackets, actuator clevises, the pin
 *   lock flags and the status light bars;
 * - four saddle clamps: rigid arms on hinges, swung by outboard ball-screw actuators. On a cylinder their curved,
 *   rubber-lined saddle pads close on the hull shoulders at 50 deg; on a box or sled the flat pads bear on the side
 *   rails. They stow folded under the plate when nothing is carried. The spine pins still take the load (physics);
 *   the saddles stop the module swinging and walking on rough ground;
 * - pin lock flags (red open, green locked) and light bars: blue idle, amber while lowering onto a load, green carrying;
 * - a down-looking alignment camera with its ring light (reads the pad fiducials) and a cable drag chain from the deck.
 * Animation only: the poses follow the lift travel and the carried cargo's type.
 */
const PAD_PAINT = std(0xd4561e, 0.36, 0.55, { side: THREE.DoubleSide });
const PAD_LINER = std(0x18181a, 0.85, 0.0, { side: THREE.DoubleSide });

export class PickupClamps {
  readonly root = new THREE.Group();
  private readonly arms: { pivot: THREE.Group; tip: THREE.Group; arc: THREE.Object3D; flat: THREE.Object3D; barrel: THREE.Mesh; rod: THREE.Mesh; x: number; side: number }[] = [];
  private readonly flags: THREE.Mesh[] = [];
  private readonly lightMat = new THREE.MeshBasicMaterial({ color: new THREE.Color(0.2, 0.6, 2.5), toneMapped: false });
  private readonly flagOpen = new THREE.MeshBasicMaterial({ color: new THREE.Color(3.5, 0.25, 0.15), toneMapped: false });
  private readonly flagLocked = new THREE.MeshBasicMaterial({ color: new THREE.Color(0.25, 3.2, 0.6), toneMapped: false });
  private readonly chain: THREE.InstancedMesh;
  private readonly m4 = new THREE.Matrix4(); private readonly q = new THREE.Quaternion(); private readonly e = new THREE.Euler();
  private readonly p = new THREE.Vector3(); private readonly one = new THREE.Vector3(1, 1, 1);
  private eng = 0; private ang = 0; private shoeA = 0; private lock = 0; private lowering = 0; private lastLift = 0; private cyl = 1;
  private types: string[] = [];
  /** hinge station: under the spreader beams (z), below the plate (y); arm length to the saddle contact */
  private static readonly HZ = 0.62; private static readonly HY = -0.16; private static readonly ARM = 0.8;
  private static readonly CLEVIS_Z = 1.36; private static readonly CLEVIS_Y = -0.05; private static readonly RA = 0.55;
  private static readonly CHAIN_N = 24; private static readonly CHAIN_X = 2.3; private static readonly CHAIN_Z = 1.36;

  constructor() {
    const paint = std(0xd4561e, 0.36, 0.55), dark = MAT.dark, steel = VMAT.steel, rubber = VMAT.rubber;
    const beamMat = std(0x4a4e55, 0.42, 0.75);
    // spreader beams with end gussets and lightening holes (dark discs) along the web
    for (const side of [-1, 1]) {
      const z = side * PickupClamps.HZ;
      this.root.add(box(beamMat, 4.4, 0.14, 0.18, 0, -0.07, z));
      for (const x of [-2.2, 2.2]) this.root.add(box(beamMat, 0.06, 0.2, 0.3, x, -0.1, z));
      for (let k = -3; k <= 3; k++) {
        if (k === 0) continue;
        const h = cylZ(dark, 0.035, 0.19, k * 0.55, -0.07, z); this.root.add(h);
      }
      // light bars on the outer web, fore and aft
      for (const x of [-1.9, 1.9]) {
        const lb = new THREE.Mesh(BOX, this.lightMat); lb.scale.set(0.55, 0.03, 0.012); lb.position.set(x, -0.07, z + side * 0.097); this.root.add(lb);
      }
    }
    // saddle clamps
    for (const x of [-1.55, 1.55]) for (const side of [-1, 1]) {
      const z = side * PickupClamps.HZ;
      this.root.add(box(dark, 0.34, 0.12, 0.22, x, -0.13, z));                       // hinge bracket
      this.root.add(box(dark, 0.2, 0.1, 0.16, x, PickupClamps.CLEVIS_Y, side * PickupClamps.CLEVIS_Z)); // actuator clevis
      const pivot = new THREE.Group(); pivot.position.set(x, PickupClamps.HY, z);
      const pin = cylX(steel, 0.07, 0.42); pivot.add(pin);
      // rigid arm: tapered box beam along the pivot's local side*z, with a gusset at the root
      const A = PickupClamps.ARM;
      pivot.add(box(paint, 0.2, 0.16, A * 0.92, 0, 0, side * A * 0.46));
      pivot.add(box(paint, 0.12, 0.26, 0.22, 0, -0.04, side * 0.12));
      const tip = new THREE.Group(); tip.position.set(0, 0, side * A); pivot.add(tip);
      tip.add(cylX(steel, 0.06, 0.36));                                              // pad pin
      // curved saddle pad (cylinder): an arc of the hull radius, contact point at the origin, normal +y, liner inside
      const Rp = 1.56, span = 0.5;
      const arc = new THREE.Group();
      for (const [r, m] of [[Rp + 0.05, PAD_PAINT], [Rp + 0.005, PAD_LINER]] as const) {
        const g = new THREE.CylinderGeometry(r, r, 0.7, 14, 1, true, Math.PI / 2 - span / 2, span);
        g.rotateZ(Math.PI / 2); g.translate(0, -Rp, 0);
        const ms = new THREE.Mesh(g, m); ms.castShadow = true; arc.add(ms);
      }
      arc.add(box(paint, 0.7, 0.05, 0.3, 0, 0.07, 0));                               // pad backing plate
      tip.add(arc);
      // flat pad (box / sled side rail)
      const flat = new THREE.Group();
      flat.add(box(paint, 0.7, 0.08, 0.34, 0, 0.04, 0), box(rubber, 0.66, 0.02, 0.3, 0, -0.005, 0));
      tip.add(flat);
      // ball-screw actuator: barrel from the clevis, rod from the arm (both re-aimed every frame)
      const barrel = new THREE.Mesh(BOX, beamMat); barrel.scale.set(0.45, 0.13, 0.13); barrel.castShadow = true;
      const rod = new THREE.Mesh(BOX, steel); rod.scale.set(0.5, 0.06, 0.06); rod.castShadow = true;
      this.root.add(barrel, rod);
      this.arms.push({ pivot, tip, arc, flat, barrel, rod, x, side });
      this.root.add(pivot);
    }
    // pin lock flags beside each spine pin, on the outer beam face
    for (const x of [-LV.pinPitch / 2, LV.pinPitch / 2]) for (const side of [-1, 1]) {
      const f = new THREE.Mesh(BOX, this.flagOpen); f.scale.set(0.16, 0.03, 0.12); f.position.set(x, -0.02, side * (PickupClamps.HZ + 0.17));
      this.flags.push(f); this.root.add(f);
      this.root.add(cylZ(dark, 0.03, 0.08, x, -0.02, side * (PickupClamps.HZ + 0.11)));
    }
    // down-looking alignment camera with a ring light (reads the pad fiducials on the way down)
    const cam = new THREE.Group(); cam.position.set(0.25, -0.08, 0.42);
    cam.add(box(VMAT.v5, 0.2, 0.12, 0.16, 0, 0, 0));
    const lens = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.05, 0.05, 16), VMAT.lens); lens.position.y = -0.08; cam.add(lens);
    const ring = new THREE.Mesh(new THREE.TorusGeometry(0.075, 0.012, 6, 20), this.lightMat); ring.rotation.x = Math.PI / 2; ring.position.y = -0.1; cam.add(ring);
    this.root.add(cam);
    // drag chain: fixed length, one end on the deck, the other on the carriage end face; the loop rolls with the lift
    const link = new THREE.BoxGeometry(0.075, 0.06, 0.12);
    this.chain = new THREE.InstancedMesh(link, std(0x1d1f23, 0.55, 0.3), PickupClamps.CHAIN_N);
    this.chain.castShadow = true; this.chain.frustumCulled = false;
    this.root.add(this.chain);
    this.pose(0);
  }

  setTypes(t: readonly string[]): void { this.types = [...t]; }

  /** f: frame; lift travel and carried cargo pick the pose; dt smooths the motion. */
  update(f: Float64Array, dt: number): void {
    const lift = f[F.lift]!;
    this.root.position.y = G.deckUnderY - lift;
    let carried = -1;
    for (let k = 0; k < Math.min(this.types.length, f[F.nCargo]!); k++) if ((f[F.cargo + k * CARGO_STRIDE + 4]! | 0) === 1) carried = k;
    const T = carried >= 0 ? CARGO_TYPES[this.types[carried]!] : undefined;
    const H = PickupClamps.HZ, HY = PickupClamps.HY;
    // contact point (below the plate, out from the centre) and the pad normal angle from vertical
    let ang = -0.12, sa = 0; // stowed: arms folded flat under the plate, pads up
    if (T && T.handling === 'belly') {
      const axis = -(T.radius + LV.padH);
      let tz: number, ty: number;
      if (T.shape === 'cylinder') { const a = 50 * Math.PI / 180; tz = Math.sin(a) * (T.radius + 0.06); ty = axis + Math.cos(a) * (T.radius + 0.06); sa = a; }
      else { tz = T.width / 2 + 0.06; ty = axis + T.height / 2 - 0.15; sa = Math.PI / 2; }
      ang = Math.atan2(-(ty - HY), tz - H);
      this.cyl = T.shape === 'cylinder' ? 1 : 0;
    }
    const k = 1 - Math.exp(-dt * 2.5);
    this.eng += ((T ? 1 : 0) - this.eng) * k;
    this.ang += (ang - this.ang) * k; this.shoeA += (sa - this.shoeA) * k;
    // lock flags rotate a quarter turn as the pins lock; light bars: lowering onto a load (lift moving down) = amber
    this.lock += ((T ? 1 : 0) - this.lock) * (1 - Math.exp(-dt * 4));
    const dl = dt > 0 ? (lift - this.lastLift) / dt : 0; this.lastLift = lift;
    this.lowering += ((!T && lift > 0.05 && dl > 0.002 ? 1 : !T && lift > 0.3 ? 0.6 : 0) - this.lowering) * (1 - Math.exp(-dt * 3));
    this.pose(lift);
  }

  private pose(lift: number): void {
    const H = PickupClamps.HZ, A = PickupClamps.ARM, RA = PickupClamps.RA;
    for (const a of this.arms) {
      a.pivot.rotation.x = a.side * this.ang;
      a.tip.rotation.x = a.side * (this.shoeA - this.ang);
      a.arc.visible = this.cyl === 1; a.flat.visible = this.cyl !== 1;
      // actuator from the outboard clevis to the arm at RA of its length (pivot frame -> root frame by hand)
      const c = Math.cos(this.ang), s = Math.sin(this.ang), d = RA * A;
      const ay = PickupClamps.HY - s * d, az = a.side * (H + c * d);
      const cy = PickupClamps.CLEVIS_Y, cz = a.side * PickupClamps.CLEVIS_Z;
      const L = Math.hypot(ay - cy, az - cz);
      beam(a.barrel, a.x, cy, cz, a.x, cy + (ay - cy) * Math.min(1, 0.45 / L), cz + (az - cz) * Math.min(1, 0.45 / L));
      a.barrel.scale.y = a.barrel.scale.z = 0.13;
      beam(a.rod, a.x, ay, az, a.x, ay + (cy - ay) * Math.min(1, 0.5 / L), az + (cz - az) * Math.min(1, 0.5 / L));
      a.rod.scale.y = a.rod.scale.z = 0.06;
    }
    const lk = THREE.MathUtils.smootherstep(this.lock, 0, 1);
    for (const fl of this.flags) { fl.rotation.y = lk * Math.PI / 2; fl.material = lk > 0.5 ? this.flagLocked : this.flagOpen; }
    const g = this.eng, w = this.lowering;
    // idle blue -> amber while lowering -> green when carrying (HDR values feed the bloom)
    this.lightMat.color.setRGB(0.2 + 3.2 * w * (1 - g) + 0.3 * g, 0.6 + 1.6 * w * (1 - g) + 2.6 * g, 2.5 * (1 - w) * (1 - g) + 0.5 * g);
    // drag chain: fixed length Lc, ends at the deck (y = lift in this frame) and on the plate end face
    const N = PickupClamps.CHAIN_N, r = 0.1, Lc = 1.1, x0 = PickupClamps.CHAIN_X, z = PickupClamps.CHAIN_Z;
    const yF = lift, yM = -0.05, xF = x0 + 2 * r, xM = x0;
    const yc = (yF + yM - Lc + Math.PI * r) / 2; // loop centre height
    const a1 = Math.max(0, yF - yc), a2 = Math.max(0, yM - yc), tot = a1 + Math.PI * r + a2;
    for (let i = 0; i < N; i++) {
      const u = ((i + 0.5) / N) * tot;
      let x: number, y: number, rot: number;
      if (u < a1) { x = xF; y = yF - u; rot = Math.PI / 2; }
      else if (u < a1 + Math.PI * r) { const t = (u - a1) / r; x = x0 + r + r * Math.cos(t); y = yc - r * Math.sin(t); rot = Math.PI / 2 + t; }
      else { x = xM; y = yc + (u - a1 - Math.PI * r); rot = -Math.PI / 2; }
      this.p.set(x, y, z); this.e.set(0, 0, rot); this.q.setFromEuler(this.e);
      this.chain.setMatrixAt(i, this.m4.compose(this.p, this.q, this.one));
    }
    this.chain.instanceMatrix.needsUpdate = true;
  }
}

/** Spine pad on the module top: the physics pad height, long enough for both pin sockets at the sim's pin pitch. */
/** Fiducial tag (AprilTag-like 6 x 6 code in a black border) for the spreader's alignment camera; two codes. */
function tagMap(): THREE.CanvasTexture | null {
  const t = canvasTex(256, 128, (g) => {
    g.fillStyle = '#f2f2ee'; g.fillRect(0, 0, 256, 128);
    const codes = [0x9a5c3e1b7, 0x6c39d25e4];
    for (let k = 0; k < 2; k++) {
      const x0 = k * 128 + 8, s = 112 / 10;
      g.fillStyle = '#0b0b0c'; g.fillRect(x0, 8, 112, 112);
      g.fillStyle = '#f2f2ee';
      for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) if ((codes[k]! / 2 ** (i * 6 + j)) % 2 >= 1) g.fillRect(x0 + (2 + i) * s, 8 + (2 + j) * s, s, s);
    }
  }, true);
  if (t) { t.wrapS = t.wrapT = THREE.ClampToEdgeWrapping; t.magFilter = THREE.NearestFilter; }
  return t;
}
const tagTex = tagMap();
const TAG_MAT = std(0xffffff, 0.9, 0.0, tagTex ? { map: tagTex } : {});
const SOCKET_RING = new THREE.TorusGeometry(LV.pinDia * 0.95, 0.035, 8, 24).rotateX(Math.PI / 2);
const SOCKET_CONE = new THREE.CylinderGeometry(LV.pinDia * 0.95, LV.pinDia * 0.55, 0.05, 20, 1, true);

/**
 * Spine pad on the module top: the physics pad height, long enough for both pin sockets at the sim's pin pitch. Each
 * socket has a chamfered lead-in cone and a steel collar; two fiducial tags between them give the spreader camera
 * the pad's pose on the way down.
 */
function spinePad(g: THREE.Group, top: number): void {
  g.add(box(MAT.orange, LV.pinPitch + 0.9, LV.padH, 0.6, 0, top + LV.padH / 2, 0));
  const y = top + LV.padH;
  for (const x of [-LV.pinPitch / 2, LV.pinPitch / 2]) {
    const s = new THREE.Mesh(new THREE.CylinderGeometry(LV.pinDia * 0.55, LV.pinDia * 0.55, 0.01, 20), MAT.dark);
    s.position.set(x, y + 0.004, 0); g.add(s);
    const cone = new THREE.Mesh(SOCKET_CONE, MAT.dark); cone.position.set(x, y - 0.015, 0); g.add(cone);
    const ring = new THREE.Mesh(SOCKET_RING, VMAT.steel); ring.position.set(x, y + 0.01, 0); ring.castShadow = true; g.add(ring);
  }
  const tag = new THREE.Mesh(new THREE.PlaneGeometry(1.0, 0.5).rotateX(-Math.PI / 2), TAG_MAT); tag.position.set(0, y + 0.006, 0); g.add(tag);
}

/** Saddle strike plates where the spreader's clamp pads land: curved on a cylinder hull at +-50 deg, flat on rails. */
function strikePlates(g: THREE.Group, T: { shape: string; radius: number; width: number; height: number }): void {
  for (const x of [-1.55, 1.55]) for (const side of [-1, 1]) {
    if (T.shape === 'cylinder') {
      const a = 50 * Math.PI / 180, th = side > 0 ? Math.PI / 2 - a : Math.PI / 2 + a, span = 0.42;
      const q = new THREE.CylinderGeometry(T.radius + 0.018, T.radius + 0.018, 0.78, 10, 1, true, th - span / 2, span); q.rotateZ(Math.PI / 2);
      const m = new THREE.Mesh(q, PAD_LINER); m.position.x = x; g.add(m);
    } else g.add(box(MAT.dark, 0.78, 0.42, 0.03, x, T.height / 2 - 0.15, side * (T.width / 2 + 0.02)));
  }
}

const cargoMats = new Map<number, THREE.MeshStandardMaterial>();
/** Module skin in its paint colour over the hull panel map (seams, rivets, grime), one material per colour. */
function cargoSkin(color: number): THREE.MeshStandardMaterial {
  let m = cargoMats.get(color);
  if (!m) { m = std(color, 0.58, 0.12, hullTex ? { map: hullTex } : {}); cargoMats.set(color, m); }
  return m;
}

function cargoMesh(type: string): THREE.Object3D {
  const T = CARGO_TYPES[type];
  const g = new THREE.Group();
  if (!T) return g;
  const body = cargoSkin(T.color);
  if (T.shape === 'cylinder') {
    const L = T.length, R = T.radius, circ = 2 * Math.PI * R;
    const c = new THREE.Mesh(scaleUV((() => { const q = new THREE.CylinderGeometry(R, R, L - 1.2, 48, 1); q.rotateZ(Math.PI / 2); return q; })(), circ / TILE, (L - 1.2) / TILE), body);
    g.add(c);
    for (const s of [-1, 1]) {
      const dome = new THREE.Mesh(new THREE.SphereGeometry(R, 40, 12, 0, Math.PI * 2, 0, Math.PI / 2), body);
      dome.scale.set(1, 0.4, 1); dome.rotation.z = -s * Math.PI / 2; dome.position.x = s * (L / 2 - 0.6); g.add(dome);
    }
    // ring frames, longerons between them, MLI patch over the avionics bay
    for (const x of [-L / 2 + 0.9, -L / 6, L / 6, L / 2 - 0.9]) { const ring = cylX(MAT.frame, R + 0.04, 0.25, 48); ring.position.x = x; g.add(ring); }
    for (let k = 0; k < 8; k++) {
      const a = (k / 8) * Math.PI * 2 + Math.PI / 8; if (Math.abs(Math.cos(a)) > 0.85 || (Math.sin(a) < -0.9)) continue; // clear the stencil band and the skids
      const lg = box(MAT.frame, L - 2.0, 0.07, 0.07, 0, Math.sin(a) * (R + 0.03), Math.cos(a) * (R + 0.03)); g.add(lg);
    }
    const mli = new THREE.Mesh(scaleUV(new THREE.CylinderGeometry(R + 0.02, R + 0.02, 2.4, 32, 1, true, 0.3, 1.6), 1.6 * R / 1.5, 2.4 / 1.5), SITE.mli);
    mli.rotation.z = Math.PI / 2; mli.position.x = -L / 2 + 2.2; g.add(mli);
    // berthing collar on the leading end (hatch ring + guide petals), spine pad on top
    const collar = cylX(MAT.dark, 0.9, 0.4, 32); collar.position.x = L / 2 - 0.1; g.add(collar);
    const hatch = cylX(MAT.frame, 0.7, 0.44, 32); hatch.position.x = L / 2 - 0.1; g.add(hatch);
    for (let k = 0; k < 4; k++) { const a = (k / 4) * Math.PI * 2 + Math.PI / 4; const pt = box(MAT.frame, 0.35, 0.3, 0.06, L / 2 + 0.15, Math.sin(a) * 0.85, Math.cos(a) * 0.85); pt.rotation.x = -a; g.add(pt); }
    spinePad(g, R);
    strikePlates(g, T);
    // handrails along both upper flanks, stencil and hazard band on each side
    for (const z of [-1, 1]) {
      const yy = R * 0.62, zz = z * R * 0.8;
      handrail(g, -L / 2 + 1.6, yy, zz, -L / 2 + 4.2, yy, zz, 0, z, 0.14);
      handrail(g, L / 2 - 4.2, yy, zz, L / 2 - 1.6, yy, zz, 0, z, 0.14);
      const d = decalCyl(R + 0.012, 2.4, 2.4, 0, 0.03); d.position.x = 1.2; if (z < 0) d.rotation.y = Math.PI; g.add(d);
      const hz = decalCyl(R + 0.012, 1.1, 0.35, 1, -0.37); hz.position.x = L / 2 - 1.5; if (z < 0) { hz.rotation.y = Math.PI; } g.add(hz);
    }
    cradle(g, L - 1.2, R, -(LV.skidH + R), true);
  } else if (T.shape === 'box' || T.shape === 'podrack') {
    const L = T.length, H = T.height, Wd = T.width;
    if (T.shape === 'box') {
      g.add(wbox(body, L, H, Wd, 0, 0, 0));
      for (let x = -L / 2 + 0.3; x < L / 2; x += 0.3) g.add(box(body, 0.1, H * 0.9, Wd + 0.05, x, 0, 0)); // corrugation
      for (const sx of [-1, 1]) for (const sy of [-1, 1]) for (const sz of [-1, 1]) g.add(box(MAT.dark, 0.18, 0.16, 0.18, sx * (L / 2 - 0.09), sy * (H / 2 - 0.08), sz * (Wd / 2 - 0.09))); // ISO corner castings
      for (const z of [-1, 1]) { const d = decal(1.8, 1.8, 0); d.position.set(-L / 4, 0.1, z * (Wd / 2 + 0.035)); if (z < 0) d.rotation.y = Math.PI; g.add(d); }
      for (const sz of [-0.35, 0.35]) g.add(box(MAT.frame, 0.06, H * 0.85, 0.05, L / 2 + 0.04, 0, sz * Wd)); // door locking bars
    } else {
      g.add(box(MAT.frame, L, 0.15, Wd, 0, -H / 2 + 0.1, 0));
      for (const x of [-L / 2 + 0.05, L / 2 - 0.05]) for (const z of [-Wd / 2 + 0.05, Wd / 2 - 0.05]) g.add(box(MAT.frame, 0.1, H, 0.1, x, 0, z)); // rack posts
      if (type === 'single') {
        const y = -H / 2 + 0.48;
        g.add(wbox(body, 1.2192, 0.6096, 0.6096, 0, y, 0, 3));
        for (const x of [-0.4, 0.4]) g.add(box(SITE.rail, 0.065, 0.63, 0.63, x, y, 0));
      } else for (let i = 0; i < 6; i++) for (let j = 0; j < 2; j++) for (let k = 0; k < 2; k++) {
        g.add(wbox(body, 0.85, 1.1, 1.0, -L / 2 + 0.55 + i * 1.0, -H / 2 + 0.75 + k * 1.15, (j - 0.5) * 1.15, 3));
        g.add(box(SITE.rail, 0.87, 0.05, 1.02, -L / 2 + 0.55 + i * 1.0, -H / 2 + 0.75 + k * 1.15 + 0.3, (j - 0.5) * 1.15)); // tie-down strap
      }
    }
    // ring-adapter sled
    for (const x of [-L / 2 - 0.6, L / 2 + 0.6]) { const ring = cylX(MAT.frame, T.radius, 0.3, 32, true); ring.position.x = x; g.add(ring); }
    // sled: the same cradle frame as the 40-ft module (skid beams, cross truss, end legs), flat bearers for the box
    cradle(g, CARGO_PARAMS.sledLength.value, T.radius, -(LV.skidH + T.radius), false, -H / 2);
    // spine: a beam from the container roof up to the pad the pins land in
    g.add(box(MAT.frame, LV.pinPitch + 0.6, T.radius - H / 2, 0.35, 0, (T.radius + H / 2) / 2, 0));
    spinePad(g, T.radius);
    strikePlates(g, T);
  } else {
    g.add(wbox(body, T.length, T.height, T.width, 0, 0, 0, 2));
    g.add(box(MAT.frame, 0.2, 0.2, 0.2, 0, T.height / 2 + 0.1, 0));
    for (const sx of [-1, 1]) for (const sz of [-1, 1]) g.add(box(MAT.dark, 0.12, T.height * 0.96, 0.12, sx * (T.length / 2 - 0.04), 0, sz * (T.width / 2 - 0.04)));
    for (const z of [-1, 1]) { const d = decal(0.8, 0.8, 0); d.position.set(0, 0, z * (T.width / 2 + 0.005)); if (z < 0) d.rotation.y = Math.PI; g.add(d); }
  }
  bakeInPlace(g);
  // soft contact shadow under the skids while parked (hidden while carried)
  const bb = new THREE.Box3().setFromObject(g), sz = bb.getSize(new THREE.Vector3());
  const ao = contactAO(sz.x, sz.z, bb.min.y + 0.02); ao.name = 'ao'; g.add(ao);
  return g;
}

/** Dock pad top: sintered-regolith concrete with a yellow alignment ring, approach chevrons and the PWR DOCK marking. */
function dockPadMap(): THREE.CanvasTexture | null {
  const t = canvasTex(1024, 1024, (g, rnd) => {
    g.fillStyle = '#9a968f'; g.fillRect(0, 0, 1024, 1024);
    for (let i = 0; i < 9000; i++) { const v = 120 + rnd() * 70 | 0; g.fillStyle = `rgba(${v},${v - 3},${v - 8},0.35)`; g.fillRect(rnd() * 1024, rnd() * 1024, 1 + rnd() * 4, 1 + rnd() * 4); }
    // tyre scuffs along the approach (u = along the heading after the slab's rotation)
    for (let i = 0; i < 60; i++) { g.fillStyle = `rgba(60,58,54,${0.05 + rnd() * 0.08})`; g.fillRect(0, 512 + (rnd() < 0.5 ? -1 : 1) * (230 + rnd() * 30), 1024, 6 + rnd() * 18); }
    g.strokeStyle = 'rgba(80,78,74,0.35)'; g.lineWidth = 2;                      // slab joints
    for (let p = 128; p < 1024; p += 128) { g.beginPath(); g.moveTo(p, 0); g.lineTo(p, 1024); g.stroke(); g.beginPath(); g.moveTo(0, p); g.lineTo(1024, p); g.stroke(); }
    g.strokeStyle = '#d9ad12'; g.lineWidth = 18; g.beginPath(); g.arc(512, 512, 470, 0, Math.PI * 2); g.stroke();
    g.lineWidth = 8; g.beginPath(); g.arc(512, 512, 150, 0, Math.PI * 2); g.stroke();
    g.fillStyle = '#d9ad12';
    for (let k = 0; k < 4; k++) { const x = 120 + k * 70; g.beginPath(); g.moveTo(x, 470); g.lineTo(x + 40, 512); g.lineTo(x, 554); g.lineTo(x + 20, 554); g.lineTo(x + 60, 512); g.lineTo(x + 20, 470); g.fill(); }
    g.fillStyle = 'rgba(240,240,236,0.92)'; g.font = 'bold 72px Arial, sans-serif'; g.textAlign = 'center';
    g.save(); g.translate(512, 800); g.fillText('PWR DOCK 1', 0, 0); g.restore();
    for (let i = 0; i < 20000; i++) { g.fillStyle = `rgba(120,115,108,${rnd() * 0.25})`; g.fillRect(rnd() * 1024, rnd() * 1024, 2, 2); } // dust over the paint
  }, true);
  // the cylinder cap maps u mirrored: flip so the marking reads right way round from above
  if (t) { t.wrapS = t.wrapT = THREE.ClampToEdgeWrapping; t.repeat.set(-1, 1); t.offset.set(1, 0); }
  return t;
}

const PORT_COLORS = [0x555555, 0xffc400, 0xff7a00, 0x2f7dff, 0x2fd4ff, 0x3ddc84];

/** Dust shed at the power dock, local axes: x along the approach, z across. Arched fabric roof on ribs, regolith-berm
 *  side walls, strip curtains at the open ends, hung high enough for the rover to drive under the top part. */
function dustShed(): THREE.Group {
  const g = new THREE.Group();
  const hw = WP.shedHalfW, hl = WP.shedHalfL, H = WP.shedWallH, R = WP.shedRise, T = WP.shedWallT;
  const fabric = std(0xcfc8b8, 0.85, 0.05, { side: THREE.DoubleSide });
  const curtain = std(0x9a968c, 0.8, 0.05, { side: THREE.DoubleSide });
  for (const sz of [-1, 1]) {
    g.add(box(fabric, hl * 2, H, T, 0, H / 2, sz * hw));
    const berm = new THREE.Mesh(new THREE.CylinderGeometry(0.01, 1.0, hl * 2, 3, 1), SITE.regolith); // low bank against the outer foot
    berm.rotation.z = Math.PI / 2; berm.scale.set(1, 1, 0.8); berm.position.set(0, 0.35, sz * (hw + 0.55)); berm.castShadow = true; g.add(berm);
  }
  const n = 8, arch = (i: number): [number, number] => { const a = (i / n) * Math.PI; return [-hw * Math.cos(a), H + R * Math.sin(a)]; };
  for (let i = 0; i < n; i++) {
    const [z0, y0] = arch(i), [z1, y1] = arch(i + 1);
    const skin = box(fabric, hl * 2, 0.06, Math.hypot(z1 - z0, y1 - y0) + 0.02, 0, (y0 + y1) / 2, (z0 + z1) / 2);
    skin.rotation.x = -Math.atan2(y1 - y0, z1 - z0); g.add(skin);
    for (let k = 0; k <= 3; k++) { const x = -hl + (k * hl * 2) / 3; const rib = box(MAT.frame, 1, 0.14, 0.14); beam(rib, x, y0 + 0.07, z0, x, y1 + 0.07, z1); g.add(rib); }
  }
  for (let k = 0; k <= 3; k++) for (const sz of [-1, 1]) g.add(box(MAT.frame, 0.16, H, 0.16, -hl + (k * hl * 2) / 3, H / 2, sz * (hw + T / 2)));
  // strip curtains: hung from the eave line at both ends, down to just above the antenna
  const strips = 16, w = (hw * 2) / strips;
  for (const sx of [-1, 1]) {
    g.add(box(MAT.frame, 0.14, 0.14, hw * 2, sx * hl, H, 0));
    for (let i = 0; i < strips; i++) g.add(box(curtain, 0.03, H - 5.4, w * 0.9, sx * hl, (H + 5.4) / 2, -hw + w * (i + 0.5)));
  }
  g.traverse((o) => { o.castShadow = true; o.receiveShadow = true; });
  return g;
}

/** Habitat with its berthing ports and vestibules, the power dock with its sun-tracking arrays, relay mast, lander. */
export class SiteModels {
  readonly root = new THREE.Group();
  private readonly portRings: THREE.Mesh[] = [];
  private readonly portMats: THREE.MeshStandardMaterial[] = [];
  private readonly arrays: THREE.Group[] = [];
  private readonly lastState: number[] = [];
  private couplerLed: THREE.MeshBasicMaterial | null = null;
  private stage: THREE.Group | null = null; private head: THREE.Group | null = null;
  private readonly column: THREE.Mesh[] = []; private readonly lids: THREE.Mesh[] = [];
  private heading = 0; private dockX = 0; private dockZ = 0;

  /** Coupler at engage progress u: lids slide apart, the stage moves (dx, dz in shed axes) under the receiver, the column rises. */
  private poseCoupler(u: number, dx: number, dz: number): void {
    if (!this.stage || !this.head) return;
    const ease = (a: number, b: number): number => THREE.MathUtils.smootherstep(u, a, b);
    const open = ease(0, 0.3), move = ease(0.2, 0.55), up = ease(0.45, 1);
    this.lids.forEach((l, i) => { l.position.z = (i ? 1 : -1) * (0.4 + 0.9 * open); });
    this.stage.position.set(dx * move, 0, dz * move);
    // head top stops ~2 cm under the deck (deckUnderY above the ground; the shed group sits 0.08 m up)
    const top = 0.16 + (G.deckUnderY - 0.08 - 0.02 - 0.08 - 0.16) * up;
    this.head.position.y = top;
    const seg = Math.max(0.04, (top - 0.1) / this.column.length);
    this.column.forEach((c, i) => { c.scale.y = seg; c.position.y = 0.1 + seg * (i + 0.5); c.visible = top > 0.2; });
  }

  constructor(sc: StaticScene, heightAt: (x: number, z: number) => number) {
    const s = sc.site;
    // habitat
    const hab = new THREE.Group();
    const hy = heightAt(s.hab.x, s.hab.z);
    hab.position.set(s.hab.x, hy, s.hab.z); hab.rotation.y = s.heading;
    const HD = WP.habDepth, HH = WP.habHeight, HW = WP.habWidth;
    // quilted MLI-clad shell on a darker plinth, roof parapet, corner posts
    hab.add(wbox(SITE.mli, HD, HH - 0.6, HW, 0, 0.6 + (HH - 0.6) / 2, 0));
    hab.add(wbox(SITE.hull, HD + 0.3, 0.6, HW + 0.3, 0, 0.3, 0));
    hab.add(wbox(SITE.hull, HD + 0.2, 0.35, HW + 0.2, 0, HH + 0.175, 0));
    for (const sx of [-1, 1]) for (const sz of [-1, 1]) hab.add(wbox(SITE.hull, 0.5, HH + 0.2, 0.5, sx * (HD / 2 + 0.05), (HH + 0.2) / 2, sz * (HW / 2 + 0.05)));
    // front face (+x, toward the ports): solar facade panels in frames, airlock hatch, stencil, handrails
    for (let i = -2; i <= 2; i++) {
      if (i === 0) continue;
      hab.add(box(MAT.frame, 0.12, 2.9, 3.9, HD / 2 + 0.06, HH * 0.65, i * 5));
      const pnl = new THREE.Mesh(scaleUV(new THREE.PlaneGeometry(3.6, 2.6), 3.6 / 0.6, 2.6 / 0.6), SITE.cells); pnl.rotation.y = Math.PI / 2; pnl.position.set(HD / 2 + 0.125, HH * 0.65, i * 5); hab.add(pnl);
    }
    hab.add(box(MAT.frame, 0.5, 3.4, 2.6, HD / 2 + 0.25, 1.9, 0), box(MAT.dark, 0.1, 2.8, 2.0, HD / 2 + 0.52, 1.9, 0));
    for (const z of [-1.35, 1.35]) handrail(hab, HD / 2 + 0.5, 0.9, z, HD / 2 + 0.5, 3.2, z, 0, Math.sign(z), 0.1);
    { const d = decal(3.2, 3.2, 0); d.rotation.y = Math.PI / 2; d.position.set(HD / 2 + 0.02, HH * 0.25 + 0.6, -7.5); hab.add(d); }
    { const d = decal(2.6, 0.5, 1); d.rotation.y = Math.PI / 2; d.position.set(HD / 2 + 0.53, 3.75, 0); hab.add(d); }
    // side faces: handrail runs and service panels; back face: lit portholes
    for (const sz of [-1, 1]) {
      handrail(hab, -HD / 2 + 1.5, 2.2, sz * (HW / 2), HD / 2 - 1.5, 2.2, sz * (HW / 2), 0, sz, 0.12);
      for (const x of [-4, 4]) hab.add(wbox(SITE.hull, 2.2, 1.6, 0.12, x, 1.6, sz * (HW / 2 + 0.06), 3));
      const d = decal(3.0, 3.0, 0); d.position.set(0, HH * 0.6, sz * (HW / 2 + 0.02)); if (sz < 0) d.rotation.y = Math.PI; hab.add(d);
    }
    for (let i = -2; i <= 2; i++) {
      hab.add(box(MAT.frame, 0.16, 0.8, 2.5, -HD / 2 - 0.06, HH * 0.55, i * 5));
      hab.add(box(MAT.window, 0.12, 0.5, 2.2, -HD / 2 - 0.1, HH * 0.55, i * 5)); // lit portholes on the back face
    }
    // roof: radiator panels on stand-offs, ECLSS boxes, comms mast and dish, beacon
    for (let k = 0; k < 4; k++) {
      const x = -HD / 2 + 2.5 + k * 3.6;
      hab.add(box(SITE.radiator, 3.0, 0.08, HW * 0.7, x, HH + 1.25, 0));
      for (const z of [-HW * 0.3, 0, HW * 0.3]) hab.add(box(MAT.frame, 0.12, 0.9, 0.12, x, HH + 0.75, z));
    }
    hab.add(wbox(SITE.hull, 2.6, 1.4, 3.2, -HD / 2 + 2.0, HH + 1.05, HW / 2 - 2.6, 3), wbox(SITE.hull, 2.0, 1.0, 2.0, HD / 2 - 2.0, HH + 0.85, -HW / 2 + 2.2, 3));
    hab.add(box(MAT.frame, 0.2, 3.4, 0.2, HD / 2 - 2.0, HH + 2.05, HW / 2 - 2.0));
    { const dish = new THREE.Mesh(new THREE.SphereGeometry(0.9, 20, 8, 0, Math.PI * 2, 0, 0.9), MAT.white); dish.position.set(HD / 2 - 2.0, HH + 3.8, HW / 2 - 2.0); dish.rotation.x = -1.1; hab.add(dish); }
    { const b = new THREE.Mesh(new THREE.SphereGeometry(0.14, 10, 8), MAT.beacon); b.position.set(HD / 2 - 2.0, HH + 3.25, HW / 2 - 2.0); hab.add(b); }
    hab.add(contactAO(HD + 0.3, HW + 0.3, 0.03));
    this.root.add(bakeInPlace(hab));
    // ports: collar ring at the port centre, vestibule tube back to the face
    const P = sc.ports;
    const yaw = Math.atan2(-P.az, P.ax);
    // vestibule: quilted MLI tube with two frame rings and a hatch flange, one merged geometry per material
    const vestG = scaleUV(new THREE.CylinderGeometry(1.75, 1.75, PT.vestibuleLen, 36, 1, false), (2 * Math.PI * 1.75) / 1.5, PT.vestibuleLen / 1.5); vestG.rotateZ(Math.PI / 2);
    const ribG = mergeGeometries([0.15, PT.vestibuleLen - 0.15, PT.vestibuleLen + 0.02].map((x, k) => {
      const q = new THREE.CylinderGeometry(k === 2 ? 1.95 : 1.82, k === 2 ? 1.95 : 1.82, k === 2 ? 0.12 : 0.18, 36, 1, true); q.rotateZ(Math.PI / 2); q.translate(x, 0, 0); return q;
    }))!;
    const ringG = new THREE.TorusGeometry(1.65, 0.16, 10, 36); ringG.rotateY(Math.PI / 2);
    for (let k = 0; k < P.x.length; k++) {
      const g = new THREE.Group();
      g.position.set(P.x[k]!, P.y, P.z[k]!); g.rotation.y = yaw;
      const v = new THREE.Mesh(vestG, SITE.mli); v.position.x = PT.vestibuleLen / 2; v.castShadow = true; v.receiveShadow = true; g.add(v);
      const rb = new THREE.Mesh(ribG, MAT.frame); rb.castShadow = true; rb.receiveShadow = true; g.add(rb);
      const m = std(PORT_COLORS[0]!, 0.4, 0.3, { emissive: PORT_COLORS[0]!, emissiveIntensity: 3.5 });
      const ring = new THREE.Mesh(ringG, m); g.add(ring);
      this.portRings.push(ring); this.portMats.push(m); this.lastState.push(-1);
      this.root.add(g);
    }
    // power dock: pad slab, coupler post, two sun-tracking array masts
    const dz = s.flat.find((f) => f.id === 'dock');
    const dy = heightAt(s.dock.x, s.dock.z);
    const slabR = dz ? Math.min(dz.r * 0.6, 9) : 7;
    const slabSide = std(0x8f8c86, 0.92, 0.0);
    const slabTop = std(0xffffff, 0.9, 0.0, { map: dockPadMap(), roughnessMap: rough ?? null });
    const slab = new THREE.Mesh(new THREE.CylinderGeometry(slabR, slabR + 0.3, 0.12, 64), [slabSide, slabTop, slabSide]);
    slab.position.set(s.dock.x, dy + 0.02, s.dock.z); slab.rotation.y = s.heading; slab.receiveShadow = true; this.root.add(slab);
    // dust shed over the pad and the self-aligning wireless coupler in its floor
    {
      const g = new THREE.Group(); g.position.set(s.dock.x, dy + 0.08, s.dock.z); g.rotation.y = s.heading;
      g.add(bakeInPlace(dustShed()));
      // coupler: floor housing, two lid halves, an XY stage carrying a telescopic column with the transmitter head
      const base = new THREE.Group();
      for (const z of [-1, 1]) base.add(box(MAT.frame, 2.6, 0.14, 0.12, 0, 0.07, z * 0.86), box(MAT.frame, 0.12, 0.14, 1.84, z * 1.36, 0.07, 0));
      for (const z of [-1, 1]) { const hz = decal(2.5, 0.12, 1); hz.position.set(0, 0.08, z * 0.925); if (z < 0) hz.rotation.y = Math.PI; base.add(hz); }
      base.add(box(MAT.dark, 2.6, 0.02, 1.6, 0, 0.01, 0));
      g.add(bakeInPlace(base));
      for (const z of [-1, 1]) { const lid = box(MAT.white, 2.5, 0.04, 0.78, 0, 0.17, z * 0.4); g.add(lid); this.lids.push(lid); }
      const stage = new THREE.Group();
      stage.add(box(MAT.frame, 0.7, 0.1, 0.7, 0, 0.07, 0));
      const radii = [0.17, 0.13, 0.09];
      radii.forEach((r, i) => { const seg = cylY(i === 1 ? MAT.dark : MAT.frame, r, 1, 0, 0, 0); stage.add(seg); this.column.push(seg); });
      const head = new THREE.Group();
      head.add(cylY(MAT.dark, 0.42, 0.1, 0, 0, 0), cylY(MAT.gold, 0.34, 0.04, 0, 0.06, 0));
      this.couplerLed = new THREE.MeshBasicMaterial({ color: new THREE.Color(5, 1.2, 0.1) });
      const led = new THREE.Mesh(new THREE.TorusGeometry(0.43, 0.025, 8, 32), this.couplerLed); led.rotation.x = Math.PI / 2; head.add(led);
      stage.add(head); this.head = head;
      g.add(stage); this.stage = stage;
      this.heading = s.heading; this.dockX = s.dock.x; this.dockZ = s.dock.z;
      this.poseCoupler(0, 0, 0);
      this.root.add(g);
    }
    for (const m of s.dockMasts) {
      const g = new THREE.Group();
      const my = heightAt(m.x, m.z);
      g.position.set(m.x, my, m.z);
      // lattice mast on a footing, gimbal head; the wing: cell blanket on a white backsheet, frame, back trusses
      g.add(wbox(SITE.truss, 0.45, 7, 0.45, 0, 3.5, 0, 0.45), box(MAT.frame, 0.06, 7, 0.06, 0, 3.5, 0));
      g.add(box(MAT.dark, 1.1, 0.4, 1.1, 0, 0.2, 0), cylY(MAT.frame, 0.32, 0.5, 0, 7.0, 0), contactAO(1.4, 1.4, 0.03));
      const arr = new THREE.Group(); arr.position.y = 7.2;
      const blanket = new THREE.Mesh(scaleUV(new THREE.PlaneGeometry(9, 5.5), 9 / 0.6, 5.5 / 0.6), SITE.cells); blanket.rotation.y = Math.PI / 2; blanket.position.x = 0.041; arr.add(blanket);
      arr.add(box(SITE.backsheet, 0.08, 5.5, 9, 0, 0, 0));
      for (const zz of [-4.55, 4.55]) arr.add(box(MAT.frame, 0.12, 5.7, 0.1, 0, 0, zz));
      for (const yy of [-2.8, 2.8]) arr.add(box(MAT.frame, 0.12, 0.1, 9.2, 0, yy, 0));
      arr.add(box(MAT.frame, 0.12, 5.7, 0.14, -0.1, 0, 0), box(MAT.frame, 0.1, 0.12, 9, -0.12, 0, 0));
      for (const zz of [-3, 3]) { const st = box(MAT.frame, 1, 0.08, 0.08); beam(st, -0.12, 0, 0, -0.1, 2.6, zz); arr.add(st); const sb = box(MAT.frame, 1, 0.08, 0.08); beam(sb, -0.12, 0, 0, -0.1, -2.6, zz); arr.add(sb); }
      bakeInPlace(g); g.add(bakeInPlace(arr)); this.arrays.push(arr);
      this.root.add(g);
    }
    // battery vault beside the dock: the night bank lives inside a regolith-bermed shelter (thermal mass + dust and
    // micrometeoroid cover), radiator fins on top, a buried cable run to each array mast and to the coupler
    const at = (o: { x: number; z: number }, dt: number, dl: number): [number, number] => [o.x + s.t.x * dt + s.l.x * dl, o.z + s.t.z * dt + s.l.z * dl];
    {
      const [vx, vz] = at(s.dock, 6, 20), vy = heightAt(vx, vz);
      const v = new THREE.Group(); v.position.set(vx, vy, vz); v.rotation.y = Math.atan2(-s.t.z, s.t.x);
      const berm = new THREE.Mesh(lumpy(new THREE.CylinderGeometry(3.2, 5.2, 2.2, 40, 4), 0.12, 2.2), SITE.regolith);
      berm.scale.set(1.5, 1, 1); berm.position.y = 1.0; berm.castShadow = true; berm.receiveShadow = true; v.add(berm);
      v.add(wbox(SITE.hull, 5.0, 1.0, 3.4, 0, 2.4, 0, 3));                // vault lid
      for (let k = -4; k <= 4; k++) v.add(box(SITE.radiator, 0.05, 0.55, 3.0, k * 0.5, 3.2, 0)); // radiator fins
      v.add(box(MAT.frame, 4.6, 0.08, 0.1, 0, 3.0, -1.45), box(MAT.frame, 4.6, 0.08, 0.1, 0, 3.0, 1.45));
      v.add(box(MAT.dark, 1.2, 1.6, 0.2, 2.6, 1.2, 1.9));                   // service hatch
      { const hz = decal(1.2, 0.25, 1); hz.position.set(2.6, 2.1, 2.01); v.add(hz); }
      handrail(v, 1.9, 0.6, 2.0, 1.9, 1.8, 2.0, 0, 1, 0.1);
      const led = new THREE.Mesh(new THREE.SphereGeometry(0.08, 8, 6), new THREE.MeshBasicMaterial({ color: new THREE.Color(0.4, 4, 0.8) }));
      led.position.set(2.6, 2.2, 2.02); v.add(led);
      this.root.add(bakeInPlace(v));
      for (const m of [...s.dockMasts, s.dock]) {                          // cable trenches (raised regolith strips)
        const tr = box(SITE.regolith, 1, 0.08, 0.5); beam(tr, vx, heightAt(vx, vz) + 0.04, vz, m.x, heightAt(m.x, m.z) + 0.04, m.z); this.root.add(tr);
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
    relay.add(wbox(SITE.truss, 0.6, 14, 0.6, 0, 7, 0, 0.6), box(MAT.dark, 1.4, 0.4, 1.4, 0, 0.2, 0));
    relay.add(wbox(SITE.hull, 1.0, 0.9, 0.8, 0.85, 0.85, 0, 2), box(SITE.radiator, 0.04, 0.8, 0.7, 1.37, 0.85, 0)); // electronics box
    relay.add(contactAO(2.4, 1.8, 0.03, 0.3, 0));
    {
      // dish toward Earth: reflector, back ribs, feed on a tripod, small solar wing, beacon
      const head = new THREE.Group(); head.position.y = 14.4; head.rotation.x = -1.35;
      const rd = new THREE.Mesh(new THREE.SphereGeometry(1.4, 32, 10, 0, Math.PI * 2, 0, 0.9), MAT.white); head.add(rd);
      const yRim = 1.4 * Math.cos(0.9), rRim = 1.4 * Math.sin(0.9), focus = yRim + 0.75;
      for (let k = 0; k < 3; k++) { const a = (k / 3) * Math.PI * 2, st = box(MAT.frame, 1, 0.04, 0.04); beam(st, Math.cos(a) * rRim * 0.95, yRim, Math.sin(a) * rRim * 0.95, 0, focus, 0); head.add(st); }
      head.add(cylY(MAT.dark, 0.1, 0.25, 0, focus, 0));
      for (let k = 0; k < 6; k++) { const a = (k / 6) * Math.PI * 2, rb = box(MAT.frame, 1, 0.06, 0.05); beam(rb, 0, 1.4 - 0.05, 0, Math.cos(a) * rRim * 0.98, yRim - 0.05, Math.sin(a) * rRim * 0.98); head.add(rb); }
      head.updateMatrix(); for (const c of [...head.children]) { c.applyMatrix4(head.matrix); relay.add(c); }
      const wing = new THREE.Mesh(scaleUV(new THREE.PlaneGeometry(2.4, 1.2), 2.4 / 0.6, 1.2 / 0.6), SITE.cells); wing.position.set(0, 10.5, 0.35); relay.add(wing);
      relay.add(box(SITE.backsheet, 2.4, 1.2, 0.04, 0, 10.5, 0.31), box(MAT.frame, 0.08, 0.08, 0.3, 0, 10.5, 0.15));
      const b = new THREE.Mesh(new THREE.SphereGeometry(0.12, 10, 8), MAT.beacon); b.position.y = 14.15; relay.add(b);
    }
    this.root.add(bakeInPlace(relay));
    // ejecta berm around the pad: bulldozed regolith mounds, ~3 m high, outside the graded pad, open toward the haul road
    {
      const pz = s.flat.find((f) => f.id === 'pad'), R = (pz?.r ?? 70) + 8, road = Math.atan2(s.t.z, s.t.x);
      // The pad berm has metre-scaled UVs. Carry the ground scan over its crest
      // without changing the shared material on the small equipment banks.
      const soil = SITE.regolith.clone(), scans = textures();
      soil.vertexColors = true; // toe albedo fade (bermRing colour attribute)
      if (scans) whenReady(scans.groundN2, () => {
        soil.normalMap = scans.groundN2;
        soil.normalScale.setScalar(0.85);
        soil.needsUpdate = true;
      });
      const berm = new THREE.Mesh(bermRing(s.pad.x, s.pad.z, R, road, 22 / R, heightAt), soil);
      berm.castShadow = true; berm.receiveShadow = true;
      this.root.add(berm);
    }
    // lander on the pad: foil-wrapped octagonal descent stage, white crew/cargo deck, four cantilevered legs with
    // secondary struts and pads, descent engine bell, RCS quads, tanks peeking from the bays, ladder, nav lights
    const py = heightAt(s.lander.x, s.lander.z);
    const lander = new THREE.Group(); lander.position.set(s.lander.x, py, s.lander.z);
    const ds = new THREE.Mesh(scaleUV(new THREE.CylinderGeometry(3.2, 3.6, 5, 8), 8, 2.5), MAT.gold); ds.position.y = 4.5; lander.add(ds);
    for (let k = 0; k < 8; k++) { const a = (k / 8) * Math.PI * 2, e = box(MAT.frame, 0.14, 5.1, 0.14, Math.cos(a) * 3.42, 4.5, Math.sin(a) * 3.42); lander.add(e); } // octagon edge frames
    lander.add(cylY(MAT.frame, 3.65, 0.18, 0, 2.05, 0), cylY(MAT.frame, 3.25, 0.18, 0, 6.95, 0));
    const top = new THREE.Mesh(scaleUV(new THREE.CylinderGeometry(2.2, 3.2, 2.2, 8), 4, 1), SITE.hull); top.position.y = 8.1; lander.add(top);
    lander.add(cylY(MAT.frame, 1.0, 0.5, 0, 9.45, 0), cylY(MAT.dark, 0.75, 0.08, 0, 9.72, 0)); // docking hatch
    const bell = new THREE.Mesh(new THREE.LatheGeometry([new THREE.Vector2(0.45, 2.0), new THREE.Vector2(0.55, 1.7), new THREE.Vector2(0.85, 1.3), new THREE.Vector2(1.25, 0.85), new THREE.Vector2(1.3, 0.8)], 32), SITE.nozzle);
    lander.add(bell);
    for (let k = 0; k < 4; k++) {
      const a = (k * Math.PI) / 2 + Math.PI / 4, ca = Math.cos(a), sa = Math.sin(a);
      const lg = box(MAT.frame, 1, 0.28, 0.28); beam(lg, ca * 3.3, 4.2, sa * 3.3, ca * 6, 0.35, sa * 6); lander.add(lg);
      for (const off of [-0.7, 0.7]) { const ss = box(MAT.frame, 1, 0.12, 0.12); beam(ss, ca * 3.5 - sa * off * 1.6, 2.2, sa * 3.5 + ca * off * 1.6, ca * 5.2, 1.4, sa * 5.2); lander.add(ss); }
      lander.add(cylY(SITE.nozzle, 0.12, 1.2, ca * 5.6, 0.95, sa * 5.6)); // shock strut
      const foot = new THREE.Mesh(new THREE.CylinderGeometry(0.7, 0.85, 0.22, 16), MAT.frame); foot.position.set(ca * 6, 0.11, sa * 6); lander.add(foot);
      lander.add(contactAO(1.9, 1.9, 0.025, ca * 6, sa * 6));
      // RCS quad on the upper deck rim, between legs
      const b = (k * Math.PI) / 2;
      const rq = new THREE.Group(); rq.position.set(Math.cos(b) * 2.9, 7.4, Math.sin(b) * 2.9); rq.rotation.y = -b;
      rq.add(box(MAT.dark, 0.35, 0.35, 0.35, 0, 0, 0));
      for (const [dx, dy, dz] of [[0.25, 0, 0], [0, 0.25, 0], [0, -0.25, 0], [0, 0, 0.25], [0, 0, -0.25]] as const) rq.add(box(SITE.nozzle, 0.12 + Math.abs(dx) * 0.2, 0.12 + Math.abs(dy) * 0.2, 0.12 + Math.abs(dz) * 0.2, dx, dy, dz));
      rq.updateMatrix(); for (const c of [...rq.children]) { c.applyMatrix4(rq.matrix); lander.add(c); }
    }
    // ladder down the +x leg
    { const a = Math.PI / 4, ca = Math.cos(a), sa = Math.sin(a);
      for (const off of [-0.35, 0.35]) { const r = box(MAT.frame, 1, 0.06, 0.06); beam(r, ca * 3.75 - sa * off, 6.9, sa * 3.75 + ca * off, ca * 5.6 - sa * off, 0.5, sa * 5.6 + ca * off); lander.add(r); }
      for (let k = 1; k < 12; k++) { const t = k / 12, x = ca * (3.75 + 1.85 * t), z = sa * (3.75 + 1.85 * t), y = 6.9 - 6.4 * t; const rg = box(MAT.frame, 1, 0.04, 0.04); beam(rg, x + sa * 0.35, y, z - ca * 0.35, x - sa * 0.35, y, z + ca * 0.35); lander.add(rg); }
    }
    for (let k = 0; k < 4; k++) { const a = (k * Math.PI) / 2; const nl = new THREE.Mesh(new THREE.SphereGeometry(0.12, 10, 8), MAT.beacon); nl.position.set(Math.cos(a) * 2.3, 9.3, Math.sin(a) * 2.3); lander.add(nl); }
    // Segmented thermal blankets, service bays and lit docking references.
    const navLight = new THREE.MeshBasicMaterial({ color: new THREE.Color(0.35, 5, 8) });
    for (let k = 0; k < 8; k++) {
      const a = (k + 0.5) * Math.PI / 4;
      const panel = (m: THREE.Material, r: number, y: number, width: number, h: number, t: number) => {
        const part = box(m, width, h, t, Math.sin(a) * r, y, Math.cos(a) * r);
        part.rotation.y = a;
        lander.add(part);
      };
      for (const y of [2.35, 4.25, 6.6]) panel(MAT.dark, (3.6 - 0.08 * (y - 2)) * 0.924, y, 2.61, 0.105, 0.13);
      panel(MAT.frame, 3.16, 5.42, 1.86, 1.8, 0.22);
      panel(k % 2 ? SITE.hull : MAT.dark, 3.29, 5.42, 1.6, 1.56, 0.10);
      if (!(k % 2)) {
        for (let i = 0; i < 5; i++) panel(MAT.frame, 3.36, 4.96 + 0.21 * i, 1.41, 0.09, 0.10);
      }
      panel(navLight, 3.38, 6.04, 1.12, 0.10, 0.09);
      panel(MAT.dark, 2.56, 8.17, 1.55, 0.58, 0.23);
      panel(navLight, 2.69, 8.22, 1.18, 0.1, 0.05);
    }
    lander.add(contactAO(4.5, 4.5, 0.03));
    lander.traverse((o) => { o.castShadow = true; o.receiveShadow = true; });
    this.root.add(bakeInPlace(lander));
  }

  update(f: Float64Array): void {
    // coupler follows the sim's engage progress; LED ring amber while seeking, green when power flows
    const u = f[F.align]!, mated = f[F.docked]! > 0;
    const rx = f[F.x]! - this.dockX, rz = f[F.z]! - this.dockZ, c = Math.cos(this.heading), sn = Math.sin(this.heading);
    const lim = (v: number): number => Math.min(1, Math.max(-1, v));
    this.poseCoupler(u, u > 0 ? lim(rx * c - rz * sn) : 0, u > 0 ? lim(rx * sn + rz * c) : 0);
    if (this.couplerLed) this.couplerLed.color.setRGB(mated ? 0.3 : 5, mated ? 5 : 1.2, mated ? 0.8 : 0.1);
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

/** Height of the carried-module axis above the parked one (for overlays). */
export const LIFT_AXIS = LIFT_DERIVED.axisParked.value;
