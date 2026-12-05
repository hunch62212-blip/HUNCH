// Converts the Fusion export (cad/fusion/vex/90_export.py, world SIM-frame millimetres at prototype scale) into the
// rover model the renderer loads: public/models/aegis_vex.json + .bin. Bodies are grouped by moving part, rescaled
// by K (1:8.16 -> full size, metres), re-origined on each part's pivot, simplified, and merged by material.
//   node scripts/cad-to-model.ts [/tmp/aegis_vex_mesh.json]
import { readFileSync, writeFileSync, mkdirSync } from 'node:fs';
import { MeshoptSimplifier } from 'meshoptimizer';
import * as THREE from 'three';
import { mergeVertices, toCreasedNormals } from 'three/addons/utils/BufferGeometryUtils.js';

const K = 8.16;
const RATIO = Number(process.env.RATIO ?? 0.25);
const S = K / 1000;
const src = process.argv[2] ?? '/tmp/aegis_vex_mesh.json';
type Body = { asm: string; occ: string; body: string; app: string; rgb: number[] | null; p: number[]; n: number[]; i: number[] };
const bodies = JSON.parse(readFileSync(src, 'utf8')) as Body[];

// pivots in prototype mm (cad/fusion/vex/vex_lib.py CFG)
const PIV = { P: [0, 183.8, 0], B: [-120, 116.4, 0], D: [-50, 578, 0], WL: [240, 65, -235], WR: [240, 65, 235] };
const GROUP: Record<string, [string, number[]]> = {
  ASM_CHASSIS: ['body', [0, 0, 0]], ASM_POWER: ['body', [0, 0, 0]], ASM_SENSORS: ['body', [0, 0, 0]],
  ASM_LIFT: ['body', [0, 0, 0]], ASM_WIRING: ['body', [0, 0, 0]],
  ASM_ROCKER_L: ['rockerL', PIV.P], ASM_ROCKER_R: ['rockerR', PIV.P],
  ASM_BOGIE_L: ['bogieL', PIV.B], ASM_BOGIE_R: ['bogieR', PIV.B],
  ASM_DIFF: ['diff', PIV.D], ASM_TIE_L: ['tieL', [0, 0, 0]], ASM_TIE_R: ['tieR', [0, 0, 0]],
  ASM_WHEEL_FL: ['wheelL', PIV.WL], ASM_WHEEL_FR: ['wheelR', PIV.WR], ASM_CARRIAGE: ['carriage', [0, 0, 0]],
};

function matKey(b: Body): string {
  const [r, g, bl] = b.rgb ?? [128, 128, 128];
  if (b.app.startsWith('AEG_')) return b.app.slice(4);
  if (/Alum/i.test(b.app)) return 'alu';
  if (/Steel/i.test(b.app) || (r === 195 && g === 205) || (r === 160 && g === 160)) return 'steel';
  if ((r === 37 && g === 40) || (r === 25 && g === 25)) return 'v5';
  if (r === 84 && g === 88) return 'v5grey';
  if (r === 255 && g === 255 && bl === 192) return 'v5cap';
  return `c${r}_${g}_${bl}`;
}

await MeshoptSimplifier.ready;
type Acc = { pos: number[]; nrm: number[]; idx: number[] };
const groups = new Map<string, Map<string, Acc>>();
let triIn = 0, triOut = 0;
for (const b of bodies) {
  const gdef = GROUP[b.asm];
  if (!gdef) continue;
  const [gname, o] = gdef;
  const key = matKey(b);
  const g = groups.get(gname) ?? new Map<string, Acc>(); groups.set(gname, g);
  const acc = g.get(key) ?? { pos: [], nrm: [], idx: [] }; g.set(key, acc);
  // weld by position (Fusion splits vertices at every face), simplify, then rebuild creased normals at 35 deg
  const src = Float32Array.from(b.p), nIn = src.length / 3;
  const weld = new Map<string, number>(), wIdx = new Uint32Array(nIn);
  for (let v = 0; v < nIn; v++) {
    const key = `${Math.round(src[3 * v]! * 50)},${Math.round(src[3 * v + 1]! * 50)},${Math.round(src[3 * v + 2]! * 50)}`;
    let w = weld.get(key); if (w === undefined) { w = v; weld.set(key, v); } wIdx[v] = w;
  }
  let idx = Uint32Array.from(b.i, (k) => wIdx[k]!);
  triIn += idx.length / 3;
  if (idx.length / 3 > 400) {
    const target = Math.max(400 * 3, Math.floor(idx.length * RATIO / 3) * 3);
    idx = Uint32Array.from(MeshoptSimplifier.simplify(idx, src, 3, target, Number(process.env.ERR ?? 0.006))[0]);
  }
  triOut += idx.length / 3;
  const flat = new Float32Array(idx.length * 3);
  for (let t = 0; t < idx.length; t++) for (let c = 0; c < 3; c++) flat[3 * t + c] = (src[3 * idx[t]! + c]! - o[c]!) * S;
  let geo = new THREE.BufferGeometry(); geo.setAttribute('position', new THREE.BufferAttribute(flat, 3));
  geo = mergeVertices(toCreasedNormals(geo, (35 * Math.PI) / 180), 1e-5);
  const gp = geo.attributes.position!, gn = geo.attributes.normal!, gi = geo.index!;
  const base = acc.pos.length / 3;
  for (let v = 0; v < gp.count; v++) { acc.pos.push(gp.getX(v), gp.getY(v), gp.getZ(v)); acc.nrm.push(gn.getX(v), gn.getY(v), gn.getZ(v)); }
  // drop degenerate triangles (zero area or a zero normal after welding/simplifying): they render as NaN pixels
  const nl = (v: number): number => Math.hypot(gn.getX(v), gn.getY(v), gn.getZ(v));
  for (let t = 0; t < gi.count; t += 3) {
    const a = gi.getX(t), b = gi.getX(t + 1), c = gi.getX(t + 2);
    const ux = gp.getX(b) - gp.getX(a), uy = gp.getY(b) - gp.getY(a), uz = gp.getZ(b) - gp.getZ(a);
    const vx = gp.getX(c) - gp.getX(a), vy = gp.getY(c) - gp.getY(a), vz = gp.getZ(c) - gp.getZ(a);
    const area = 0.5 * Math.hypot(uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx);
    if (area < 1e-10 || nl(a) < 0.5 || nl(b) < 0.5 || nl(c) < 0.5) continue;
    acc.idx.push(base + a, base + b, base + c);
  }
}

// drop unreferenced vertices per (group, material) and write: positions u16 quantized over the entry's box (min, ext;
// 0.1 mm full-size steps on a 5 m part), normals i8x4 (normalized), indices u16/u32
const chunks: Buffer[] = [];
let off = 0;
const put = (buf: Buffer): number => { const pad = (4 - (off % 4)) % 4; if (pad) { chunks.push(Buffer.alloc(pad)); off += pad; } const at = off; chunks.push(buf); off += buf.length; return at; };
const manifest: { K: number; groups: Record<string, { mat: string; vtx: number; pos: number; nrm: number; idx: number; count: number; u32: boolean; min: number[]; ext: number[] }[]> } = { K, groups: {} };
for (const [gname, mats] of groups) {
  manifest.groups[gname] = [];
  for (const [mat, a] of mats) {
    const remap = new Int32Array(a.pos.length / 3).fill(-1);
    const P: number[] = [], N: number[] = [], I: number[] = [];
    for (const k of a.idx) {
      if (remap[k]! < 0) { remap[k] = P.length / 3; P.push(a.pos[3 * k]!, a.pos[3 * k + 1]!, a.pos[3 * k + 2]!); N.push(a.nrm[3 * k]!, a.nrm[3 * k + 1]!, a.nrm[3 * k + 2]!); }
      I.push(remap[k]!);
    }
    const vtx = P.length / 3, u32 = vtx > 65535;
    const nb = Buffer.alloc(vtx * 4);
    for (let v = 0; v < vtx; v++) for (let c = 0; c < 3; c++) nb.writeInt8(Math.max(-127, Math.min(127, Math.round(N[3 * v + c]! * 127))), 4 * v + c);
    const min = [0, 1, 2].map((c) => Math.min(...P.filter((_, j) => j % 3 === c)));
    const ext = [0, 1, 2].map((c) => Math.max(1e-6, Math.max(...P.filter((_, j) => j % 3 === c)) - min[c]!));
    const q = Uint16Array.from(P, (v, j) => Math.round(((v - min[j % 3]!) / ext[j % 3]!) * 65535));
    const pos = put(Buffer.from(q.buffer));
    const nrm = put(nb);
    const idx = put(Buffer.from((u32 ? Uint32Array.from(I) : Uint16Array.from(I)).buffer));
    manifest.groups[gname]!.push({ mat, vtx, pos, nrm, idx, count: I.length, u32, min, ext });
  }
}
const outDir = new URL('../public/models/', import.meta.url);
mkdirSync(outDir, { recursive: true });
writeFileSync(new URL('aegis_vex.bin', outDir), Buffer.concat(chunks));
writeFileSync(new URL('aegis_vex.json', outDir), JSON.stringify(manifest, null, 1));
console.log(`triangles ${triIn} -> ${triOut}; bin ${(off / 1e6).toFixed(2)} MB; groups`, Object.keys(manifest.groups).join(' '));
