// Ouster OS1-32 LiDAR model (src/sim/lidarParams.js + sensors.js), deterministic checks against the datasheet
// (docs/LIDAR_OS1.md): beam table, precision vs range, detection range vs reflectivity, minimum range, sun glare,
// Lambertian intensity, ray budget, scan format and count, and the rolling-scan de-skew while driving.
import RAPIER from '@dimforge/rapier3d-compat';
import * as THREE from 'three';
import { Sim } from '../src/sim/sim.js';
import { ROVER } from '../src/sim/config.js';
import { runCommand } from '../src/sim/commands.js';
import { heightAt } from '../src/sim/terrain.js';
import { OS1, GAMMA, MATERIAL, beamElevationsDeg, rangeCap, detectProb, rangeSigma, glareAt, thermalRangeK, raysPerSec, apparentRho } from '../src/sim/lidarParams.js';
import { check, within, atMost, atLeast, equal } from './lib/check.mjs';
await RAPIER.init();

// ---- 1. beam table and modes vs the datasheet
{
  const e = beamElevationsDeg();
  equal('beam table: 32 channels', e.length, 32);
  within('beam table: top beam (datasheet +21.2 deg)', e[0], 21.2 - 1e-9, 21.2 + 1e-9, ' deg', 4);
  within('beam table: bottom beam (datasheet -21.2 deg)', e[31], -21.2 - 1e-9, -21.2 + 1e-9, ' deg', 4);
  within('beam table: vertical FOV (datasheet 42.4 deg)', e[0] - e[31], 42.4 - 1e-9, 42.4 + 1e-9, ' deg', 4);
  let sp = 0; for (let c = 1; c < 32; c++) sp = Math.max(sp, Math.abs((e[c - 1] - e[c]) - 42.4 / 31));
  atMost('beam table: uniform spacing 42.4 / 31 deg [ASSUMED uniform option]', sp, 1e-9, ' deg', 12);
  check('modes: 512/1024/2048 columns at 10/20 Hz, no 2048x20 (datasheet)', Object.keys(OS1.modes).sort().join() === '1024x10,1024x20,2048x10,512x10,512x20' && OS1.modes['2048x10'][1] === 10);
}
// the sim's direction table carries the same elevations (undo the mount tilt about body z)
const sim = new Sim(RAPIER); sim.logs = []; sim.on('log', (e) => sim.logs.push(e));
const S = sim.sensors, R = sim.rover;
{
  const D = S._dirs, hRes = S.lidarCfg.hRes, tilt = ROVER.lidar.tiltDeg * Math.PI / 180, e = beamElevationsDeg();
  let err = 0;
  for (let c = 0; c < 32; c++) {
    const i = c * hRes * 3, x = D[i], y = D[i + 1];
    const yu = -x * Math.sin(tilt) + y * Math.cos(tilt);          // rotate back by -tilt
    err = Math.max(err, Math.abs(Math.asin(Math.max(-1, Math.min(1, yu))) * 180 / Math.PI - e[c]));
  }
  atMost('sensors.js direction table matches the beam table (column 0, tilt removed)', err, 1e-4, ' deg', 6);
}

// ---- 2. range precision vs range (datasheet precision chart, 1024 @ 10)
within('sigma 10 % target @ 10 m (chart ~0.55 cm)', rangeSigma(10, 0.10) * 100, 0.5, 0.6, ' cm', 3);
within('sigma 10 % target @ 40 m (chart ~1.0 cm)', rangeSigma(40, 0.10) * 100, 0.9, 1.1, ' cm', 3);
within('sigma 10 % target @ 90 m (datasheet max 3 cm)', rangeSigma(90, 0.10) * 100, 2.95, 3.05, ' cm', 3);
within('sigma 90 % target @ 90 m (chart ~0.82 cm)', rangeSigma(90, 0.90) * 100, 0.7, 0.95, ' cm', 3);
{ let mono = true; for (let r = 1; r < 120; r += 1) if (rangeSigma(r + 1, 0.1) < rangeSigma(r, 0.1)) mono = false; check('sigma grows with range', mono); }

// ---- 3. detection range: datasheet points, and 10 % regolith < 80 % target
within('range cap 10 % Lambertian, 100 klx (datasheet 90 m @ 90 % Pd)', rangeCap(0.10), 89.99, 90.01, ' m', 3);
within('range cap 80 % Lambertian, 100 klx (datasheet 170 m @ 90 % Pd)', rangeCap(0.80), 169.99, 170.01, ' m', 3);
within('Pd at the range cap is 90 %', detectProb(90, rangeCap(0.10)), 0.8999, 0.9001, '', 4);
{
  const r50 = (rho) => { let lo = 1, hi = 400; for (let k = 0; k < 60; k++) { const m = (lo + hi) / 2; if (detectProb(m, rangeCap(rho, 133)) > 0.5) lo = m; else hi = m; } return lo; };
  const reg = r50(0.10), card = r50(0.80);
  check('50 % detection range: 10 % regolith (no surge) < 80 % target, lunar sun', reg < card, `${reg.toFixed(1)} m < ${card.toFixed(1)} m`);
  const regApp = r50(apparentRho(MATERIAL[0].rho[1]));
  within('regolith 12 % with opposition surge, lunar noon, normal incidence: 50 % range', regApp, 90, 130, ' m', 1);
  atLeast('shadow (no sun background) range gain on 10 %', rangeCap(0.10, 0) / rangeCap(0.10, 100), 1.05, 'x', 3);
  within('GAMMA from the datasheet pair', GAMMA, 0.30, 0.31, '', 4);
  within('thermal derate at 60 C (datasheet max 20 %)', thermalRangeK(60), 0.799, 0.801, '', 3);
  equal('head off above 60 C', thermalRangeK(61), 0);
}

// synthetic hits: replace the ray cast so the model is tested on known geometry
function synthScan(hitFn, setup) {
  const cast = S._castRayN, P0 = S._partial;
  S._castRayN = hitFn; setup && setup();
  S._beginScan(1); S._scanSector(R.pose());
  const P = S._partial; S._partial = P0; S._castRayN = cast;
  return P;
}
const p0 = R.pose();
const mountW = () => new THREE.Vector3(ROVER.lidar.mountLocal.x, ROVER.lidar.mountLocal.y, ROVER.lidar.mountLocal.z * (S.lidarUnit === 'B' ? -1 : 1)).applyQuaternion(p0.q).add(new THREE.Vector3(p0.x, p0.y, p0.z));
const sunSave = sim.sunDir.clone();
const upOnly = (d) => d.y > 0.25;   // only beams pointing well up (nothing of the rover there)

// ---- 4. minimum range (datasheet 0.5 m default)
{
  sim.sunDir.set(0, -1, 0);
  const at = (t) => synthScan((o, d) => (upOnly(d) ? { timeOfImpact: t, collider: { handle: -7 }, normal: { x: -d.x, y: -d.y, z: -d.z } } : null)).m;
  equal('min range: a target at 0.30 m gives no return', at(0.30), 0);
  atLeast('min range: a target at 0.80 m returns', at(0.80), 10);
}

// ---- 5. Lambertian intensity ~ cos(incidence): structure (45 %) at 10 m, normal tilted 0 / 60 deg from the beam
{
  sim.sunDir.set(0, -1, 0);
  const tilted = (deg) => (o, d) => {
    if (!upOnly(d)) return null;
    const a = deg * Math.PI / 180, nb = new THREE.Vector3(-d.x, -d.y, -d.z), ax = new THREE.Vector3(0, 1, 0).cross(nb).normalize();
    const n = nb.applyAxisAngle(ax, a); return { timeOfImpact: 10, collider: { handle: -7 }, normal: n };
  };
  const mean = (P) => { let s = 0; for (let i = 0; i < P.m; i++) s += P.intensity[i]; return s / Math.max(1, P.m); };
  const i0 = mean(synthScan(tilted(0))), i60 = mean(synthScan(tilted(60)));
  within('intensity at normal incidence = 100 x 0.45 (structure)', i0, 44, 46, '', 1);
  within('intensity ratio 60 deg / 0 deg ~ cos 60 = 0.5', i60 / i0, 0.47, 0.53, '', 3);
}

// ---- 6. sun glare: no return within 1.5 deg of the sun, background up to 12 deg
{
  check('glare model: saturated inside 1.5 deg, clear beyond 12 deg', glareAt(1.0).sat && !glareAt(13).sat && glareAt(13).bg === 0 && glareAt(6).bg > 0);
  const P = synthScan((o, d) => ({ timeOfImpact: 60, collider: { handle: -7 }, normal: { x: -d.x, y: -d.y, z: -d.z } }), () => {
    // sun along one beam direction (channel 6, column 0, in the world)
    const i = (6 * S.lidarCfg.hRes) * 3; sim.sunDir.set(S._dirs[i], S._dirs[i + 1], S._dirs[i + 2]).applyQuaternion(p0.q).normalize();
  });
  const o = mountW(); let near = 0, far = 0;
  for (let i = 0; i < P.m; i++) {
    const v = new THREE.Vector3(P.world[i * 3] - o.x, P.world[i * 3 + 1] - o.y, P.world[i * 3 + 2] - o.z).normalize();
    const a = Math.acos(Math.min(1, v.dot(sim.sunDir))) * 180 / Math.PI;
    if (a < 1.5) near++; else if (a > 20) far++;
  }
  atLeast('glare: rays affected with the sun in a beam', P.stats.glare, 1);
  equal('glare: returns within 1.5 deg of the sun', near, 0);
  atLeast('glare: returns away from the sun unaffected (60 m structure)', far, 500);
}
sim.sunDir.copy(sunSave);

// ---- 7. ray budget: every tier at or under 25 000 rays/s at 1x, and the measured cast count
{
  let worst = 0;
  for (const [, mode, every, step] of ROVER.lidar.tiers) { const [cols, hz] = OS1.modes[mode]; worst = Math.max(worst, raysPerSec(32, ROVER.lidar.interlace, cols / step, hz / every)); }
  atMost('ray budget: worst tier (config)', worst, 25000, ' rays/s', 0);
  let rays = 0, scans = 0; const t0 = sim.time;
  const on = (s) => { rays += s.stats.cast; scans++; }; sim.on('scan', on);
  for (let i = 0; i < 120 * 4; i++) sim.stepOnce();
  const dt = sim.time - t0;
  within('ray budget: measured at idle (2048x10, every 4th sweep, every 4th column)', rays / dt, 15000, 25000, ' rays/s', 0);
  equal('idle mode is the 2048x10 datasheet mode', S.lidarCfg.mode, '2048x10');
}

// ---- 8. scan format and point count
{
  const s = S.scan, C = S.lidarCfg;
  check('scan: required fields {t,n,body,world,kind,roll,pitch,id}', ['t', 'n', 'body', 'world', 'kind', 'roll', 'pitch', 'id'].every((k) => k in s) && s.body instanceof Float32Array && s.world.length === s.n * 3 && s.body.length === s.n * 3 && s.kind.length === s.n);
  check('scan: optional OS1 fields (intensity u8, ring u8, tp f32, ret u8) sized n', s.intensity instanceof Uint8Array && s.ring instanceof Uint8Array && s.tp instanceof Float32Array && s.ret instanceof Uint8Array && s.intensity.length === s.n && s.ring.length === s.n && s.tp.length === s.n);
  within('scan: point count (16 interlaced beams x cast columns)', s.n, 1500, 16 * C.hRes, '', 0);
  const par = s.ring[0] & 1; let same = true; for (let i = 0; i < s.n; i++) if ((s.ring[i] & 1) !== par) same = false;
  check('scan: one interlaced beam set per sweep', same);
  let tMax = 0, tMin = 1; for (let i = 0; i < s.n; i++) { tMax = Math.max(tMax, s.tp[i]); tMin = Math.min(tMin, s.tp[i]); }
  within('scan: per-point time spans one sweep (1 / spinHz)', tMax - tMin, 0.8 / C.spinHz, 1 / C.spinHz, ' s', 4);
  let rMin = Infinity; const o = mountW(); for (let i = 0; i < s.n; i++) rMin = Math.min(rMin, Math.hypot(s.world[i * 3] - o.x, s.world[i * 3 + 1] - o.y, s.world[i * 3 + 2] - o.z));
  atLeast('scan: nearest return beyond the 0.5 m minimum range', rMin, 0.45, ' m', 3);
  sim.off?.('scan');
}

// ---- 9. de-skew while driving: body points -> world with the end pose reproduce the world points, and terrain points lie on the terrain
{
  runCommand(sim, {}, 'goto hab');
  let n = 0; while (n++ < 120 * 120 && !(Math.hypot(R.body.linvel().x, R.body.linvel().z) > 1.5 && sim.time > 30)) sim.stepOnce();
  let got = null, pEnd = null;   // the pose at the moment the scan is emitted (end of sweep), not after the next physics step
  sim.on('scan', (s) => { if (!got) { got = s; pEnd = R.pose(); } });
  for (let i = 0; i < 120 && !got; i++) sim.stepOnce();
  check('de-skew: a scan while driving', !!got, `v ${Math.hypot(R.body.linvel().x, R.body.linvel().z).toFixed(2)} m/s`);
  if (got) {
    const p = pEnd, v = new THREE.Vector3(); let err = 0; const res = [];
    for (let i = 0; i < got.n; i++) {
      v.set(got.body[i * 3], got.body[i * 3 + 1], got.body[i * 3 + 2]).applyQuaternion(p.q).add(new THREE.Vector3(p.x, p.y, p.z));
      err = Math.max(err, Math.hypot(v.x - got.world[i * 3], v.y - got.world[i * 3 + 1], v.z - got.world[i * 3 + 2]));
      if (got.kind[i] === 0) { const r = Math.hypot(got.body[i * 3], got.body[i * 3 + 2]); if (r < 30) res.push(Math.abs(got.world[i * 3 + 1] - heightAt(sim.terrain, got.world[i * 3], got.world[i * 3 + 2]))); }
    }
    atMost('de-skew: body (end pose) -> world reproduces the world points', err, 1e-3, ' m', 5);
    res.sort((a, b) => a - b);
    atMost('de-skew: median terrain residual within 30 m while driving', res[res.length >> 1] ?? Infinity, 0.05, ' m', 4);
    console.log(`INFO driving scan: mode ${got.mode}, n ${got.n}, stats ${JSON.stringify(got.stats)}`);
  }
}
