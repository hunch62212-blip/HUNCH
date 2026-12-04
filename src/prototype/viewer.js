// Prototype rover explorer: real exported STLs + stand-ins, subsystem toggles, exploded view, section cut,
// measuring and numbered feature callouts. Units: 1 scene unit = 1 mm. Frame: x forward, y up, z right (sim frame).
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';

// --- geometry constants from cad/fusion/params.csv (K = 8.3 print scale) [mm] ---
const WB = 235.95, WR = 63.9, TZ = 231.04, WW = 73.73;
const P = { x: 0, y: 190.73 }, B = { x: -117.98, y: 122.89 };
const ROCKER_Z = 172.05, BOGIE_Z = 156.32, LINK_H = 18, LINK_T = 12;

// STL frame (Fusion export: z up, y lateral, port +y) -> scene (x fwd, y up, z right)
const STL2SIM = new THREE.Matrix4().set(1, 0, 0, 0, 0, 0, 1, 0, 0, -1, 0, 0, 0, 0, 0, 1);
const fromSTL = (x, y, z) => new THREE.Vector3(x, z, -y);

const WHEELS = {};
for (const [tag, x, piv] of [['F', WB, P], ['M', 0, B], ['R', -WB, B]])
  for (const [sn, side] of [['L', -1], ['R', 1]])
    WHEELS[tag + sn] = { x, y: WR, z: side * TZ, side, a: Math.atan2(piv.y - WR, piv.x - x) };

function podMat(w) {
  const T = new THREE.Matrix4().makeTranslation(w.x, w.y, w.z);
  const Rz = new THREE.Matrix4().makeRotationZ(w.side > 0 ? w.a : Math.PI - w.a);
  if (w.side > 0) return T.multiply(Rz);
  return T.multiply(new THREE.Matrix4().makeRotationY(Math.PI)).multiply(Rz);
}
const POD_PARTS = { MOTOR_MOUNT: ['FL', 'FR', 'RL', 'RR'], IDLER_BOSS: ['ML', 'MR'], IDLER_HUB: ['ML', 'MR'] };

const SUBSYSTEMS = [
  { id: 'chassis', name: 'Chassis and tub', color: 0x8d99a6 },
  { id: 'drive', name: 'Rocker-bogie (printed)', color: 0xe8812f },
  { id: 'running', name: 'Wheels, links, motors (stand-ins)', color: 0x3a3f47 },
  { id: 'elec', name: 'Electronics and battery (stand-ins)', color: 0x2e9e5b },
  { id: 'sensors', name: 'Sensors and LiDAR', color: 0x8e5bd9 },
  { id: 'cargo', name: 'Cargo module and latches', color: 0x1c6ef2 },
  { id: 'arm', name: 'Arm parts rack (not posed)', color: 0xd94f70 },
  { id: 'coupon', name: 'Print fit coupon', color: 0xc8b100 },
];
function classify(n) {
  if (/FIT_COUPON/.test(n)) return 'coupon';
  if (/BUSH_/.test(n)) return 'coupon';                       // spares laid out for printing
  if (/MOTOR_MOUNT|IDLER_|BOGIE_SPACER|JOINT_BLOCK/.test(n)) return 'drive';
  if (/LIDAR|SENSOR_NOSE|FIDUCIAL|TOF_MOUNT/.test(n)) return 'sensors';
  if (/ACM_SHELL|DECK_LATCH|LATCH_GATE|STOW_|PIN_/.test(n)) return 'cargo';
  if (/FORE_ARM|UPPER_ARM|TOWER|HOOK/.test(n)) return 'arm';
  return 'chassis';
}

const FEATURES = [
  { t: 'Rocker pivot', d: 'Front wheels hang from the rocker; it pivots here at the tub side. 12 x 18 mm link bars.', at: [0, P.y, 0] },
  { t: 'Bogie pivot', d: 'Middle and rear wheels share the bogie, which pivots on the rocker-bogie differential so all six wheels stay on the ground over bumps.', at: [B.x, B.y, 0] },
  { t: 'Four driven wheels', d: 'Front and rear wheels each get one V5 11W smart motor (100 rpm cartridge recommended). Skid steer: left and right sides run at different speeds.', at: [WB, WR, TZ + 40] },
  { t: 'Passive middle wheels', d: 'Middle wheels are idlers on 608 bearings, which spreads load and keeps the rover from digging in while turning.', at: [0, WR, TZ + 40] },
  { t: 'Motor clamp (printed)', d: 'Clamps the motor body and bolts to the link with two M4 heat-set inserts. Print in PETG or ASA: the motor runs warm and PLA creeps. Drawn here for the 37D motor; the V5 clamp is cad/fusion/v5/v5_clamp.scad.', at: [WB - 40, WR + 20, TZ - 60] },
  { t: 'LiDAR mast', d: 'Raised mast at the rear gives the LiDAR a clear 360 degree view over the deck. Check it is level after assembly.', at: [-270, 345, 0] },
  { t: 'Sensor nose', d: 'Front mount for the distance sensors (front, left, right) that the V5 Brain uses to slow and stop. A down-facing sensor detects drop-offs.', at: [300, 159, 0] },
  { t: 'Electronics trays', d: 'Raspberry Pi 4 on one side, V5 Brain on the other. The V5 side runs from V5 batteries, the Pi from the 5.1 V buck; only USB data connects them.', at: [50, 110, 0] },
  { t: 'Battery tray', d: '12.8 V 15 Ah LiFePO4 pack (Pi, LiDAR and fan). Never connect it to a V5 Brain.', at: [-80, 130, 0] },
  { t: 'Cargo module shell', d: 'Cargo module (ACM) that rides in the belly carry position between the sides.', at: [0, 130, 0] },
  { t: 'Deck latch and stow cradles', d: 'Lock cargo to the deck; stow posts hold the arms folded.', at: [-212, 281, 0] },
  { t: 'Tub angle brackets', d: 'Corner and mid-joint brackets that tie the tub rails together.', at: [160, 200, 131] },
  { t: 'Fiducial plate', d: 'Marker plate so the rover can be located and docked.', at: [-92, 105, 0] },
  { t: 'Arm parts rack', d: 'Arm plates, spacers, cradles and hooks as exported (laid out above the deck, not assembled).', at: [100, 480, 0] },
];

const $ = (id) => document.getElementById(id);
const canvas = $('cv');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.localClippingEnabled = true;
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(40, 1, 5, 30000);
const controls = new OrbitControls(camera, canvas);
controls.target.set(0, 120, 0);
scene.add(new THREE.HemisphereLight(0xffffff, 0x445566, 1.1));
const sun = new THREE.DirectionalLight(0xffffff, 1.6); sun.position.set(500, 900, 600); scene.add(sun);
const grid = new THREE.GridHelper(1600, 32, 0x888888, 0xbbbbbb); grid.material.opacity = 0.35; grid.material.transparent = true; scene.add(grid);

const clipPlane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 1e6);
let clipAxis = 'z';
const objs = [];       // { obj, sub, center, name, material }
const mats = new Map();
function material(sub) {
  if (!mats.has(sub)) {
    const c = SUBSYSTEMS.find((s) => s.id === sub).color;
    mats.set(sub, new THREE.MeshStandardMaterial({ color: c, roughness: 0.65, metalness: 0.05, clippingPlanes: [clipPlane], side: THREE.DoubleSide }));
  }
  return mats.get(sub);
}
function add(mesh, sub, name, extra) {
  mesh.userData = { sub, name, ...extra };
  scene.add(mesh);
  const box = new THREE.Box3().setFromObject(mesh);
  objs.push({ obj: mesh, sub, name, center: box.getCenter(new THREE.Vector3()), base: mesh.position.clone(), mat: mesh.material });
  return mesh;
}
const std = (geo, sub, name, pos, color) => {
  const m = new THREE.Mesh(geo, color != null ? new THREE.MeshStandardMaterial({ color, roughness: 0.6, clippingPlanes: [clipPlane], side: THREE.DoubleSide }) : material(sub));
  if (pos) m.position.copy(pos);
  return add(m, sub, name, { stand: true });
};

function bar(p0, p1, z, name) {
  const len = Math.hypot(p1.x - p0.x, p1.y - p0.y);
  const m = std(new THREE.BoxGeometry(len, LINK_H, LINK_T), 'running', name, new THREE.Vector3((p0.x + p1.x) / 2, (p0.y + p1.y) / 2, z), 0x9aa3ad);
  m.rotation.z = Math.atan2(p1.y - p0.y, p1.x - p0.x);
  objs.find((o) => o.obj === m).center = m.position.clone();
}
function buildStandIns() {
  for (const [k, w] of Object.entries(WHEELS)) {
    const g = new THREE.CylinderGeometry(WR, WR, WW, 48); g.rotateX(Math.PI / 2);
    std(g, 'running', 'Wheel ' + k, new THREE.Vector3(w.x, w.y, w.z), 0x2b2f35);
    for (let i = 0; i < 20; i++) {
      const a = (i / 20) * Math.PI * 2;
      const cl = new THREE.BoxGeometry(8, 8, WW);
      const m = std(cl, 'running', 'Wheel cleat ' + k, new THREE.Vector3(w.x + Math.cos(a) * WR, w.y + Math.sin(a) * WR, w.z), 0x15181c);
      m.rotation.z = a; objs.find((o) => o.obj === m).center = m.position.clone();
    }
  }
  const wp = (k) => ({ x: WHEELS[k].x, y: WHEELS[k].y });
  for (const side of [-1, 1]) {
    bar(P, wp(side < 0 ? 'FL' : 'FR'), side * ROCKER_Z, 'Rocker link');
    bar(B, wp(side < 0 ? 'ML' : 'MR'), side * BOGIE_Z, 'Bogie link (middle)');
    bar(B, wp(side < 0 ? 'RL' : 'RR'), side * BOGIE_Z, 'Bogie link (rear)');
  }
  for (const [pt, zz, nm] of [[P, ROCKER_Z, 'Rocker pivot pin'], [B, BOGIE_Z, 'Bogie pivot pin']]) {
    const g = new THREE.CylinderGeometry(4, 4, zz * 2 + 20, 16); g.rotateX(Math.PI / 2);
    std(g, 'running', nm, new THREE.Vector3(pt.x, pt.y, 0), 0xd0d5da);
  }
  for (const k of ['FL', 'FR', 'RL', 'RR']) {   // current CAD motor (Pololu 37D, 68 mm); the V5 clamp replaces it
    const g = new THREE.CylinderGeometry(18.5, 18.5, 68, 24); g.rotateX(Math.PI / 2); g.translate(0, 0, -51.5 + 34);
    const m = std(g, 'running', 'Motor ' + k + ' (37D in current CAD)', null, 0xb0443a);
    m.matrixAutoUpdate = false; m.matrix.copy(podMat(WHEELS[k])); m.matrixWorldNeedsUpdate = true;
    objs.find((o) => o.obj === m).center = new THREE.Vector3(WHEELS[k].x, WHEELS[k].y, WHEELS[k].z - Math.sign(WHEELS[k].z) * 20);
  }
  const box = (sx, sy, sz, p, sub, name, color) => std(new THREE.BoxGeometry(sx, sy, sz), sub, name, p, color);
  box(85, 17, 56, fromSTL(50, 64, 95), 'elec', 'Raspberry Pi 4 (stand-in)', 0x1f8f4e);
  box(140, 40, 100, fromSTL(50, -72, 112), 'elec', 'V5 Brain (approx. stand-in)', 0x333a44);
  box(150, 85, 100, fromSTL(-80, 0, 112), 'elec', 'LiFePO4 12.8 V 15 Ah (approx. stand-in)', 0x2c6e49);
  const lg = new THREE.CylinderGeometry(35, 35, 40, 32);
  std(lg, 'sensors', 'LiDAR (stand-in)', fromSTL(-270, 0, 355), 0x222222);
  for (const [y, yaw, nm] of [[0, 0, 'front'], [45, 0.5, 'left'], [-45, -0.5, 'right']]) {
    const m = box(14, 24, 40, fromSTL(298, y, 159), 'sensors', 'Distance sensor ' + nm + ' (approx. position)', 0x111111);
    m.rotation.y = -yaw;
  }
  const dn = box(14, 24, 40, fromSTL(268, 0, 118), 'sensors', 'Down (cliff) sensor (approx. position)', 0x111111);
  dn.rotation.z = 0;
}

async function loadParts() {
  const man = await (await fetch('/prototype/print/PRINT_MANIFEST.json')).json();
  const loader = new STLLoader();
  const byName = Object.fromEntries(man.parts.map((p) => [p.part, p]));
  await Promise.all(man.parts.map((p) => new Promise((res) => loader.load('/prototype/stl/' + p.part + '.stl', (geo) => {
    geo.applyMatrix4(STL2SIM);
    const sub = classify(p.part);
    const key = Object.keys(POD_PARTS).find((k) => p.part.includes(k + '__') || p.part.endsWith(k));
    const matl = material(sub);
    if (key) {
      POD_PARTS[key].forEach((w) => {
        const m = new THREE.Mesh(geo, matl); m.matrixAutoUpdate = false; m.matrix.copy(podMat(WHEELS[w]));
        add(m, sub, p.part.replace('PRT_', '') + ' ' + w, { printed: byName[p.part] });
        const o = objs[objs.length - 1]; const bb = new THREE.Box3().setFromBufferAttribute(geo.attributes.position).applyMatrix4(m.matrix); o.center = bb.getCenter(new THREE.Vector3());
      });
    } else {
      const m = new THREE.Mesh(geo, matl);
      if (sub === 'arm') m.position.set(0, 430, 0);                // exploded rack above the deck
      if (sub === 'coupon') m.position.set(0, 0, 0);
      add(m, sub, p.part.replace('PRT_', ''), { printed: byName[p.part] });
    }
    res();
  }, undefined, () => res()))));
  return man;
}

// ---------- UI ----------
const state = { vis: Object.fromEntries(SUBSYSTEMS.map((s) => [s.id, s.id !== 'coupon'])), explode: 0, measure: false, colorMat: false, pts: [] };
function applyVis() {
  objs.forEach((o) => { o.obj.visible = state.vis[o.sub]; });
}
function buildToggles() {
  $('toggles').innerHTML = SUBSYSTEMS.map((s) => `<label><input type="checkbox" data-sub="${s.id}" ${state.vis[s.id] ? 'checked' : ''}><span class="sw" style="background:#${s.color.toString(16).padStart(6, '0')}"></span>${s.name}</label>`).join('');
  $('toggles').onchange = (e) => { state.vis[e.target.dataset.sub] = e.target.checked; applyVis(); };
}
function applyExplode() {
  const c = new THREE.Vector3(0, 120, 0), k = state.explode / 100 * 0.9;
  objs.forEach((o) => {
    const d = o.center.clone().sub(c); d.y *= 0.6;
    const off = d.multiplyScalar(k);
    if (o.obj.matrixAutoUpdate) o.obj.position.copy(o.base).add(off);
    else { if (!o.baseM) o.baseM = o.obj.matrix.clone(); o.obj.matrix.copy(new THREE.Matrix4().makeTranslation(off.x, off.y, off.z).multiply(o.baseM)); }
  });
}
function applyClip() {
  const v = Number($('clip').value);
  const n = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] }[clipAxis];
  clipPlane.normal.set(-n[0], -n[1], -n[2]);                  // keep everything on the low side of the cut
  clipPlane.constant = v >= 100 ? 1e6 : (v / 100) * 400;      // cut position slides from -400 to +400 mm
}
function applyColor() {
  objs.forEach((o) => {
    if (!o.obj.userData.printed || o.obj.userData.stand) return;
    const mt = o.obj.userData.printed.material || '';
    const col = state.colorMat ? (mt.includes('PETG') ? 0xe8812f : 0x4aa3ff) : SUBSYSTEMS.find((s) => s.id === o.sub).color;
    o.obj.material = o.obj.material.clone(); o.obj.material.color.setHex(col);
  });
  $('color').classList.toggle('on', state.colorMat);
}
function setCam(kind) {
  const d = 1050, t = controls.target;
  const pos = { iso: [d * 0.8, d * 0.6, d * 0.9], top: [0, d * 1.3, 1], side: [0, 300, d * 1.2], front: [d * 1.2, 300, 0] }[kind];
  camera.position.set(t.x + pos[0], t.y + pos[1], t.z + pos[2]); controls.update();
}
function buildFeatures() {
  $('features').innerHTML = FEATURES.map((f, i) => `<div class="feat" data-i="${i}"><b>${i + 1}.</b> ${f.t}<br><small>${f.d}</small></div>`).join('');
  $('labels').innerHTML = FEATURES.map((f, i) => `<div class="dot" data-i="${i}">${i + 1}</div>`).join('');
  const sel = (i) => {
    document.querySelectorAll('.feat,.dot').forEach((e) => e.classList.toggle('on', +e.dataset.i === i));
    const f = FEATURES[i]; $('hudTitle').textContent = (i + 1) + '. ' + f.t; $('hudText').textContent = f.d;
    controls.target.set(...f.at);
  };
  document.querySelectorAll('.feat').forEach((e) => (e.onclick = () => sel(+e.dataset.i)));
  $('labels').onclick = (e) => { if (e.target.dataset.i) sel(+e.target.dataset.i); };
}
const v3 = new THREE.Vector3();
function placeLabels() {
  const r = canvas.getBoundingClientRect();
  document.querySelectorAll('.dot').forEach((el) => {
    const f = FEATURES[+el.dataset.i]; v3.set(...f.at); v3.project(camera);
    const ex = state.explode;     // keep dots near their part while exploded
    el.style.display = v3.z > 1 ? 'none' : '';
    el.style.left = (v3.x * 0.5 + 0.5) * r.width + 'px'; el.style.top = (-v3.y * 0.5 + 0.5) * r.height + 'px';
  });
}
// measuring
const ray = new THREE.Raycaster(), mouse = new THREE.Vector2();
let measureLine = null;
canvas.addEventListener('click', (e) => {
  if (!state.measure) return;
  const r = canvas.getBoundingClientRect(); mouse.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
  ray.setFromCamera(mouse, camera);
  const hit = ray.intersectObjects(objs.filter((o) => o.obj.visible).map((o) => o.obj), false)[0];
  if (!hit) return;
  state.pts.push(hit.point.clone()); if (state.pts.length > 2) state.pts = [hit.point.clone()];
  if (measureLine) { scene.remove(measureLine); measureLine = null; }
  if (state.pts.length === 2) {
    measureLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints(state.pts), new THREE.LineBasicMaterial({ color: 0xffb300, depthTest: false }));
    scene.add(measureLine);
    const d = state.pts[0].distanceTo(state.pts[1]), a = state.pts[0], b = state.pts[1];
    $('hudTitle').textContent = 'Distance ' + d.toFixed(1) + ' mm';
    $('hudText').textContent = 'dx ' + Math.abs(a.x - b.x).toFixed(1) + '  dy(up) ' + Math.abs(a.y - b.y).toFixed(1) + '  dz ' + Math.abs(a.z - b.z).toFixed(1) + ' mm. At the sim K=8.16 scale multiply by 8.16 for full-size.';
  } else { $('hudTitle').textContent = 'Measure: pick the second point'; $('hudText').textContent = ''; }
});
$('measure').onclick = () => { state.measure = !state.measure; $('measure').classList.toggle('on', state.measure); state.pts = []; if (measureLine) { scene.remove(measureLine); measureLine = null; } };
$('color').onclick = () => { state.colorMat = !state.colorMat; applyColor(); };
$('explode').oninput = (e) => { state.explode = +e.target.value; applyExplode(); };
$('clip').oninput = applyClip;
document.querySelectorAll('[data-axis]').forEach((b) => (b.onclick = () => { clipAxis = b.dataset.axis; applyClip(); }));
document.querySelectorAll('[data-cam]').forEach((b) => (b.onclick = () => setCam(b.dataset.cam)));

function resize() {
  const r = canvas.parentElement.getBoundingClientRect();
  renderer.setSize(r.width, r.height, false); camera.aspect = r.width / r.height; camera.updateProjectionMatrix();
}
addEventListener('resize', resize);
function loop() { controls.update(); renderer.render(scene, camera); placeLabels(); requestAnimationFrame(loop); }

buildStandIns();
buildToggles(); buildFeatures(); resize(); setCam('iso');
loadParts().then((man) => {
  applyVis(); applyColor();
  $('hudTitle').textContent = man.parts.length + ' printed parts loaded';
  $('hudText').innerHTML = '<small>Click a numbered dot or a feature in the list. Window total: ' + objs.length + ' objects.</small>';
  window.__proto = { objs, camera, state };
}).catch((e) => { $('hudTitle').textContent = 'Could not load parts'; $('hudText').textContent = String(e); });
applyVis();
loop();
