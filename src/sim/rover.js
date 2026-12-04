// AEGIS-V1 (team design) full-scale vehicle model on top of Rapier.
//  - Sprung chassis = Rapier rigid body (real collisions with rocks, structures, cargo)
//  - 6 rocker-bogie wheel stations, each with a 1-DOF unsprung mass on a long-stroke active strut
//    (the team's body_control.js: the links follow the slow ground shape, the struts take the rest)
//  - wheels: cylinder shape-casts for contact, radial tyre spring, Bekker/Janosi soil forces,
//    implicit spin dynamics, hub gearmotor with PI speed control, spring brakes, skid steer
//  - active levelling + kneel / rise ride control; the module is lifted by the deck V-saddles
//    (real contact) and locked by the two ring clamps (module_carry.js)
//  - battery power bus (charged at the AEGIS garage), motor thermal model
import * as THREE from 'three';
import { ROVER, K, K_LEGACY, MOON, REGOLITH, CARGO_TYPES, BELLY_CARRY, GROUPS, THERMAL, KEEPALIVE, DRIVE, PHYS } from './config.js';
export const VEHICLE = ROVER;
import { wheelSoil, shearFactor } from './terramechanics.js';
import { ArmSystem } from './arm.js';
import { G_ROVER, G_CARGO, G_CARGO_HELD, Q_WHEEL, Q_TERRAIN, Q_SENSOR, yawQuat } from './world.js';
import { heightAt, soilAt } from './terrain.js';

const STRUCT_STAND_COS = Math.cos(40 * Math.PI / 180);
const KS = K / K_LEGACY; // body-collider and capture metres below were drawn at the legacy 1:16.32 scale (config.js)
const ks = (v) => v * KS;

const V = () => new THREE.Vector3();
const ROVER_DT = PHYS.dt; // single source of the step (config.js; world.js asserts world.timestep equals it)
const UP = new THREE.Vector3(0, 1, 0);
const tmpQ = new THREE.Quaternion(), tmpQ2 = new THREE.Quaternion();
const qX90 = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2);

export class Rover {
  // Point masses the rover carries that are not Rapier bodies of its own (the arm-handled ACM while carried or on the deck, plus the moving
  // arm links): [{m, x, y, z}] world positions, refreshed every step by AcmHandler (acmCarry.js). They are part of the Rapier body's
  // mass properties (syncMass), so they carry weight AND inertia (was: a weight-only impulse, no inertia).
  extraLoads = [];
  get extraMass() { let m = 0; for (const e of this.extraLoads) m += e.m; return m; }
  constructor(sim, pose) {
    this.sim = sim;
    const { RAPIER, world, terrain } = sim;
    this.RAPIER = RAPIER;
    const gy = heightAt(terrain, pose.x, pose.z);
    const desc = RAPIER.RigidBodyDesc.dynamic()
      .setTranslation(pose.x, gy + ROVER.rideHeight + 0.04, pose.z)
      .setRotation(yawQuat(pose.yaw))
      .setCanSleep(false).setLinearDamping(0.0).setAngularDamping(0.02);
    this.body = world.createRigidBody(desc);
    this._mp = null;
    this.syncMass(true);
    const F = ROVER.frame, SY = ROVER.seatY, MR = CARGO_TYPES.cyl40.radius;
    const col = (d) => world.createCollider(d.setDensity(0).setFriction(0.6).setCollisionGroups(G_ROVER), this.body);
    // belly tub + deck (team model: tub y 0.065-0.185, deck top 0.225, z +-0.146 at 1:16.3)
    col(RAPIER.ColliderDesc.cuboid(F.halfLen * 0.9, (F.deckY - F.tubY0) / 2, F.tubZ).setTranslation(0, (F.deckY + F.tubY0) / 2, 0));
    col(RAPIER.ColliderDesc.cuboid(F.halfLen * 0.95, ks(0.12), F.tubZ * 1.25).setTranslation(0, F.deckY - ks(0.12), 0));
    col(RAPIER.ColliderDesc.cuboid(ks(1.38), ks(0.65), ks(1.63)).setTranslation(ks(3.08), F.deckY + ks(0.65), 0));                    // avionics pod (upperShell)
    for (const sz of [-1, 1]) col(RAPIER.ColliderDesc.cuboid(ks(0.65), ks(0.5), ks(0.65)).setTranslation(ks(4.08), F.deckY + ks(0.5), sz * ks(2.45))); // LiDAR plinths
    // V saddles at the two rings: a flat seat and two 15 deg flanks tangent to the module bottom
    for (const rx of [-ROVER.ringX, ROVER.ringX]) {
      col(RAPIER.ColliderDesc.cuboid(ks(0.41), (SY - F.deckY) / 2, ks(0.9)).setTranslation(rx, (SY + F.deckY) / 2, 0));
      for (const sz of [-1, 1]) {
        const th = 0.26, zc = Math.sin(th) * (MR + ks(0.35)), yc = SY + MR - Math.cos(th) * (MR + ks(0.35));
        const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -sz * th);
        col(RAPIER.ColliderDesc.cuboid(ks(0.41), ks(0.35), ks(0.9)).setTranslation(rx, yc, sz * zc).setRotation({ x: q.x, y: q.y, z: q.z, w: q.w }));
      }
    }
    const B = ROVER.bogie;
    for (const [cx, cz] of ROVER.corners) col(RAPIER.ColliderDesc.ball(ROVER.wheel.radius * 0.8).setTranslation(cx, B.hardpointY - B.Lmin, cz)); // wheel-arch bump stops

    this.cyl = new RAPIER.Cylinder(ROVER.wheel.width / 2, ROVER.wheel.radius);
    const Ffree = ROVER.sprungMass * MOON.g / ROVER.corners.length / ROVER.susp.k;
    this.bogies = [];
    let idx = 0;
    for (const [cx, cz, name] of ROVER.corners) {
      const b = {
        name, x: cx, z: cz,
        L: B.Lnom, Ldot: 0, Lfree: B.Lnom + Ffree, level: 0, beamS: 0,
        steer: 0, steerTarget: 0, hpVelPrev: null, strutF: 0, Lslow: B.Lnom,
        wheels: [{
          id: idx++, driven: DRIVE.driven.includes(name), off: 0, omega: 0, angle: 0, target: 0, integ: 0, torque: 0,
          slip: 0, alpha: 0, sink: 0, load: 0, contact: false, delta: 0, deltaPrev: 0,
          H: 0, Rc: 0, Fx: 0, Fy: 0, power: 0, temp: 15, fault: null,
          cp: V(), cn: V(), dragAccum: 0,
        }],
      };
      this.bogies.push(b);
    }
    this.wheels = this.bogies.flatMap((b) => b.wheels);
    this.sides = [this.bogies.filter((b) => b.z < 0), this.bogies.filter((b) => b.z > 0)]; // left / right rocker-bogie

    // command interface (body-frame velocity request)
    this.cmd = { vx: 0, vz: 0, wz: 0 };
    this._yI = 0; // degraded-drive yaw-rate integral
    this.brake = true;           // parking brake engaged at power-up
    this.estop = false;
    this.powered = true;
    // Drive limits. rpm values are PROTOTYPE motor rpm (300 no-load, 280 normal cap); wheel rpm = proto / sqrt(K).
    // rpmMode 'auto' sets the rpm continuously between crawl 120 and the 280 cap (turbo 300) from the terrain (_smartRpm).
    this.limits = { rpmCeil: ROVER.motor.protoNoLoadRpm, speed: 99, torquePct: 100 };
    this.rpm = { mode: 'auto', fixed: ROVER.motor.protoCapRpm, tier: 'crawl', proto: ROVER.motor.protoCrawlRpm, wheel: ROVER.motor.crawlRpmWheel, rough: 0, why: 'starting', want: ROVER.motor.protoCrawlRpm };
    this.turboOk = true; // set by the autonomy / driver when the way ahead is clear and straight
    this.crawlZone = false; // set by the autonomy inside precision zones (cargo approach, kneel / lift, port entry): holds the 120 rpm crawl cap
    this._smart = { rough: 0, turboT: 0, slope: 0, slip: 0, curv: 0 };
    this.leveling = true;
    this.rideOffset = 0;
    this.pitchTrim = 0; this._pitchTrimT = -1e9; // docking pitch trim target (rad), see _leveling and Autonomy docking
    this.lights = true;
    this.previewK = null;

    this.lift = { pos: 0, target: 0, stageX: 0, stageXT: 0, stageZ: 0, stageZT: 0, clamp: 'open', clampT: 0, cargo: null, joint: null, base: null, trolleyX: 0, msg: '' };
    this.power = { soc: 0.92, wh: ROVER.battery.capacityWh * 0.92, solarW: 0, loadW: 0, netW: 0, driveW: 0, mastYaw: 0, sunlit: 1, energyUsedWh: 0, energyGenWh: 0, regenWh: 0 };
    this.arm = new ArmSystem();   // two 3-DOF ACM arms (arm.js, plan s4); stowed and idle until commanded
    this._shadowT = 0;
    this.odo = { dist: 0 };
    this.stats = { maxTilt: 0, minMargin: 99 };
    this.tilt = { roll: 0, pitch: 0, margin: 99 };
    this._prevPos = null;
    // scratch
    this._v = { pos: V(), lin: V(), ang: V(), com: V(), Yb: V(), Xb: V(), Zb: V(), Q: new THREE.Quaternion() };
  }

  get mass() { return ROVER.sprungMass + ROVER.corners.length * ROVER.unsprungMassPerBogie; }

  // ---- single mass-properties path ----------------------------------------------------------------------------------
  // Sprung body (ROVER.sprungMass at comLocal, ROVER.inertia about it) + the six unsprung corners (point masses at their
  // nominal axles) + the held point loads (extraLoads: arm links, carried / deck ACM). Body frame. The Rapier body gets
  // all of it (syncMass), so tyre forces accelerate the whole vehicle (was: the 6,200 kg sprung mass only, ~1.29x too
  // fast empty, ~1.88x carrying an ACM). Along the strut axis the unsprung masses keep their own 1-DOF dynamics; step()
  // takes their along-strut weight and inertia back out of the body (see the strut block), so they are not counted twice.
  // Products of inertia are neglected (the corners are symmetric; the loads ride on the centreline).
  massProps(loads = this.extraLoads) {
    const B = ROVER.bogie, mu = ROVER.unsprungMassPerBogie, cl = ROVER.comLocal, Is = ROVER.inertia;
    const pts = [];
    for (const [cx, cz] of ROVER.corners) pts.push({ m: mu, x: cx, y: B.hardpointY - B.Lnom - B.wheelBelowPivot, z: cz });
    if (loads.length && this.body) {
      const t = this.body.translation(), r = this.body.rotation();
      const qi = new THREE.Quaternion(r.x, r.y, r.z, r.w).invert(), v = new THREE.Vector3();
      for (const e of loads) { v.set(e.x - t.x, e.y - t.y, e.z - t.z).applyQuaternion(qi); pts.push({ m: e.m, x: v.x, y: v.y, z: v.z }); }
    }
    let m = ROVER.sprungMass, sx = m * cl.x, sy = m * cl.y, sz = m * cl.z;
    for (const p of pts) { m += p.m; sx += p.m * p.x; sy += p.m * p.y; sz += p.m * p.z; }
    const c = { x: sx / m, y: sy / m, z: sz / m };
    const ms = ROVER.sprungMass, dx = cl.x - c.x, dy = cl.y - c.y, dz = cl.z - c.z;
    const I = { x: Is.x + ms * (dy * dy + dz * dz), y: Is.y + ms * (dx * dx + dz * dz), z: Is.z + ms * (dx * dx + dy * dy) };
    for (const p of pts) {
      const ax = p.x - c.x, ay = p.y - c.y, az = p.z - c.z;
      I.x += p.m * (ay * ay + az * az); I.y += p.m * (ax * ax + az * az); I.z += p.m * (ax * ax + ay * ay);
    }
    return { m, com: c, I };
  }
  // Push massProps() to the Rapier body when the load set changes (attach / detach: mass differs by > 1 kg) or the loads have
  // moved the CoM by > 2 cm (arm motion). The body velocity is corrected so no point on the vehicle jumps (Rapier's linvel is
  // the CoM velocity). Called from the constructor and at the top of step(), so an AcmHandler attach / detach is picked up next step.
  syncMass(force = false) {
    const mp = this.massProps(), old = this._mp;
    if (!force && old && Math.abs(mp.m - old.m) < 1 && Math.hypot(mp.com.x - old.com.x, mp.com.y - old.com.y, mp.com.z - old.com.z) < 0.02) return false;
    const b = this.body;
    if (old) {
      const r = b.rotation(), q = new THREE.Quaternion(r.x, r.y, r.z, r.w);
      const d = new THREE.Vector3(mp.com.x - old.com.x, mp.com.y - old.com.y, mp.com.z - old.com.z).applyQuaternion(q);
      const w = b.angvel(), v = b.linvel();
      b.setLinvel({ x: v.x + w.y * d.z - w.z * d.y, y: v.y + w.z * d.x - w.x * d.z, z: v.z + w.x * d.y - w.y * d.x }, true);
    }
    b.setAdditionalMassProperties(mp.m, mp.com, mp.I, { x: 0, y: 0, z: 0, w: 1 }, true);
    this._mp = mp;
    return true;
  }
  get totalMass() { return (this._mp ? this._mp.m : this.mass + this.extraMass) + (this.loaded ? this.lift.cargo.T.mass : 0); }
  // Ride height the struts have actually reached (mean strut extension from nominal, from the strut position sensors), as opposed to
  // lift.pos, which is the commanded set point. They differ while the body is still moving and by the sag under a new load.
  get rideActual() { let s = 0; for (const b of this.bogies) s += b.L; return s / this.bogies.length - ROVER.bogie.Lnom; }
  get loaded() { return !!(this.lift.cargo && this.lift.joint); }

  pose() {
    const t = this.body.translation(), r = this.body.rotation();
    const q = new THREE.Quaternion(r.x, r.y, r.z, r.w);
    const fwd = new THREE.Vector3(1, 0, 0).applyQuaternion(q);
    return { x: t.x, y: t.y, z: t.z, q, yaw: Math.atan2(-fwd.z, fwd.x), fwd };
  }

  // ---- kinematic command -> wheel speed targets. Skid steer (team design v6+): fixed wheels,
  // each side runs at v +- w * z; lateral velocity requests are ignored (no crab on skid steer).
  // top ground speed allowed right now (m/s): smart-rpm tier, the user speed limit, and the payload limit
  speedCap() {
    const v = this.rpm.wheel * 2 * Math.PI / 60 * ROVER.wheel.radius;
    let cap = Math.min(v, this.limits.speed, this.loaded ? ROVER.speedLimitLoaded : ROVER.speedLimitEmpty);
    if (this.arm.payload && this.arm.lifted) cap = 0;        // plan s6.3: no driving with the ACM suspended
    else if (!this.arm.stowed) cap = Math.min(cap, 0.1);     // 0.1 m/s while the arms are out
    return cap;
  }

  // Smart rpm v2 (v1.5.0). Each condition sets its own rpm ceiling on a smooth ramp between crawl (120) and the 280
  // cap, and the drive runs at the lowest of them: no tier jumps, and the HUD names the condition that is holding it
  // back. Turbo (300, the no-load speed) still needs flat, smooth, grippy, straight and clear ground, empty.
  // Inputs are low-pass filtered (slip and slope 0.6 s, roughness 0.8 s, curvature 0.4 s) so the rpm does not hunt
  // over single bumps; it then rises gently (40 rpm/s) and falls faster (160 rpm/s; loaded: the nose-over-safe rate).
  //   ceilings (prototype rpm, cap C = 280, crawl c = 120):
  //   slope      C at <= 4 deg (loaded 2)  ->  c at 12 deg (loaded 7)
  //   slip       C at <= 6 %               ->  c at 22 %
  //   roughness  C at <= 0.25              ->  c at 0.7
  //   tip margin c at <= 14 deg            ->  C at 30 deg
  //   turn       the outer side runs at (1 + |k| b) x the centre speed (b = 3.84 m half track): the centre rpm is cut
  //              so the outer wheels stay under the cap and the commanded curvature is kept exactly (see _allocate)
  //   motor temperature C below 95 C -> 150 at 120 C;  battery < 15 % -> 160;  thermal brain (thermalRpm)
  _smartRpm(dt) {
    const M = ROVER.motor, k = 1 / Math.sqrt(K), S = this._smart, R = this.rpm;
    const C = M.protoCapRpm, c0 = M.protoCrawlRpm;
    const av = this.body.angvel();
    const rate = Math.hypot(av.x, av.z);
    let strut = 0, slip = 0, n = 0, hot = 0;
    for (const w of this.wheels) { if (w.declutched) continue; slip += Math.abs(w.slip); hot = Math.max(hot, w.temp); n++; }
    for (const b of this.bogies) strut += Math.abs(b.Ldot);
    strut /= this.bogies.length; slip /= Math.max(1, n);
    const speed = this.body.linvel(); const v = Math.hypot(speed.x, speed.z);
    // roughness = chassis rocking + strut travel rate, normalised by speed
    const raw = (rate * 6 + strut) / Math.max(1, v);
    S.rough += (raw - S.rough) * Math.min(1, dt / 0.8);
    const slopeNow = Math.max(Math.abs(this.tilt.pitch), Math.abs(this.tilt.roll)) * 180 / Math.PI;
    S.slope += (slopeNow - S.slope) * Math.min(1, dt / 0.6);
    S.slip += (slip - S.slip) * Math.min(1, dt / 0.6);
    const kNow = Math.abs(this.cmd.vx) > 0.05 ? Math.abs(this.cmd.wz / this.cmd.vx) : 0;
    S.curv += (kNow - S.curv) * Math.min(1, dt / 0.4);
    const mg = this.tilt.marginF ?? this.tilt.margin;
    const loaded = this.loaded;
    const lerp = (x, x0, x1, y0, y1) => y0 + (y1 - y0) * Math.max(0, Math.min(1, (x - x0) / (x1 - x0)));
    const half = Math.abs(ROVER.corners[0][1]);
    const lims = [
      [loaded ? lerp(S.slope, 2, 7, C, c0) : lerp(S.slope, 4, 12, C, c0), () => `slope ${S.slope.toFixed(0)} deg`],
      [lerp(S.slip, 0.06, 0.22, C, c0), () => `wheel slip ${(S.slip * 100).toFixed(0)}%`],
      [lerp(S.rough, 0.25, 0.7, C, c0), () => 'rough ground'],
      [lerp(mg, 14, 30, c0, C), () => `tip margin ${mg.toFixed(0)} deg`],
      [Math.max(c0, C / (1 + S.curv * half)), () => `turning (R ${S.curv > 1e-3 ? (1 / S.curv).toFixed(0) : '-'} m)`],
      [lerp(hot, 95, 120, C, 150), () => `motor ${hot.toFixed(0)} C`],
      [this.power.soc < 0.15 ? 160 : C, () => 'battery low'],
      [this.thermalRpm ?? C, () => 'thermal rev-down'], // thermal brain (thermal.js)
      [this.crawlZone ? c0 : C, () => 'precision zone crawl'], // MISSION.crawlApproachM / crawlDockM (autonomy.js)
    ];
    let want = C, why = 'clear ground';
    for (const [r, label] of lims) if (r < want - 0.5) { want = r; why = label(); }
    // turbo: everything clean and the autonomy / driver reports a straight, clear, mapped stretch
    if (!loaded && want >= C - 0.5 && S.slope < 4 && S.rough < 0.25 && S.slip < 0.06 && mg > 30 && S.curv < 0.012 && hot < 95 && this.power.soc > 0.15 && this.turboOk) {
      S.turboT += dt;
      if (S.turboT > 1.0) { want = M.protoNoLoadRpm; why = 'flat, smooth, straight, clear'; } else why = 'turbo arming';
    } else S.turboT = 0;
    if (R.mode === 'fixed') { want = Math.min(R.fixed, this.thermalRpm ?? Infinity); why = `locked at ${R.fixed} rpm`; }
    want = Math.min(want, this.limits.rpmCeil);
    const tier = R.mode === 'fixed' ? 'manual' : want > C + 1 ? 'turbo' : want >= 230 ? 'fast' : want > 150 ? 'cruise' : 'crawl';
    // ramp: up gently, down faster. Loaded: an instant rpm cut clamps the wheel targets past the _allocate
    // acceleration limiter and brakes the 6.8 m-CoM vehicle onto its front wheels (CHANGES.md §14)
    const down = loaded ? ROVER.accel.lonLoaded * 60 / (2 * Math.PI * ROVER.wheel.radius * k) * dt : 160 * dt;
    R.proto = want < R.proto ? Math.max(want, R.proto - down) : Math.min(want, R.proto + 40 * dt);
    R.wheel = R.proto * k;
    R.want = want; R.tier = tier; R.why = why; R.rough = S.rough;
  }

  _allocate(dt, stopping = false) {
    const r = ROVER.wheel.radius, A = ROVER.accel;
    let { vx, wz } = this.cmd;
    if (stopping) { vx = 0; wz = 0; }
    const lim = this.speedCap();
    if (Math.abs(vx) > lim) vx = Math.sign(vx) * lim;
    // tip-over governor: lateral acceleration v*w and longitudinal acceleration are limited so the
    // resultant stays inside the support polygon (loaded CoM ~6.8 m up on a 7.8 m x 7.7 m footprint)
    // dynamic tip margin: the static margin minus the lean the manoeuvre adds (atan(a/g)); keep 8 deg spare
    const mgn = this.tilt.marginF ?? this.tilt.margin;
    const aTip = MOON.g * Math.tan(Math.min(60, Math.max(0.3, mgn - 8)) * Math.PI / 180);
    const aLat = Math.min(this.loaded ? A.latLoaded : A.lat, aTip), aLon = Math.min(this.loaded ? A.lonLoaded : A.lon, aTip * 1.2) * (stopping ? A.estopFactor : 1);
    if (Math.abs(vx * wz) > aLat) vx = Math.sign(vx) * aLat / Math.abs(wz);
    const f = this._cmdF || (this._cmdF = { vx: 0, wz: 0 });
    f.vx += Math.max(-aLon * dt, Math.min(aLon * dt, vx - f.vx));
    f.wz += Math.max(-A.yaw * dt, Math.min(A.yaw * dt, wz - f.wz));
    vx = f.vx; wz = f.wz;
    // degraded drive (a driven wheel's motor is dead): the side with fewer drivers under-delivers yaw (pivot efficiency 0.10 with
    // FL dead). Slow yaw-rate integral on the commanded wz (gain DRIVE.degYawGain) restores the commanded turn; healthy rover unchanged.
    if (this.wheels.some((w) => w.driven && w.fault === 'motor') && Math.abs(wz) > 0.005) {
      const yr = this.body.angvel(), Yb = new THREE.Vector3(0, 1, 0).applyQuaternion(this.body.rotation());
      const bodyYawRate = yr.x * Yb.x + yr.y * Yb.y + yr.z * Yb.z;
      this._yI = Math.max(-0.5, Math.min(0.5, (this._yI || 0) + (wz - bodyYawRate) * dt));
      wz += DRIVE.degYawGain * this._yI;
    } else this._yI = 0;
    const rpmOmega = this.rpm.wheel * 2 * Math.PI / 60;
    // keep the commanded curvature when the outer side hits the rpm limit: scale v and w together. (Was: each wheel
    // clipped on its own, so the outer side saturated while the inner side did not, the side-to-side speed split
    // changed, and the rover skidded into a tighter or looser turn than asked.)
    let peak = 0;
    for (const b of this.bogies) peak = Math.max(peak, Math.abs(vx + wz * b.z) / r);
    const sc = peak > rpmOmega && peak > 1e-9 ? rpmOmega / peak : 1;
    for (const b of this.bogies) {
      b.steerTarget = 0; b.steer = 0;
      const speed = (vx + wz * b.z) * sc;
      for (const w of b.wheels) w.target = speed / r;
    }
  }

  step(dt) {
    const { world } = this.sim;
    const sv = this._v;
    const t = this.body.translation(), r = this.body.rotation();
    sv.pos.set(t.x, t.y, t.z); sv.Q.set(r.x, r.y, r.z, r.w);
    const lv = this.body.linvel(), av = this.body.angvel(), c = this.body.worldCom();
    sv.lin.set(lv.x, lv.y, lv.z); sv.ang.set(av.x, av.y, av.z); sv.com.set(c.x, c.y, c.z);
    const Q = sv.Q, Yb = sv.Yb.set(0, 1, 0).applyQuaternion(Q), Xb = sv.Xb.set(1, 0, 0).applyQuaternion(Q), Zb = sv.Zb.set(0, 0, 1).applyQuaternion(Q);
    const B = ROVER.bogie, Wp = ROVER.wheel, S = ROVER.susp, M = ROVER.motor;
    const g = MOON.g, mu = ROVER.unsprungMassPerBogie;
    this.syncMass();
    const totalMass = this.totalMass; // single mass path: sprung + unsprung + held loads (+ the clamped module), = the Rapier body

    // E-STOP is a category-1 stop: the drives decelerate the vehicle at the tip-safe rate, then the
    // spring brakes set and drive power is removed (an instant lock-up would tip a loaded AEGIS).
    const arrayHold = this.sim.health && this.sim.health.array.state !== 'stowed';
    const speedNow = sv.lin.length();
    if (this.estop && !this._estopT0) this._estopT0 = this.sim.time;
    if (!this.estop) this._estopT0 = 0;
    const stopping = this.estop && this.powered && speedNow > 0.04 && this.sim.time - this._estopT0 < 12;
    if (this.estop && !stopping && this.powered) { this.powered = false; this.brake = true; }
    const halt = (this.estop && !stopping) || !this.powered || arrayHold;
    if ((this.estop && !stopping) || !this.powered || stopping) { this.cmd.vx = this.cmd.vz = this.cmd.wz = 0; }
    if (halt) this._cmdF = { vx: 0, wz: 0 };
    this._allocate(dt, stopping || arrayHold);
    const f = this._cmdF;
    const cmdZero = Math.abs(f.vx) + Math.abs(f.wz) < 1e-3 && (arrayHold || Math.abs(this.cmd.vx) + Math.abs(this.cmd.wz) < 1e-6);
    const parkBrake = halt || this.brake || (cmdZero && speedNow < 0.03);
    const pivoting = Math.abs(this._cmdF.wz) > 0.02 && Math.abs(this._cmdF.vx) < 0.3; // turn-in-place command (skid-steer pivot)
    const turning = Math.abs(this._cmdF.wz) > 0.02; // any yaw command (pivot or arc): sliding-direction saturation blend applies

    const vel = V(), tmp = V(), tl = V(), tlat = V(), F = V(), hp = V(), wc = V(), dirW = V(), rel = V();
    let nContacts = 0;
    for (const b of this.bogies) for (const w of b.wheels) if (w.contact) nContacts++;
    let hCom = ROVER.comLocal.y, IxTot = ROVER.inertia.x, IzTot = ROVER.inertia.z;
    if (this.loaded) {
      const c = this.lift.cargo, mc = c.T.mass, ct = c.body.translation();
      const hc = V().set(ct.x - sv.pos.x, ct.y - sv.pos.y, ct.z - sv.pos.z).dot(Yb);
      const hr = ROVER.comLocal.y, m0 = this.mass;
      hCom = (m0 * hr + mc * hc) / totalMass;
      const rc = c.T.radius || (c.T.width / 2);
      IxTot += m0 * (hr - hCom) ** 2 + mc * ((hc - hCom) ** 2 + 0.5 * rc * rc);
      IzTot += m0 * (hr - hCom) ** 2 + mc * ((hc - hCom) ** 2 + (c.T.length * c.T.length) / 12);
    }
    const nC = Math.max(1, nContacts);
    // Translational + roll/pitch rotational effective mass at the wheel ground patch: carrying high-CoM cargo
    // lowers mEffLat well below totalMass, and exceeding 2*mEffLat caused 60 Hz lateral tire chatter.
    const mEffLat = (this.loaded ? 0.55 * (1 / (1 / totalMass + (hCom * hCom) / IxTot)) : 0.6 * totalMass) / nC;
    const mEffLon = (this.loaded ? 0.6 * (1 / (1 / totalMass + (hCom * hCom) / IzTot)) : 0.6 * totalMass) / nC;
    const Lstart = B.Lmin - ks(0.32);
    const maxCast = B.Lmax + B.halfSpan * Math.sin(B.maxBeamAngle) + 0.12 - Lstart;
    const gvec = tmp.set(0, -g, 0).clone();
    let driveW = 0;
    const smax = Math.sin(B.maxBeamAngle);

    // ---- rocker-bogie: each side's rocker + bogie share the load equally across its three wheels
    // (rocker pivot at x=0, bogie pivot at x=-L/3: F_front = F_mid = F_rear for any wheel heights). The
    // mean spring force of the side is applied to every wheel; the differential bar to the other side
    // keeps a fraction `diff` of each wheel's own spring (that is what holds the body pitch).
    {
      const kr = totalMass / this.mass, S0 = ROVER.susp, RB = ROVER.rb;
      for (const side of this.sides) {
        let m = 0;
        for (const b of side) { b._own = S0.k * kr * (b.Lfree + b.level - b.L) - S0.c * kr * b.Ldot; m += b._own; }
        m /= side.length;
        side._m = m;
      }
      // A rocker-bogie with a differential has no warp (diagonal) stiffness: the body cannot preload one diagonal
      // pair of corners against the other. The per-corner levelling seats could, and did: parked on flat ground the
      // wheel loads read 3.1 / 1.5 / 2.0 / 1.7 / 1.5 / 3.2 kN. Remove the warp component of the corner spring forces.
      { let wf = 0, nw = 0;
        for (const b of this.bogies) if (b.x !== 0) { wf += Math.sign(b.x) * Math.sign(b.z) * b._own; nw++; }
        wf /= nw || 1;
        // only with all four corner wheels on the ground: with one in the air the remaining three need that stiffness
        if (nw === 4 && this.bogies.every((b) => b.x === 0 || b.wheels[0].contact)) for (const b of this.bogies) if (b.x !== 0) b._own -= Math.sign(b.x) * Math.sign(b.z) * wf; }
      for (const side of this.sides) for (const b of side) b._fs = (1 - RB.diff) * side._m + RB.diff * b._own;
    }
    for (const b of this.bogies) {
      // hardpoint and its velocity
      hp.set(b.x, B.hardpointY, b.z).applyQuaternion(Q).add(sv.pos);
      rel.copy(hp).sub(sv.com);
      const vhp = V().copy(sv.ang).cross(rel).add(sv.lin);
      let aAlong = 0;
      if (b.hpVelPrev) aAlong = vhp.clone().sub(b.hpVelPrev).dot(Yb) / dt;
      b.hpVelPrev = vhp;
      const cs = Math.cos(b.steer), sn = Math.sin(b.steer);
      dirW.set(cs, 0, -sn).applyQuaternion(Q);
      tmpQ.setFromAxisAngle(UP, b.steer); tmpQ2.copy(Q).multiply(tmpQ).multiply(qX90);
      const rot = { x: tmpQ2.x, y: tmpQ2.y, z: tmpQ2.z, w: tmpQ2.w };
      const Lc = [Infinity, Infinity];
      const hits = [null, null];
      for (let j = 0; j < b.wheels.length; j++) {
        const w = b.wheels[j];
        wc.set(b.x + cs * w.off, B.hardpointY - Lstart - B.wheelBelowPivot, b.z - sn * w.off).applyQuaternion(Q).add(sv.pos);
        const hit = world.castShape({ x: wc.x, y: wc.y, z: wc.z }, rot, { x: -Yb.x, y: -Yb.y, z: -Yb.z }, this.cyl, 0, maxCast, true, undefined, Q_WHEEL, undefined, this.body);
        // Step-climb limit: a wheel can roll up an edge at most ~0.85 r above the ground it is on.
        // Taller faces are walls (the leg and wheel-guard colliders stop the vehicle).
        w.blocked = false;
        // A wheel on a man-made structure (lander, buildings, posts) only bears on a face it can stand on: the
        // contact can push only along its normal, so a face steeper than the friction cone (atan 0.7 = 35 deg,
        // 40 deg allowed) is a wall for the chassis colliders to meet, not ground. A cast that starts inside a
        // structure (toi 0) is a wall too. Without this the suspension pushed straight up off any face the
        // cast touched, and the rover walked up the lander's leg struts until it rolled over (pitch 64-70 deg).
        // Checked against the body axis and true vertical: body-only let a rolled rover see the leg as ground.
        if (hit && (hit.collider.collisionGroups() >>> 16) & GROUPS.STRUCT) {
          const ny = hit.normal1.x * Yb.x + hit.normal1.y * Yb.y + hit.normal1.z * Yb.z;
          if (hit.time_of_impact <= 1e-4 || ny < STRUCT_STAND_COS || hit.normal1.y < STRUCT_STAND_COS) { w.blocked = true; continue; }
        }
        if (hit && w.groundY != null && hit.witness1.y - w.groundY > ROVER.climbMax && hit.time_of_impact > 1e-4) { w.blocked = true; }
        else if (hit) { Lc[j] = Lstart + hit.time_of_impact + w.sink; hits[j] = hit; }
      }
      // walking beam equalisation (quasi-static beam angle)
      let s;
      if (b.wheels.length === 1) s = 0;
      else if (Lc[0] === Infinity && Lc[1] === Infinity) s = b.beamS * 0.9;
      else if (Lc[0] === Infinity) s = -smax; else if (Lc[1] === Infinity) s = smax;
      else s = Math.max(-smax, Math.min(smax, (Lc[1] - Lc[0]) / (2 * B.halfSpan)));
      b.beamS = s;

      let FtireY = 0;
      for (let j = 0; j < b.wheels.length; j++) {
        const w = b.wheels[j];
        const sign = j === 0 ? -1 : 1; // wheel 0 is the forward wheel: L0 = L - a s
        const Li = b.L + sign * B.halfSpan * s;
        const delta = Lc[j] === Infinity ? -1 : Li - Lc[j];
        const hit = hits[j];
        const ddot = w.deltaPrev == null ? 0 : (delta - w.deltaPrev) / dt; // null after a warp hand-back (railsEnd)
        w.deltaPrev = delta;
        let N = 0;
        if (delta > 0 && hit) N = Math.max(0, Math.min(400000, Wp.tireK * delta + Wp.tireC * ddot));
        w.contact = N > 0;
        w.load = N;
        // ---- motor torque (PI speed loop) ---------------------------------------
        const idler = !w.driven;                 // ML / MR: passive idler, no motor, no brake (plan s5.7)
        const failed = w.fault === 'motor' || idler;
        const braked = (parkBrake && !idler) || w.fault === 'seized';
        const seized = w.fault === 'seized';
        // Torque-speed (back-EMF) derate applies only while MOTORING (T x omega > 0): braking / regenerating, the back-EMF adds to
        // the drive voltage and the full current limit is available (actuators.js eval: I = (uV - ke w) / R). Was: derated always,
        // so the drive could barely brake near the no-load speed.
        const tBase = M.peakTorque * (this.limits.torquePct / 100) * (this.thermalTorqueK ?? 1) * (w.temp > 110 ? Math.max(0.2, 1 - (w.temp - 110) / 30) : 1);
        const tLim = (T, om) => (T * om > 0 ? tBase * Math.max(0, Math.min(1, (M.noLoadSpeed - Math.abs(om)) / (M.noLoadSpeed * 0.25))) : tBase);
        const clampT = (T, om) => { const L = tLim(T, om); return Math.max(-L, Math.min(L, T)); };
        let Tm = 0;
        if (parkBrake || failed || seized) w.integ = 0;
        if (!w.contact) {
          if (!parkBrake && !failed && !seized) {
            const e = w.target - w.omega;
            w.integ = Math.max(-0.8, Math.min(0.8, w.integ + e * dt));
            Tm = clampT(M.kp * e + M.ki * w.integ, w.omega);
          }
          w.torque = Tm;
          // free spinning wheel
          w.airT = (w.airT || 0) + dt; if (w.airT > 0.6 && !w.blocked) w.groundY = null;
          w.omega += dt * Tm / Wp.inertia;
          if (braked) w.omega = 0;
          else if (idler) w.omega *= Math.exp(-dt * DRIVE.idlerViscous / Wp.inertia);
          w.Fx = w.Fy = w.H = w.Rc = 0; w.slip = 0; w.sink *= 0.9;
          w.angle += w.omega * dt;
          if (!idler) driveW += this._motorPower(Tm, w.omega);
          { const Thub = this.sim.health ? this.sim.health.th.hub[w.id] : 0; w.hubQ = (w.temp - Thub) / M.thermalR; w.temp -= dt * w.hubQ / M.thermalC; }
          continue;
        }
        // ---- contact frame -----------------------------------------------------
        const n = V().set(hit.normal1.x, hit.normal1.y, hit.normal1.z);
        if (hit.time_of_impact <= 1e-5 || n.lengthSq() < 0.5) n.copy(Yb);
        w.cp.set(hit.witness1.x, hit.witness1.y, hit.witness1.z);
        w.groundY = w.groundY == null ? w.cp.y : w.groundY + (w.cp.y - w.groundY) * Math.min(1, dt * 6);
        // Contact point for the forces, the slip velocity and the parked-brake anchor: NOT the cast's witness point.
        // The witness is one arbitrary point of the contact patch. Across the tyre it flips between the two edges
        // (1.22 m apart); along the tyre it wanders +-1 cm, because 5 mm from the bottom of a 1.06 m radius tyre the
        // surface is only 12 um higher, below float32 resolution 1 km from the origin (61 um). Forces applied there
        // gave each wheel a +-1.3 kN m roll couple of random sign, and the brake anchor (300 kN/m) read the wander as
        // +-3 kN of slip: a parked rover rocked (wheel loads 1.8-2.5 kN), its six brakes fought each other at their
        // +-1.5 kN limit, it jittered +-0.004 rad/s in yaw and crept ~5 cm a minute.
        // Use the geometric point instead: the cast cylinder's centre at impact, one radius down the contact normal,
        // on the wheel's mid-plane. It depends only on the body pose, the cast distance and the facet normal.
        w.cp.set(b.x + cs * w.off, B.hardpointY - Lstart - B.wheelBelowPivot, b.z - sn * w.off).applyQuaternion(Q).add(sv.pos)
          .addScaledVector(Yb, -hit.time_of_impact).addScaledVector(n, -Wp.radius);
        w.cp.addScaledVector(Zb, -(w.cp.x - hp.x) * Zb.x - (w.cp.y - hp.y) * Zb.y - (w.cp.z - hp.z) * Zb.z);
        w.airT = 0;
        w.cn.copy(n);
        tl.copy(dirW).addScaledVector(n, -dirW.dot(n)).normalize();
        tlat.copy(n).cross(tl).normalize();
        rel.copy(w.cp).sub(sv.com);
        vel.copy(sv.ang).cross(rel).add(sv.lin);
        const vL = vel.dot(tl), vLat = vel.dot(tlat);
        const rr = Wp.radius;
        const D = 2 * rr * Wp.effDiameterFactor;
        const den = Math.max(Math.abs(rr * w.omega), Math.abs(vL), 0.06);
        const slipOf = (om) => Math.max(-1, Math.min(1, (rr * om - vL) / Math.max(Math.abs(rr * om), Math.abs(vL), 0.06)));
        const tanA = vLat / Math.max(Math.abs(vL), 0.12);
        // Fully implicit wheel spin: solve I*(om' - om)/dt = T(om') - H(om')*r by bisection.
        // f(om') is monotonic (thrust rises and motor torque falls with om'), so this is
        // unconditionally stable even when the soil thrust saturates (scrubbing turns, stalls).
        const I = Wp.inertia;
        // contact patch + shear capacity from this step's load and last step's slip (sinkage)
        // local soil (terrain.js soilAt): stiffness, cohesion and friction angle vary from patch to patch
        const sv2 = soilAt(this.sim.terrain, w.cp.x, w.cp.z, this._soilV || (this._soilV = {}));
        const soilL = this._soilL || (this._soilL = { ...REGOLITH });
        soilL.kc = REGOLITH.kc * sv2.k; soilL.kphi = REGOLITH.kphi * sv2.k; soilL.c = REGOLITH.c * sv2.k; soilL.phi = REGOLITH.phi + sv2.dphi;
        w.soilK = sv2.k;
        const base = wheelSoil(N, Wp.width, D, w.slip, tanA, soilL);
        const kRatio = base.l / REGOLITH.K;
        const Hof = (om) => { const sl = slipOf(om); return Math.sign(sl) * base.Hmax * shearFactor(Math.abs(sl) * kRatio); };
        const piT = (om) => {
          if (parkBrake || failed || seized) return 0;
          const e = w.target - om;
          const T = M.kp * e + M.ki * Math.max(-0.8, Math.min(0.8, w.integ + e * dt));
          return clampT(T, om);
        };
        // idler bearing drag (smoothed Coulomb + viscous), resists spin; implicit in om so the bisection stays monotone
        const dragT = idler ? (om) => DRIVE.idlerDragNm * Math.tanh(om / 0.02) + DRIVE.idlerViscous * om : () => 0;
        const f = (om, Textra) => I * (om - w.omega) / dt - piT(om) - Textra + Hof(om) * rr + dragT(om);
        const bisect = (Textra) => {
          let lo = w.omega - 8, hi = w.omega + 8;
          for (let it = 0; it < 16; it++) { const mid = 0.5 * (lo + hi); if (f(mid, Textra) > 0) hi = mid; else lo = mid; }
          return 0.5 * (lo + hi);
        };
        let omNew;
        if (braked) {
          // can the spring brake hold the wheel at zero this step?
          const need = I * (0 - w.omega) / dt + Hof(0) * rr;
          if (seized || Math.abs(need) <= M.brakeTorque) omNew = 0;
          else omNew = bisect(-Math.sign(w.omega || need) * M.brakeTorque);
        } else if (idler) {
          // bearing stiction: the idler stays stopped while the soil torque is below the Coulomb drag (no creep / slip while parked)
          const need = I * (0 - w.omega) / dt + Hof(0) * rr;
          omNew = Math.abs(need) <= DRIVE.idlerDragNm ? 0 : bisect(0);
        } else omNew = bisect(0);
        if (!(parkBrake || failed || seized)) {
          const e = w.target - omNew;
          const Tun = M.kp * e + M.ki * (w.integ + e * dt);
          if (Math.abs(Tun) < tLim(Tun, omNew)) w.integ = Math.max(-0.8, Math.min(0.8, w.integ + e * dt));
          Tm = piT(omNew);
        } else Tm = 0;
        w.torque = Tm;
        w.omega = omNew;
        w.angle += w.omega * dt;
        const soil = wheelSoil(N, Wp.width, D, slipOf(w.omega), tanA, soilL);
        w.slip = slipOf(w.omega);
        // an unbraked idler on a standing vehicle jitters at mm/s with the strut rocking; the slip read-out has a 2 cm/s dead band (resolver noise floor)
        if (idler && Math.abs(rr * w.omega) < 0.02 && Math.abs(vL) < 0.02) w.slip = 0;
        w.alpha = Math.atan(tanA);
        w.sink += (soil.z - w.sink) * Math.min(1, dt * 8);
        w.H = soil.H; w.Rc = soil.Rc;
        let Fx = soil.H - soil.Rc * Math.sign(vL) * Math.min(1, Math.abs(vL) / 0.05);
        let Fy = soil.Fy;
        // friction-ellipse saturation
        const mag = Math.hypot(Fx, Fy), cap = soil.Hmax * 1.02;
        if (mag > cap) {
          // Coulomb saturation: the friction force opposes the SLIDING velocity of the contact patch (tyre surface speed minus ground
          // velocity, both axes), not the ratio of the unsaturated components. With only the 4 outer wheels driven, a spinning tyre
          // that barely moves over the ground must push along its rolling direction, not be capped to a 45 deg force by a tiny vL.
          // Blended 60 / 40 with the proportional cap (full sliding direction over-responds: the pod4 square-up under the module misses centring). Only while pivoting: elsewhere (a wheel pushing against an obstacle) the proportional cap keeps the old behaviour.
          const sxv = rr * w.omega - vL, syv = -vLat, sm = Math.hypot(sxv, syv);
          if (turning && w.driven && sm > 1e-4 && Math.abs(sxv) > 1e-6) { const bl = 0.6, fx = cap * sxv / sm, fy = Math.sign(Fy || syv) * cap * Math.abs(syv) / sm; Fx = Fx * cap / mag * (1 - bl) + fx * bl; Fy = Fy * cap / mag * (1 - bl) + fy * bl; }
          else { Fx *= cap / mag; Fy *= cap / mag; }
        }
        // dead-beat guards (stability at very low speed): forces may stop, never reverse, motion
        const latCap = mEffLat * Math.abs(vLat) / dt;
        if (Math.abs(Fy) > latCap) Fy = Math.sign(Fy) * latCap;
        if (Math.abs(w.omega) < 1e-6) {
          const lonCap = mEffLon * Math.abs(vL) / dt;
          if (Math.abs(Fx) > lonCap) Fx = Math.sign(Fx) * lonCap;
        }
        // Static friction of a braked wheel (bristle / Dahl model): the locked tyre is anchored
        // to the regolith and resists with a stiff spring up to the soil shear capacity, so a
        // parked rover holds against slopes and docking-stage reaction loads without creep.
        if (Math.abs(w.omega) < 1e-6 && braked && Math.hypot(vL, vLat) < 0.06) {
          if (!w.anchor) w.anchor = w.cp.clone();
          const dx = V().subVectors(w.cp, w.anchor);
          const dL = dx.dot(tl), dT = dx.dot(tlat);
          let bx = -300000 * dL - 22000 * vL, by = -300000 * dT - 22000 * vLat;
          const capS = soil.Hmax + soil.Rc, m2 = Math.hypot(bx, by);
          if (m2 > capS) { // sliding: drag the anchor along so the bristle force stays at the limit
            bx *= capS / m2; by *= capS / m2;
            w.anchor.copy(w.cp).addScaledVector(tl, bx / 300000).addScaledVector(tlat, by / 300000);
          }
          Fx = bx; Fy = by;
          // a locked, anchored tyre is not slipping: report the force the brake actually holds. (The slip formula's
          // 0.06 m/s floor turned millimetres per second of settling into "7-12 % slip", and the instruments showed
          // 2-3 kN of drawbar pull and a 0.26 traction coefficient for a parked rover.)
          w.slip = 0; w.H = bx; w.Rc = 0;
        } else w.anchor = null;
        w.Fx = Fx; w.Fy = Fy;
        F.copy(n).multiplyScalar(N).addScaledVector(tl, Fx).addScaledVector(tlat, Fy);
        const fY = F.dot(Yb);
        FtireY += fY;
        F.addScaledVector(Yb, -fY); // tangential part goes straight into the chassis through the leg
        this.body.applyImpulseAtPoint({ x: F.x * dt, y: F.y * dt, z: F.z * dt }, { x: w.cp.x, y: w.cp.y, z: w.cp.z }, true);
        if (!idler) driveW += this._motorPower(Tm, w.omega);
        w.power = idler ? 0 : this._motorPower(Tm, w.omega);
        // thermal
        // extraHeat: degraded hub cooling path (health.js 'cool' failure; 0 when healthy)
        // heatW: thermal brain stator heating (REV UP, d-axis current: heat, no torque) + scenario motor heat (thermal.js)
        const loss = (Tm / M.peakTorque) ** 2 * 380 + Math.abs(Tm * w.omega) * (1 - M.efficiency) + (w.extraHeat || 0) + (w.heatW || 0);
        // No air on the Moon: the winding's only heat path is conduction (M.thermalR, K/W) into the hub mass, which
        // radiates (health.js _thermal, THERMAL.hub). hubQ is that conducted heat, picked up by the hub model.
        // (Was a fixed 20 W/K path to a constant -20 C "ambient", i.e. convection.)
        { const Thub = this.sim.health ? this.sim.health.th.hub[w.id] : 0;
          w.hubQ = (w.temp - Thub) / M.thermalR;
          w.temp += dt * (loss - w.hubQ) / M.thermalC; }
        w.dragAccum += Math.abs(vL) * dt;
      }
      // ---- strut / unsprung mass ------------------------------------------------
      // active leveling sets the spring seat (free length) on each corner
      // roller-screw struts: the servo's impedance schedule raises stiffness with load, so stiffness (and the damping that
      // keeps the same damping ratio) scale with the supported mass; plus skyhook body-rate damping
      // (body_control.js fast loop) on pitch and roll.
      let Fs = b._fs;
      if (b.L < B.Lmin) Fs += S.bumpK * (B.Lmin - b.L);
      if (b.L > B.Lmax) Fs -= S.bumpK * (b.L - B.Lmax);
      const gAlong = g * Yb.y;              // weight of unsprung mass along strut extension
      // Bump-stop damper, implicit (backward Euler on Ldot): explicit it had bumpC dt / mu ~ 2, at the stability limit.
      // One-sided: it acts only while the predicted stroke runs further into the stop.
      const Ldot1 = b.Ldot + dt * (Fs + mu * gAlong + mu * aAlong - FtireY) / mu;
      const cB = (b.L < B.Lmin && Ldot1 < 0) || (b.L > B.Lmax && Ldot1 > 0) ? S.bumpC : 0;
      b.Ldot = Ldot1 / (1 + dt * cB / mu);
      Fs -= cB * b.Ldot;
      b.strutF = Fs;
      b.L += b.Ldot * dt;
      // body: strut force at the hardpoint. The unsprung mass is in the Rapier body (massProps) for the motion across the strut;
      // along the strut it has its own DOF above, so its along-strut weight (mu g Yb.y) and inertia (mu aAlong) are taken back
      // out of the body here. (Was: the body had no unsprung mass at all; only the across-strut weight was added.)
      const aComp = Math.max(-20, Math.min(20, aAlong));
      F.copy(Yb).multiplyScalar(Fs + mu * (gAlong + aComp));
      this.body.applyImpulseAtPoint({ x: F.x * dt, y: F.y * dt, z: F.z * dt }, { x: hp.x, y: hp.y, z: hp.z }, true);
    }

    this._leveling(dt, Q);
    this._smartRpm(dt);
    this._liftStep(dt, Q, sv.pos);
    this.arm.step(dt, { g: MOON.g, gBody: { x: -MOON.g * Xb.y, y: -MOON.g * Yb.y }, marginF: this.tilt.marginF ?? this.tilt.margin, powered: this.powered });
    this._powerStep(dt, driveW, Q, sv.pos);
    { const cl = ROVER.comLocal; this._stability(Q, V().set(cl.x, cl.y, cl.z).applyQuaternion(Q).add(sv.pos), dt); } // sprung CoM (the Rapier CoM now includes the unsprung + loads)
    // odometer (true)
    if (this._prevPos) this.odo.dist += Math.hypot(sv.pos.x - this._prevPos.x, sv.pos.z - this._prevPos.z);
    this._prevPos = { x: sv.pos.x, z: sv.pos.z };
  }

  _motorPower(T, om) {
    const p = T * om, eff = ROVER.motor.efficiency;
    const copper = (T / ROVER.motor.peakTorque) ** 2 * 380;
    return (p >= 0 ? p / eff : p * eff * 0.7) + copper;
  }

  // Docking pitch trim: command a target body pitch (rad, + = nose up, relative to the world). Must be refreshed within 1 s.
  setPitchTrim(rad) { this.pitchTrim = rad; this._pitchTrimT = this.sim.time; }

  _leveling(dt, Q) {
    const B = ROVER.bogie, S = ROVER.susp;
    const fwd = V().set(1, 0, 0).applyQuaternion(Q), right = V().set(0, 0, 1).applyQuaternion(Q);
    const pitch = Math.asin(Math.max(-1, Math.min(1, fwd.y)));
    const roll = Math.asin(Math.max(-1, Math.min(1, right.y)));
    this.tilt.pitch = pitch; this.tilt.roll = roll;
    const rollRate = this._rollPrev == null ? 0 : (roll - this._rollPrev) / dt;
    this._rollPrev = roll;
    const pitchRate = this._pitchPrev == null ? 0 : (pitch - this._pitchPrev) / dt;
    this._pitchPrev = pitch;
    if (!this.leveling || this.estop || this.sim.health?.th?.strutLock) return; // strutLock: a roller-screw is below the grease limit (health.js, MECH.lockC); the struts hold their stroke
    // Pitch hold. (1) Docking: autonomy refreshes pitchTrim (setPitchTrim); it lapses 1 s after the last refresh, so it cannot stick.
    // (2) Arm lift: the ACM hangs 3.4 m ahead of the centre on a rover whose wheelbase and pitch stiffness are small at K = 8.16, so a
    // passive rover pitched nose-down 3.5 deg under the weight and ate the 0.24 m breakout stroke (the ACM never left the soil). While an
    // arm holds a payload (before it is on the deck latch) the struts hold the body pitch from the moment the hooks engaged, like crane outriggers.
    const armHold = !!this.arm.payload && !this.arm.deckLatched;
    if (armHold && this._armPitch0 == null) this._armPitch0 = pitch; else if (!armHold) this._armPitch0 = null;
    const pitchTrim = this.sim.time - this._pitchTrimT < 1 ? this.pitchTrim : armHold ? this._armPitch0 : null;
    const Lavg = this.bogies.reduce((a, b) => a + b.L, 0) / this.bogies.length;
    const Ltarget = B.Lnom + this.rideOffset;
    // m/s, from _liftStep on the previous step. The strut is a spring and a damper in parallel, so at stroke speed v the strut trails the
    // actuator by (c / k) v; the lead term (c / k) x stroke acceleration cancels that lag, so the trim term has nothing to wind up on.
    const rideFF = (this.lift.rateNow || 0) + (S.c / S.k) * (this.lift.accNow || 0);
    // damping only while moving (full above 0.4 m/s): near standstill (docking) the seats must settle roll crisply
    const sp = this.body.linvel(), tdGate = Math.max(0, Math.min(1, (Math.hypot(sp.x, sp.z) - 0.1) / 0.3));
    for (const b of this.bogies) {
      // height of this corner relative to the plane through the centre
      const h = b.z * Math.sin(roll); // pitch is passive (rocker-bogie); only roll is trimmed (and the docking pitch trim below)
      // Docking pitch trim: while squaring a held module onto a port, autonomy gives a target body pitch (setPitchTrim) and the struts level
      // pitch to it exactly as they level roll (a first-order loop, ~2 s time constant). Otherwise pitchTarget is null and pitch stays passive.
      const hP = pitchTrim == null ? 0 : b.x * Math.sin(pitch - pitchTrim);
      const Ldes = b.L - (h + hP) * 0.85 + (Ltarget - Lavg);
      const err = Math.max(B.Lmin + 0.06, Math.min(B.Lmax - 0.06, Ldes)) - b.L;
      // roll-rate damping: driven by roll error alone, the seats pumped a loaded (CoM 6.8 m) roll into a
      // roll-over; the rate term (S.levelTd s) stops them chasing a roll that is already recovering (CHANGES.md §9)
      const hdot = b.z * Math.cos(roll) * rollRate * tdGate + (pitchTrim == null ? 0 : b.x * Math.cos(pitch) * pitchRate); // pitch damping is not speed-gated: the hold is used at standstill
      const rate = Math.max(-S.levelRate, Math.min(S.levelRate, 0.6 * (err - S.levelTd * 0.85 * hdot)));
      // Ride-height feedforward: the commanded stroke rate (the S-curve of _liftStep) goes straight to the actuators and the
      // rate-limited levelling term above only trims what is left (roll, sag). Without it the body followed the command through
      // that 0.30 m/s, 0.6 /s servo alone: a kneel-to-carry lift took 8.6 s of body motion whatever the command did, starting with
      // a step in speed, and the body trailed the command by up to 0.9 m on the way.
      b.level = Math.max(-S.levelRange, Math.min(S.levelRange, b.level + (rate + rideFF) * dt));
    }
  }

  _stability(Q, com, dt = ROVER_DT) {
    // Static tip-over margin (force-angle style, gravity only): for each edge of the wheel
    // support polygon, the angle the CoM must rotate about that edge before it passes over it.
    // a bogie counts as support if a wheel touched within the last 0.3 s (walking-beam rock-over
    // briefly unloads a corner without the vehicle actually pivoting off it)
    // Rollover margin uses every corner bogie: tipping about a diagonal only drops the vehicle onto
    // its 4th corner wheel (not a rollover). An unloaded corner uses its wheel's lowest point.
    // The tyre tips about its outer edge, not its centre line. The reported contact point sits on whichever
    // tyre edge the cylinder-vs-terrain manifold picked (it flips between the two), which made the
    // polygon wander by a full tyre width. Re-centre it on the wheel station and use both tyre edges.
    const pts = [];
    const Zb = V().set(0, 0, 1).applyQuaternion(Q);
    const t = this.body.translation();
    const halfW = ROVER.wheel.width / 2;
    const tp = new THREE.Vector3(t.x, t.y, t.z);
    for (const b of this.bogies) {
      let any = null;
      for (const w of b.wheels) if (w.contact) any = w.cp;
      if (!any) {
        const B = ROVER.bogie;
        any = V().set(b.x, B.hardpointY - b.L - B.wheelBelowPivot - ROVER.wheel.radius, b.z).applyQuaternion(Q).add(tp);
      }
      const centre = any.clone().addScaledVector(Zb, b.z - any.clone().sub(tp).dot(Zb));
      pts.push(centre.clone().addScaledVector(Zb, -halfW), centre.addScaledVector(Zb, halfW));
    }
    // Combined centre of mass: sprung body (Rapier CoM) + the six unsprung corners at their axles + the held cargo at
    // ITS centre of mass. (Was: the whole 8,000 kg at the sprung CoM, 2.25 m up, although 1,800 kg of it is wheels and
    // hubs at axle height 1.06 m; and the cargo at its body origin, although the 20-ft sled's CoM is 0.3 m aft of it.)
    const c = V().copy(com).multiplyScalar(ROVER.sprungMass);
    let mSum = ROVER.sprungMass;
    { const B = ROVER.bogie, mu = ROVER.unsprungMassPerBogie;
      for (const b of this.bogies) { c.add(V().set(b.x, B.hardpointY - b.L - B.wheelBelowPivot, b.z).applyQuaternion(Q).add(tp).multiplyScalar(mu)); mSum += mu; } }
    if (this.loaded) {
      const cc = this.lift.cargo.body.worldCom(), m2 = this.lift.cargo.T.mass;
      c.add(V().set(cc.x, cc.y, cc.z).multiplyScalar(m2)); mSum += m2;
    }
    for (const e of this.extraLoads) { c.add(V().set(e.x, e.y, e.z).multiplyScalar(e.m)); mSum += e.m; }
    c.divideScalar(mSum);
    this.comWorld = c.clone();
    // support polygon = convex hull of the wheel contacts (horizontal plane)
    const poly = convexHullXZ(pts.filter(Boolean));
    if (poly.length < 3) { this.tilt.margin = 0; this.tilt.poly = null; return; }
    let area = 0;
    for (let i = 0; i < poly.length; i++) { const a = poly[i], b = poly[(i + 1) % poly.length]; area += a.x * b.z - b.x * a.z; }
    const orient = Math.sign(area) || 1;
    let minAng = Infinity, crit = 0;
    for (let i = 0; i < poly.length; i++) {
      const a = poly[i], b = poly[(i + 1) % poly.length];
      let ex = b.x - a.x, ez = b.z - a.z; const el = Math.hypot(ex, ez) || 1; ex /= el; ez /= el;
      const rx = c.x - a.x, rz = c.z - a.z;
      const inward = (ex * rz - ez * rx) * orient;          // horizontal distance inside this edge
      const tpar = Math.max(0, Math.min(el, rx * ex + rz * ez));
      const edgeY = a.y + (b.y - a.y) * (tpar / el);
      const h = Math.max(0.1, c.y - edgeY);
      const ang = Math.atan2(inward, h);
      if (ang < minAng) { minAng = ang; crit = i; }
    }
    this.tilt.margin = minAng * 180 / Math.PI;
    this.tilt.poly = poly; this.tilt.crit = crit; // for the engineering overlay / stability display
    // filtered margin (tau ~0.8 s) for the speed governor; raw value for display/stats
    this.tilt.marginF = this.tilt.marginF == null ? this.tilt.margin : this.tilt.marginF + (this.tilt.margin - this.tilt.marginF) * Math.min(1, dt / 0.8);
    // ignore the settling transient after spawn/teleport (wheels not yet on the ground)
    if (this.sim.time - (this._spawnT || 0) > 3 && this.wheels.filter((w) => w.contact).length >= 6) this.stats.minMargin = Math.min(this.stats.minMargin, this.tilt.margin);
  }

  // ---- cradle hoist ------------------------------------------------------------
  findCargoUnder() {
    const p = this.pose();
    let best = null, bestD = Infinity;
    for (const c of this.sim.cargo) {
      if (c.state === 'delivered-locked') continue;
      const t = c.body.translation();
      const rel = V().set(t.x - p.x, t.y - p.y, t.z - p.z).applyQuaternion(p.q.clone().invert());
      const d = Math.hypot(rel.x, rel.z);
      if (d < bestD) { bestD = d; best = { c, rel }; }
    }
    return best;
  }

  // Ring-clamp capture window (module_carry.js CRADLE at 1:16.3): the V saddles catch +-0.41 m sideways
  // and +-0.06 rad of yaw; the 0.82 m clamp band must be within +-0.3 m axially; and the module must be
  // SEATED on the saddles (the rover has risen under it), not still on its stand.
  grappleCheck() {
    const f = this.findCargoUnder();
    if (!f) return { ok: false, why: 'no cargo over the saddles' };
    const { c, rel } = f;
    const p = this.pose();
    const r = c.body.rotation();
    const cq = new THREE.Quaternion(r.x, r.y, r.z, r.w);
    const cf = V().set(1, 0, 0).applyQuaternion(cq);
    let yawErr = Math.atan2(-cf.z, cf.x) - p.yaw;
    yawErr = Math.atan2(Math.sin(yawErr), Math.cos(yawErr));
    const T = c.T, half = T.adapterR || T.radius;
    const dxc = rel.x - (T.carryX || 0);
    const seatErr = rel.y - (ROVER.seatY + half);
    const res = { c, dx: dxc, dz: rel.z, yawErr, seatErr, ok: false, why: '' };
    // v1.9 belly carry: the 2 male pins must also enter the 2 female sockets, so the pad has to be inside the pin lead-in cone
    // (BELLY_CARRY.capture, from the CAD) sideways and in yaw. Along the axis the old limit stays: the pin cone allows only 0.081 m, but the
    // autonomy stops 0.10 m +- off axially (pickups fail at the CAD value), so axial capture is NOT modelled to the CAD number [OPEN].
    const BCc = BELLY_CARRY.capture, axLim = ks(0.3), latLim = Math.min(ks(0.41), BCc.lateral), yawLim = Math.min(0.06, BCc.yaw);
    if (Math.abs(dxc) > axLim) res.why = `pins ${dxc.toFixed(3)} m off the sockets (limit ${axLim.toFixed(3)} m)`;
    else if (Math.abs(rel.z) > latLim) res.why = `lateral offset ${rel.z.toFixed(3)} m > pin lead-in capture ${latLim.toFixed(3)} m`;
    else if (Math.abs(yawErr) > yawLim) res.why = `yaw error ${(yawErr * 180 / Math.PI).toFixed(1)} deg > ${(yawLim * 180 / Math.PI).toFixed(1)} deg (pin pair)`;
    else if (Math.abs(seatErr) > 0.2) res.why = seatErr > 0 ? 'module not seated: rise under it first' : 'module below the saddles';
    else res.ok = true;
    return res;
  }

  clampClose() {
    const L = this.lift;
    if (L.clamp !== 'open') return { ok: false, why: `ring clamps are ${L.clamp}` };
    const chk = this.grappleCheck();
    if (!chk.ok) { L.msg = 'CLAMP REFUSED: ' + chk.why; return chk; }
    L.pending = chk.c;
    L.clamp = 'closing';
    L.msg = `Ring jaws closing on ${chk.c.id}`;
    return { ok: true };
  }

  // supported = lugs resting on stand posts / receiving jacks, or hard-docked to a port
  cargoSupported() {
    const L = this.lift;
    if (!L.cargo) return true;
    if (L.cargo.dockJoint) return true;
    const { world } = this.sim;
    const t = L.cargo.body.translation(), r = L.cargo.body.rotation();
    const q = new THREE.Quaternion(r.x, r.y, r.z, r.w);
    const T = L.cargo.T;
    let ok = 0;
    for (const lx of T.lugXs) for (const sz of [-1, 1]) {
      const p = V().set(lx, 0, sz * T.lugZ).applyQuaternion(q).add(new THREE.Vector3(t.x, t.y, t.z));
      const ray = new this.RAPIER.Ray({ x: p.x, y: p.y, z: p.z }, { x: 0, y: -1, z: 0 });
      const hit = world.castRay(ray, 2.0, true, undefined, Q_TERRAIN);
      if (hit && hit.timeOfImpact < T.lugR + 0.15) ok++;
    }
    return ok >= 4;
  }

  clampOpen(force = false) {
    const L = this.lift;
    if (L.clamp === 'open' || L.clamp === 'opening') return { ok: true };
    if (L.cargo && !force && !this.cargoSupported()) { L.msg = 'RELEASE INHIBITED: cargo unsupported (set down on stands or docking jacks first)'; return { ok: false, why: L.msg }; }
    this._detach();
    L.clamp = 'opening';
    L.msg = 'Ring jaws opening (the saddles still carry the module until the rover kneels)';
    return { ok: true };
  }

  _attach(c) {
    const { RAPIER, world } = this.sim;
    const p = this.pose();
    const t = c.body.translation(), r = c.body.rotation();
    const qinv = p.q.clone().invert();
    const rel = V().set(t.x - p.x, t.y - p.y, t.z - p.z).applyQuaternion(qinv);
    const qrel = qinv.clone().multiply(new THREE.Quaternion(r.x, r.y, r.z, r.w));
    const jd = RAPIER.JointData.fixed({ x: rel.x, y: rel.y, z: rel.z }, { x: qrel.x, y: qrel.y, z: qrel.z, w: qrel.w }, { x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 0, w: 1 });
    const j = world.createImpulseJoint(jd, this.body, c.body, true);
    j.setContactsEnabled(false);
    for (const cc of c.colliders || [c.collider]) cc.setCollisionGroups(G_CARGO_HELD);
    this.lift.joint = j; this.lift.cargo = c; this.lift.base = rel.clone();
    c.state = 'held'; // ride set point is kept: the struts hold the module at carry height
  }

  _detach() {
    const L = this.lift;
    if (L.joint) { this.sim.world.removeImpulseJoint(L.joint, true); }
    if (L.cargo) { for (const cc of L.cargo.colliders || [L.cargo.collider]) cc.setCollisionGroups(G_CARGO); if (L.cargo.state === 'held') L.cargo.state = 'placed'; }
    L.joint = null; L.cargo = null; L.base = null;
  }

  // ring jaws + ride-height control (kneel / ride / carry). L.target is the ride set point (m),
  // L.pos the actual ride offset; the levelling struts follow it (rate-limited roller-screw actuators).
  _liftStep(dt, Q, pos) {
    const L = this.lift, LC = ROVER.lift;
    if (L.clamp === 'closing') {
      L.clampT = Math.min(1, L.clampT + dt / (LC.jawS * (L.clampSlow || 1))); // clampSlow 2 = backup winding
      if (L.clampT >= 1) {
        const chk = this.grappleCheck();
        if (chk.ok && chk.c === L.pending) { this._attach(L.pending); L.clamp = 'closed'; L.msg = `Ring clamps locked on ${L.pending.id} (worm drives self-locking, 0 W hold)`; }
        else { L.clamp = 'opening'; L.msg = 'CLAMP FAULT: module moved during closure, reopening'; }
        L.pending = null;
      }
    } else if (L.clamp === 'opening') {
      L.clampT = Math.max(0, L.clampT - dt / (LC.jawS * (L.clampSlow || 1)));
      if (L.clampT <= 0) { L.clamp = 'open'; L.msg = 'Ring jaws open'; }
    }
    if (this.estop) { this._rs = null; L.rateNow = 0; L.accNow = 0; return; } // actuators locked: ride held, the S-curve (if any) is dropped
    if (this.sim.health?.th?.strutLock) { // cold lockout (B): no ride-height motion until the strut heaters recover the grease
      this._rs = null; L.rateNow = 0; L.accNow = 0; L.target = this.rideOffset;
      if (!L.coldMsg) { L.msg = 'RIDE HELD: strut below grease limit (cold lockout)'; L.coldMsg = true; }
      return;
    }
    L.coldMsg = false;
    if (this.sim.health?.isStrutKneelInhibited?.() && L.target < this.rideOffset) {
      L.target = this.rideOffset;
      L.msg = 'KNEEL INHIBITED: roller-screw strut < 65% response';
    }
    L.target = Math.max(ROVER.ride.kneel, Math.min(ROVER.ride.max, L.target));
    const prev = this.rideOffset, SC = LC.sCurve;
    // Strokes longer than SC.trimBand follow a minimum-jerk S-curve (ease-in, ease-out) instead of a 0.5 m/s linear ramp that starts
    // and stops instantly. It is re-planned from the present position / speed / acceleration when the target moves by more than the
    // trim band (manual R / F keys), so it is always continuous. Small trims (the docking ride trim moves the target a few mm per
    // tick) keep the fast rate-limited path: a 0.5 s lag there would destabilise that loop.
    // Soft seat: an upward stroke that would run the saddles into a module resting overhead (pick-up) first stops SC.seatMargin under it,
    // then lifts from rest. One stroke at full speed met the module at ~0.65 m/s: a 12 lunar-g jolt that bounced it off the saddles.
    let rs = this._rs;
    if ((!rs || Math.abs(L.target - rs.goal) > SC.trimBand) && Math.abs(L.target - this.rideOffset) > SC.trimBand) {
      let xf = L.target, seat = false;
      if (xf > this.rideOffset && !this.loaded) {
        // grappleCheck reports the NEAREST module wherever it is: it is overhead only if the saddles are inside its plan outline.
        // seatErr: how far it still is above its seat (cradle sensors)
        const g = this.grappleCheck(), over = g.c && Math.abs(g.dx) < g.c.T.length / 2 && Math.abs(g.dz) < 0.5 * (g.c.T.adapterR || g.c.T.radius);
        if (over && g.seatErr > 2 * SC.seatMargin && xf - this.rideOffset > g.seatErr - SC.seatMargin) { xf = this.rideOffset + g.seatErr - SC.seatMargin; seat = true; }
      }
      const d = xf - this.rideOffset;
      // the rise to the seat moves the rover alone, so it may be brisker (SC.seatK) than a stroke that carries the module
      const T = Math.max(SC.tMin, 1.875 * Math.abs(d) / SC.vPeak, (seat ? SC.seatK : 1) * SC.tFull * Math.min(1, Math.abs(d) / SC.fullAt));
      rs = this._rs = { x0: this.rideOffset, v0: rs ? rs.v : 0, a0: rs ? rs.a : 0, xf, goal: L.target, T, t: 0, v: rs ? rs.v : 0, a: rs ? rs.a : 0 };
      const D1 = d - rs.v0 * T - rs.a0 * T * T / 2, V1 = -rs.v0 - rs.a0 * T, A1 = -rs.a0;
      rs.c3 = (10 * D1 - 4 * V1 * T + 0.5 * A1 * T * T) / T ** 3;
      rs.c4 = (-15 * D1 + 7 * V1 * T - A1 * T * T) / T ** 4;
      rs.c5 = (6 * D1 - 3 * V1 * T + 0.5 * A1 * T * T) / T ** 5;
    }
    if (rs) {
      rs.t += dt;
      if (rs.t >= rs.T) { this.rideOffset = rs.xf; rs.v = rs.a = 0; this._rs = null; }
      else {
        const t = rs.t;
        this.rideOffset = rs.x0 + rs.v0 * t + rs.a0 * t * t / 2 + rs.c3 * t ** 3 + rs.c4 * t ** 4 + rs.c5 * t ** 5;
        rs.v = rs.v0 + rs.a0 * t + 3 * rs.c3 * t * t + 4 * rs.c4 * t ** 3 + 5 * rs.c5 * t ** 4;
        rs.a = rs.a0 + 6 * rs.c3 * t + 12 * rs.c4 * t * t + 20 * rs.c5 * t ** 3;
      }
    } else this.rideOffset += Math.max(-LC.rate * dt, Math.min(LC.rate * dt, L.target - this.rideOffset));
    this.rideOffset = Math.max(ROVER.ride.kneel, Math.min(ROVER.ride.max, this.rideOffset));
    L.pos = this.rideOffset;
    L.rateNow = (this.rideOffset - prev) / dt;
    L.accNow = this._rs ? this._rs.a : 0;
  }

  // ---- power ---------------------------------------------------------------------
  _powerStep(dt, driveW, Q, pos) {
    const P = this.power, BAT = ROVER.battery, SOL = ROVER.solar;
    const sun = this.sim.sunDir;
    // mast tracks the sun azimuth
    const fwd = V().set(1, 0, 0).applyQuaternion(Q);
    const bodyYaw = Math.atan2(-fwd.z, fwd.x);
    const sunYaw = Math.atan2(-sun.z, sun.x);
    let want = sunYaw - bodyYaw; want = Math.atan2(Math.sin(want), Math.cos(want));
    let d = want - P.mastYaw; d = Math.atan2(Math.sin(d), Math.cos(d));
    if (!this.estop) P.mastYaw += Math.max(-0.09 * dt, Math.min(0.09 * dt, d));
    const nrm = V().set(Math.cos(P.mastYaw), 0, -Math.sin(P.mastYaw)).applyQuaternion(Q);
    this._shadowT -= dt;
    if (this._shadowT <= 0) {
      this._shadowT = 1.0;
      const deployed = this.sim.health?.array?.state === 'deployed';
      const { x: kx, z: kz } = KEEPALIVE.corner;
      const o = (deployed ? V().set(kx, KEEPALIVE.mastH, kz) : V().set(ks(-1.2), ks(5.4), ks(-2.75))).applyQuaternion(Q).add(pos).addScaledVector(sun, 0.5);
      const ray = new this.RAPIER.Ray({ x: o.x, y: o.y, z: o.z }, { x: sun.x, y: sun.y, z: sun.z });
      const hit = this.sim.world.castRay(ray, 3000, true, undefined, Q_SENSOR, undefined, this.body);
      P.sunlit = hit ? 0 : 1;
    }
    const cosI = Math.max(0, nrm.dot(sun));
    P.solarW = SOL.panels * SOL.panelArea * SOL.efficiency * MOON.solarConstant * cosI * P.sunlit * (sun.y > -0.01 ? 1 : 0);
    // heaters: thermostatic demand from the vault / battery thermal model (health.js); ROVER.heaterW only if absent
    const heaterW = this.sim.health ? this.sim.health.heaterW : ROVER.heaterW;
    let hotel = ROVER.avionicsW + (this.sim.sensors ? this.sim.sensors.lidarPowerW() : ROVER.lidarW) + ROVER.cameraW + ROVER.commsW + (this.lights ? 180 : 0);
    if (!this.powered) hotel = 60; // survival: one flight computer at minimum, beacon, BMS
    hotel += heaterW;
    hotel += this.sim.thermal ? this.sim.thermal.powerW : 0; // instrument heaters / TECs and stator heating (thermal.js)
    // include seated un-clamped cargo lifted on the saddles before clampClose locks it
    let cargoMass = this.lift.cargo ? this.lift.cargo.T.mass : 0;
    if (!cargoMass && (this.lift.rateNow || 0) > 0) {
      const u = this.findCargoUnder();
      if (u && Math.abs(u.rel.x - (u.c.T.carryX || 0)) < 0.8 && Math.abs(u.rel.z) < 0.6) {
        const half = u.c.T.adapterR || u.c.T.radius;
        if (u.rel.y <= ROVER.seatY + half + 0.12) cargoMass = u.c.T.mass;
      }
    }
    const lifting = (this.mass + cargoMass) * MOON.g * Math.max(0, this.lift.rateNow || 0) / ROVER.susp.eff; // roller-screw actuators (was an air pump, eta 0.25: suspension.js; CHANGES.md §17)
    const clampW = (this.lift.clamp === 'closing' || this.lift.clamp === 'opening') ? 450 : 0;
    // (a 48 W "steering actuator" load was booked here every step, left over from SPAN-40: AEGIS-V1 has fixed wheels
    // and no steering actuators, so it was a phantom drain, a fifth of the survival-night budget)
    P.driveW = driveW;
    P.armW = this.arm.powerW;     // arm servos on the rail + ARM.hotelW (arm.js)
    P.armWh = this.arm.energyWh;
    P.loadW = hotel + driveW + lifting + clampW + P.armW;
    // auxSolarW: emergency keep-alive array (health.js); capK: fraction of battery strings on line (health.js)
    if ((P.dockW || 0) > BAT.dockMaxW) P.dockW = BAT.dockMaxW; // realistic surface charger (config.js battery.dockMaxW)
    const gen = P.solarW + (P.auxSolarW || 0) + (P.dockW || 0);
    const capK = Math.max(0, P.capK ?? 1);
    const cap = BAT.capacityWh * capK;
    P.netW = gen - P.loadW;
    const dWh = P.netW * dt / 3600;
    if (cap <= 0) { P.wh = 0; P.soc = 0; }
    else { P.wh = Math.max(0, Math.min(cap, P.wh + dWh)); P.soc = P.wh / cap; }
    // consumption and generation are booked separately. (Was: the NET flow went to one counter or the other, so on the
    // dock at 60 kW the rover's own 2 kW load vanished from "energy used" and "generated" read 58 kW.) Regenerated
    // drive energy (negative loadW) counts as generation.
    P.energyUsedWh += Math.max(0, P.loadW) * dt / 3600;
    P.energyGenWh += (gen + Math.max(0, -P.loadW)) * dt / 3600;
    if (driveW < 0) P.regenWh += -driveW * dt / 3600;
    // internal resistance rises in the cold (THERMAL.coldRperK per K below coldRrefC) and scales inversely with healthy strings
    { const Tb = this.sim.health ? this.sim.health.th.Tb : THERMAL.coldRrefC;
      P.internalR = capK > 0 ? BAT.internalR / capK * (1 + THERMAL.coldRperK * Math.max(0, THERMAL.coldRrefC - Tb)) : Infinity; }
    P.voltage = capK > 0 ? BAT.nominalV * (0.9 + 0.15 * P.soc) - (P.loadW - gen) / BAT.nominalV * P.internalR : 0;
    if ((capK <= 0 || P.soc <= 0.005) && this.powered) { this.powered = false; this.sim.log('BATTERY DEPLETED - safe mode', 'err'); }
  }

  telemetry() {
    const p = this.pose();
    const v = this.body.linvel();
    const fwdSpeed = v.x * p.fwd.x + v.y * p.fwd.y + v.z * p.fwd.z;
    return {
      pose: p, speed: Math.hypot(v.x, v.y, v.z), fwdSpeed,
      roll: this.tilt.roll, pitch: this.tilt.pitch, margin: this.tilt.margin,
      wheels: this.wheels, bogies: this.bogies, power: this.power, lift: this.lift, arm: this.arm.telemetry(),
    };
  }

  // ---- transit warp (on rails) ----------------------------------------------------
  // Sim.warpStep moves the rover kinematically along the planned path on long autonomous cruise legs when the time
  // scale is >= 50x (the full physics cannot run that fast). The body sits on the least-squares terrain plane under
  // its six wheel stations, at the height above that plane it had when the warp began; held cargo moves rigidly with
  // it; drive power comes from the planning energy model (rolling resistance 0.09 + grade). railsEnd hands the
  // vehicle back to the physics at rest.
  _railsGround(x, z, yaw) {
    const c = Math.cos(yaw), s = Math.sin(yaw);
    let n = 0, sx = 0, sz = 0, sh = 0, sxx = 0, szz = 0, sxz = 0, sxh = 0, szh = 0;
    const pts = [];
    for (const b of this.bogies) {
      const dx = b.x * c + b.z * s, dz = -b.x * s + b.z * c;  // body (x fwd, z right) -> world offset
      const h = heightAt(this.sim.terrain, x + dx, z + dz);
      pts.push({ x: x + dx, y: h, z: z + dz });
      n++; sx += dx; sz += dz; sh += h; sxx += dx * dx; szz += dz * dz; sxz += dx * dz; sxh += dx * h; szh += dz * h;
    }
    // plane h = a + gx dx + gz dz (normal equations, 3x3)
    const mx = sx / n, mz = sz / n, mh = sh / n;
    const cxx = sxx / n - mx * mx, czz = szz / n - mz * mz, cxz = sxz / n - mx * mz, cxh = sxh / n - mx * mh, czh = szh / n - mz * mh;
    const det = cxx * czz - cxz * cxz || 1e-9;
    const gx = (cxh * czz - czh * cxz) / det, gz = (czh * cxx - cxh * cxz) / det;
    return { y: mh - gx * mx - gz * mz, gx, gz, pts };
  }
  railsBegin() {
    const t = this.body.translation(), r = this.body.rotation();
    const q = new THREE.Quaternion(r.x, r.y, r.z, r.w);
    const yaw = this.pose().yaw;
    this._rails = { dy: t.y - this._railsGround(t.x, t.z, yaw).y, cargo: null };
    if (this.loaded) {
      const c = this.lift.cargo, ct = c.body.translation(), cr = c.body.rotation(), qinv = q.clone().invert();
      this._rails.cargo = { rel: new THREE.Vector3(ct.x - t.x, ct.y - t.y, ct.z - t.z).applyQuaternion(qinv), q: qinv.multiply(new THREE.Quaternion(cr.x, cr.y, cr.z, cr.w)) };
    }
  }
  railsPlace(x, z, yaw, h, v) {
    if (!this._rails) this.railsBegin();
    const G = this._railsGround(x, z, yaw);
    const nrm = new THREE.Vector3(-G.gx, 1, -G.gz).normalize();
    const q = new THREE.Quaternion().setFromUnitVectors(UP, nrm).multiply(new THREE.Quaternion().setFromAxisAngle(UP, yaw));
    const pos = new THREE.Vector3(x, G.y + this._rails.dy, z);
    const fwd = new THREE.Vector3(1, 0, 0).applyQuaternion(q);
    this.body.setTranslation(pos, false); this.body.setRotation(q, false);
    this.body.setLinvel({ x: fwd.x * v, y: fwd.y * v, z: fwd.z * v }, false); this.body.setAngvel({ x: 0, y: 0, z: 0 }, false);
    const C = this._rails.cargo;
    if (C && this.lift.cargo) {
      const cb = this.lift.cargo.body, cp = C.rel.clone().applyQuaternion(q).add(pos), cq = q.clone().multiply(C.q);
      cb.setTranslation(cp, false); cb.setRotation(cq, false);
      cb.setLinvel({ x: fwd.x * v, y: fwd.y * v, z: fwd.z * v }, false); cb.setAngvel({ x: 0, y: 0, z: 0 }, false);
    }
    const mTot = this.totalMass;
    const om = v / ROVER.wheel.radius;
    for (let i = 0; i < this.bogies.length; i++) for (const w of this.bogies[i].wheels) {
      w.cp.set(G.pts[i].x, G.pts[i].y, G.pts[i].z); w.contact = true; w.load = mTot * MOON.g / this.wheels.length;
      w.omega = om; w.angle += om * h; w.slip = 0; w.airT = 0; w.groundY = G.pts[i].y; w.anchor = null;
    }
    // tilt (same definition as _leveling) and the tip-over margin
    const right = new THREE.Vector3(0, 0, 1).applyQuaternion(q);
    this.tilt.pitch = Math.asin(Math.max(-1, Math.min(1, fwd.y))); this.tilt.roll = Math.asin(Math.max(-1, Math.min(1, right.y)));
    const cl = ROVER.comLocal;
    this._stability(q, new THREE.Vector3(cl.x, cl.y, cl.z).applyQuaternion(q).add(pos), h);
    // drive power: rolling resistance + grade, through the motor efficiency (regen at 60 % downhill)
    const Fdrive = mTot * MOON.g * (0.09 * Math.sqrt(Math.max(0, 1 - fwd.y * fwd.y)) + fwd.y);
    const P = Fdrive * v;
    const driveW = P >= 0 ? P / ROVER.motor.efficiency : P * ROVER.motor.efficiency * 0.6;
    const nDrv = Math.max(1, this.wheels.filter((w) => w.driven && w.fault !== 'motor' && w.fault !== 'seized').length);
    for (const w of this.wheels) { const on = w.driven && w.fault !== 'motor' && w.fault !== 'seized'; w.torque = on ? Fdrive * ROVER.wheel.radius / nDrv : 0; w.power = on ? driveW / nDrv : 0; }
    this.lift.rateNow = 0;
    this._powerStep(h, driveW, q, pos);
    if (this._prevPos) this.odo.dist += Math.hypot(x - this._prevPos.x, z - this._prevPos.z);
    this._prevPos = { x, z };
  }
  railsEnd() {
    if (!this._rails) return;
    this._rails = null;
    this.body.setLinvel({ x: 0, y: 0, z: 0 }, true); this.body.setAngvel({ x: 0, y: 0, z: 0 }, true);
    if (this.lift.cargo) { this.lift.cargo.body.setLinvel({ x: 0, y: 0, z: 0 }, true); this.lift.cargo.body.setAngvel({ x: 0, y: 0, z: 0 }, true); }
    this._cmdF = { vx: 0, wz: 0 };
    for (const b of this.bogies) { b.Ldot = 0; b.hpVelPrev = null; for (const w of b.wheels) { w.omega = 0; w.integ = 0; w.deltaPrev = null; } }
    this._spawnT = this.sim.time; // ignore the settling transient in the min-margin statistic
  }

  teleport(x, z, yaw) {
    const gy = heightAt(this.sim.terrain, x, z);
    this._detach();
    this.body.setTranslation({ x, y: gy + ROVER.rideHeight + 0.3, z }, true);
    this.body.setRotation(yawQuat(yaw), true);
    this.body.setLinvel({ x: 0, y: 0, z: 0 }, true);
    this.body.setAngvel({ x: 0, y: 0, z: 0 }, true);
    for (const b of this.bogies) { b.L = ROVER.bogie.Lnom; b.Ldot = 0; b.hpVelPrev = null; for (const w of b.wheels) { w.omega = 0; w.integ = 0; w.groundY = null; w.anchor = null; w.deltaPrev = null; w.sink = 0; } }
    this._cmdF = { vx: 0, wz: 0 }; // a teleport while moving kept the rate-limited command and drove on from the new spot
    this.tilt.marginF = null;
    this._prevPos = null;
    this._spawnT = this.sim.time;
  }
}

function convexHullXZ(pts) {
  const P = pts.slice().sort((a, b) => a.x - b.x || a.z - b.z);
  if (P.length < 3) return P;
  const cr = (o, a, b) => (a.x - o.x) * (b.z - o.z) - (a.z - o.z) * (b.x - o.x);
  const lo = [], up = [];
  for (const p of P) { while (lo.length >= 2 && cr(lo[lo.length - 2], lo[lo.length - 1], p) <= 0) lo.pop(); lo.push(p); }
  for (let i = P.length - 1; i >= 0; i--) { const p = P[i]; while (up.length >= 2 && cr(up[up.length - 2], up[up.length - 1], p) <= 0) up.pop(); up.push(p); }
  up.pop(); lo.pop();
  return lo.concat(up);
}
