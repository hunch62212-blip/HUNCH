// Vehicle dynamics. The chassis is a Rapier rigid body; the six wheels, the rocker-bogie linkage, the soil and the
// hub drives are modelled here. Each tick: wheel contacts -> linkage solve -> drive substeps -> wheel forces on the
// chassis (applied at the contact points; the caller resets forces before and steps the world after).
import type { RigidBody } from '@dimforge/rapier3d-compat';
import { D, DRIVEN, G } from '../params/vehicle.ts';
import { ENV } from '../params/env.ts';
import { PH } from '../params/physics.ts';
import type { Ground } from './terrain.ts';
import { Linkage } from './linkage.ts';
import { WheelSoil } from './soil.ts';

export interface DriveCmd {
  /** wheel-rim speed setpoints of the left and right sides (m/s, + forward) */
  vL: number; vR: number;
  /** ramp rate for the setpoints (m/s^2) */
  accel: number;
  /** friction brakes on (park); motors off */
  brake: boolean;
  /** E-stop: setpoints ramp to zero at the brake cap, then the brakes hold */
  estop: boolean;
}

export const SUBSTEPS = PH.substeps;
const NW = 6, R = G.wheelR, BW = G.wheelW;
const TH = [-40, -20, 0, 20, 40].map((d) => (d * Math.PI) / 180);
const ST = TH.map(Math.sin), CT = TH.map(Math.cos);
const LAT = [-BW / 3, 0, BW / 3];
const FD = PH.normalFd; // m, finite-difference half step for the ground normal
const W0 = D.noLoadSpeed; // rad/s

export class RoverDyn {
  readonly link = new Linkage();
  readonly soil: WheelSoil[] = Array.from({ length: NW }, () => new WheelSoil());
  /** wheel spin (rad/s, + rolls forward), PI integrals, motor and brake torque (N m), spin angle (rad, render) */
  readonly omega = new Float64Array(NW); readonly integ = new Float64Array(NW);
  readonly torque = new Float64Array(NW); readonly brakeTq = new Float64Array(NW); readonly spin = new Float64Array(NW);
  /** per wheel: load (N), tangential forces averaged over the tick (N), slip, sinkage (m), on a rock */
  readonly W = new Float64Array(NW); readonly Fx = new Float64Array(NW); readonly Fy = new Float64Array(NW);
  readonly slip = new Float64Array(NW); readonly sink = new Float64Array(NW); readonly onRock = new Uint8Array(NW);
  /** world vectors per wheel (3 each): wheel centre, contact point, normal, rolling and lateral directions */
  readonly wc = new Float64Array(NW * 3); readonly cp = new Float64Array(NW * 3); readonly n = new Float64Array(NW * 3);
  readonly t = new Float64Array(NW * 3); readonly s = new Float64Array(NW * 3);
  readonly vx = new Float64Array(NW); readonly vy = new Float64Array(NW);
  vCmdL = 0; vCmdR = 0; holding = true; estopped = false;
  /** electrical power of the four hub drives (W, + draw from the pack), averaged over the last tick */
  elecW = 0;
  /** fault hooks: per wheel 0 normal, 1 declutched (free-rolls), 2 seized (drags at brake torque); torque derate */
  readonly wheelState = new Uint8Array(NW); readonly torqueScale = new Float64Array(NW).fill(1);
  /** motor and inverter heat per wheel (W), averaged over the last tick, for the thermal model */
  readonly heatW = new Float64Array(NW);
  /** traction control: share of the hub torque limit each wheel may use (1 = full), cut while the wheel slips */
  readonly tcs = new Float64Array(NW).fill(1);
  /** body axes in world (x forward, y up, z right) and the speed along x, refreshed each tick */
  readonly ax = new Float64Array(9); speed = 0;
  private kNom = 1e5;
  private readonly sf = new Float64Array(NW);
  private readonly rocks = new Float64Array(64);
  private readonly f = { x: 0, y: 0, z: 0 };
  private readonly pt = { x: 0, y: 0, z: 0 };

  readonly ground: Ground;

  constructor(ground: Ground, mass: number) { this.ground = ground; this.setMass(mass); }

  /** Stiffness used for wheels that start a tick out of contact: the soil + tyre stiffness at the static load. */
  setMass(mass: number): void {
    const w = (mass * ENV.g) / NW, s = new WheelSoil();
    let lo = 0, hi = 0.5;
    for (let i = 0; i < 40; i++) { const m = (lo + hi) / 2; s.load(m, 0, 1, false); if (s.W < w) lo = m; else hi = m; }
    s.load(lo, 0, 1, false);
    this.kNom = s.kEff;
  }

  /** Deepest contact of wheel i (centre c, axle a, forward f, up u); writes n and cp; returns the penetration. */
  private contact(i: number, cx: number, cy: number, cz: number): number {
    const g = this.ground, A = this.ax;
    const fx = A[0]!, fy = A[1]!, fz = A[2]!, ux = A[3]!, uy = A[4]!, uz = A[5]!, axx = A[6]!, axy = A[7]!, axz = A[8]!;
    let best = -Infinity, gx = 0, gy = 0, gz = 0;
    for (let k = 0; k < TH.length; k++) {
      const st = ST[k]!, ct = CT[k]!;
      for (let j = 0; j < 3; j++) {
        const e = LAT[j]!;
        const px = cx + R * (st * fx - ct * ux) + e * axx, py = cy + R * (st * fy - ct * uy) + e * axy, pz = cz + R * (st * fz - ct * uz) + e * axz;
        const h = g.heightAt(px, pz), dep = h - py;
        if (dep > best) { best = dep; gx = px; gy = h; gz = pz; }
      }
    }
    const hx = (g.heightAt(gx + FD, gz) - g.heightAt(gx - FD, gz)) / (2 * FD);
    const hz = (g.heightAt(gx, gz + FD) - g.heightAt(gx, gz - FD)) / (2 * FD);
    let nx = -hx, ny = 1, nz = -hz;
    const nl = 1 / Math.sqrt(nx * nx + ny * ny + nz * nz); nx *= nl; ny *= nl; nz *= nl;
    const na = nx * axx + ny * axy + nz * axz;
    const hc = nx * (cx - gx) + ny * (cy - gy) + nz * (cz - gz);
    let d = R * Math.sqrt(Math.max(0, 1 - na * na)) + 0.5 * BW * Math.abs(na) - hc;
    let px = cx - nx * hc, py = cy - ny * hc, pz = cz - nz * hc, rock = 0;
    const nr = g.rocksNear(cx, cz, R + BW, this.rocks);
    for (let k = 0; k < nr; k++) {
      const vx = this.rocks[4 * k]! - cx, vy = this.rocks[4 * k + 1]! - cy, vz = this.rocks[4 * k + 2]! - cz, rr = this.rocks[4 * k + 3]!;
      const e = vx * axx + vy * axy + vz * axz, ae = Math.abs(e) - BW / 2;
      if (ae >= rr) continue;
      const reff = ae > 0 ? Math.sqrt(rr * rr - ae * ae) : rr;
      const qx = vx - e * axx, qy = vy - e * axy, qz = vz - e * axz, dq = Math.sqrt(qx * qx + qy * qy + qz * qz);
      if (dq < 1e-6) continue;
      const pen = R + reff - dq;
      if (pen > d) {
        d = pen; rock = 1;
        nx = -qx / dq; ny = -qy / dq; nz = -qz / dq;
        px = cx + (qx / dq) * R; py = cy + (qy / dq) * R; pz = cz + (qz / dq) * R;
      }
    }
    const o = 3 * i;
    this.n[o] = nx; this.n[o + 1] = ny; this.n[o + 2] = nz;
    this.cp[o] = px; this.cp[o + 1] = py; this.cp[o + 2] = pz;
    this.onRock[i] = rock;
    return d;
  }

  /** One tick of the wheel-ground system; adds the wheel forces to the (already reset) chassis body. */
  step(body: RigidBody, cmd: DriveCmd, dt: number): void {
    const p = body.translation(), q = body.rotation(), v = body.linvel(), w = body.angvel(), com = body.worldCom();
    const A = this.ax;
    // body axes in world from the quaternion
    const qx = q.x, qy = q.y, qz = q.z, qw = q.w;
    A[0] = 1 - 2 * (qy * qy + qz * qz); A[1] = 2 * (qx * qy + qz * qw); A[2] = 2 * (qx * qz - qy * qw);
    A[3] = 2 * (qx * qy - qz * qw); A[4] = 1 - 2 * (qx * qx + qz * qz); A[5] = 2 * (qy * qz + qx * qw);
    A[6] = 2 * (qx * qz + qy * qw); A[7] = 2 * (qy * qz - qx * qw); A[8] = 1 - 2 * (qx * qx + qy * qy);
    const fx = A[0]!, fy = A[1]!, fz = A[2]!, ux = A[3]!, uy = A[4]!, uz = A[5]!, rx = A[6]!, ry = A[7]!, rz = A[8]!;
    this.speed = v.x * fx + v.y * fy + v.z * fz;
    const L = this.link;
    L.linearise();
    for (let i = 0; i < NW; i++) {
      const zb = i & 1 ? G.halfTrack : -G.halfTrack, bx = L.pos[2 * i]!, by = L.pos[2 * i + 1]!, o = 3 * i;
      const cx = p.x + fx * bx + ux * by + rx * zb, cy = p.y + fy * bx + uy * by + ry * zb, cz = p.z + fz * bx + uz * by + rz * zb;
      this.wc[o] = cx; this.wc[o + 1] = cy; this.wc[o + 2] = cz;
      const d0 = this.contact(i, cx, cy, cz);
      const nx = this.n[o]!, ny = this.n[o + 1]!, nz = this.n[o + 2]!;
      L.nx[i] = nx * fx + ny * fy + nz * fz; L.ny[i] = nx * ux + ny * uy + nz * uz;
      const ox = this.cp[o]! - cx, oy = this.cp[o + 1]! - cy, oz = this.cp[o + 2]! - cz;
      L.cpx[i] = ox * fx + oy * fy + oz * fz; L.cpy[i] = ox * ux + oy * uy + oz * uz;
      L.d0[i] = d0;
      const sf = this.ground.soilFactor(this.cp[o]!, this.cp[o + 2]!);
      this.sf[i] = sf;
      const sw = this.soil[i]!;
      if (d0 > 0) { sw.load(d0, 0, sf, this.onRock[i] === 1); L.w0[i] = sw.W; L.k[i] = sw.kEff; } else { L.w0[i] = 0; L.k[i] = this.onRock[i] ? D.tyreK : this.kNom; }
      const wp = this.W[i]!;
      if (wp > 1) {
        const tx = this.Fx[i]! * this.t[o]! + this.Fy[i]! * this.s[o]!, ty = this.Fx[i]! * this.t[o + 1]! + this.Fy[i]! * this.s[o + 1]!, tz = this.Fx[i]! * this.t[o + 2]! + this.Fy[i]! * this.s[o + 2]!;
        L.mux[i] = Math.max(-1.5, Math.min(1.5, (tx * fx + ty * fy + tz * fz) / wp));
        L.muy[i] = Math.max(-1.5, Math.min(1.5, (tx * ux + ty * uy + tz * uz) / wp));
      } else { L.mux[i] = 0; L.muy[i] = 0; }
    }
    L.solve(dt);
    for (let i = 0; i < NW; i++) {
      const o = 3 * i, d = L.d[i]!;
      let ddot = (d - L.dPrev[i]!) / dt;
      ddot = ddot > PH.dampRateMax ? PH.dampRateMax : ddot < -PH.dampRateMax ? -PH.dampRateMax : ddot;
      L.dPrev[i] = d;
      const dxb = L.pos[2 * i]! - L.c0[2 * i]!, dyb = L.pos[2 * i + 1]! - L.c0[2 * i + 1]!;
      const sx = fx * dxb + ux * dyb, sy = fy * dxb + uy * dyb, sz = fz * dxb + uz * dyb;
      this.wc[o] = this.wc[o]! + sx; this.wc[o + 1] = this.wc[o + 1]! + sy; this.wc[o + 2] = this.wc[o + 2]! + sz;
      const cx = this.cp[o]! + sx, cy = this.cp[o + 1]! + sy, cz = this.cp[o + 2]! + sz;
      this.cp[o] = cx; this.cp[o + 1] = cy; this.cp[o + 2] = cz;
      const sw = this.soil[i]!;
      sw.load(d, ddot, this.sf[i]!, this.onRock[i] === 1);
      this.W[i] = sw.W; this.sink[i] = sw.z;
      const nx = this.n[o]!, ny = this.n[o + 1]!, nz = this.n[o + 2]!;
      const fn = fx * nx + fy * ny + fz * nz;
      let tx = fx - nx * fn, ty = fy - ny * fn, tz = fz - nz * fn;
      const tl = Math.sqrt(tx * tx + ty * ty + tz * tz) || 1; tx /= tl; ty /= tl; tz /= tl;
      this.t[o] = tx; this.t[o + 1] = ty; this.t[o + 2] = tz;
      const lx = ny * tz - nz * ty, ly = nz * tx - nx * tz, lz = nx * ty - ny * tx; // n x t: left
      this.s[o] = lx; this.s[o + 1] = ly; this.s[o + 2] = lz;
      const rxp = cx - com.x, ryp = cy - com.y, rzp = cz - com.z;
      const vcx = v.x + w.y * rzp - w.z * ryp, vcy = v.y + w.z * rxp - w.x * rzp, vcz = v.z + w.x * ryp - w.y * rxp;
      this.vx[i] = vcx * tx + vcy * ty + vcz * tz;
      this.vy[i] = vcx * lx + vcy * ly + vcz * lz;
    }
    this.drive(cmd, dt);
    const f = this.f, pt = this.pt;
    for (let i = 0; i < NW; i++) {
      const o = 3 * i, Wn = this.W[i]!, Fx = this.Fx[i]!, Fy = this.Fy[i]!;
      if (Wn <= 0 && Fx === 0 && Fy === 0) continue;
      f.x = Wn * this.n[o]! + Fx * this.t[o]! + Fy * this.s[o]!;
      f.y = Wn * this.n[o + 1]! + Fx * this.t[o + 1]! + Fy * this.s[o + 1]!;
      f.z = Wn * this.n[o + 2]! + Fx * this.t[o + 2]! + Fy * this.s[o + 2]!;
      pt.x = this.cp[o]!; pt.y = this.cp[o + 1]!; pt.z = this.cp[o + 2]!;
      body.addForceAtPoint(f, pt, true);
    }
  }

  /** Hub drives, brakes and idlers over SUBSTEPS substeps; fills Fx, Fy (tick averages), omega, torque, elecW. */
  private drive(cmd: DriveCmd, dt: number): void {
    // hard caps: the setpoint ramp never exceeds accelCap (E-stop excepted) and no wheel setpoint exceeds speedCap
    const acc = (cmd.estop ? D.brakeCap : Math.max(0.01, Math.min(D.accelCap, cmd.accel))) * dt;
    const vc = D.speedCap;
    const tL = cmd.estop || cmd.brake ? 0 : Math.max(-vc, Math.min(vc, cmd.vL)), tR = cmd.estop || cmd.brake ? 0 : Math.max(-vc, Math.min(vc, cmd.vR));
    this.vCmdL += Math.max(-acc, Math.min(acc, tL - this.vCmdL));
    this.vCmdR += Math.max(-acc, Math.min(acc, tR - this.vCmdR));
    if (cmd.brake) { this.vCmdL = 0; this.vCmdR = 0; }
    this.estopped = cmd.estop;
    // Brake hold latches: it engages on a brake command, or once the setpoints are zero and the rover is slow
    // (an E-stop ramps to zero first), and releases only when a speed is commanded again.
    const zero = Math.abs(this.vCmdL) < 1e-3 && Math.abs(this.vCmdR) < 1e-3;
    if (cmd.brake) this.holding = true;
    else if (!zero) this.holding = false;
    else if (!this.holding && (cmd.estop || Math.abs(this.speed) < PH.holdSpeed)) this.holding = true;
    const h = dt / SUBSTEPS, Iw = D.wheelInertia, kp = D.kp, ki = D.ki;
    let energy = 0;
    this.Fx.fill(0); this.Fy.fill(0); this.slip.fill(0); this.heatW.fill(0);
    for (let ss = 0; ss < SUBSTEPS; ss++) {
      // ground-speed reference per side: the free-rolling middle wheel (its rim speed is the ground speed, as on a real
      // rover with hub encoders); a lifted or faulted idler hands over to the other side's, both lost = no reference
      const okL = this.W[2]! > 50 && this.wheelState[2] === 0, okR = this.W[3]! > 50 && this.wheelState[3] === 0;
      const gL = okL ? this.omega[2]! * R : okR ? this.omega[3]! * R : NaN;
      const gR = okR ? this.omega[3]! * R : okL ? this.omega[2]! * R : NaN;
      for (let i = 0; i < NW; i++) {
        const sw = this.soil[i]!;
        let om = this.omega[i]!;
        sw.shear(this.vx[i]!, this.vy[i]!, om * R, h);
        this.Fx[i] = this.Fx[i]! + sw.Fx / SUBSTEPS; this.Fy[i] = this.Fy[i]! + sw.Fy / SUBSTEPS;
        this.slip[i] = this.slip[i]! + sw.slip / SUBSTEPS;
        const HR = sw.H * R;
        const ws = this.wheelState[i]!;
        if (ws === 2) {
          // seized wheel end: locked, it drags through the soil
          let tb = -(Iw * om) / h + HR;
          tb = Math.max(-D.brakeTorque, Math.min(D.brakeTorque, tb));
          om += (h * (tb - HR)) / Iw;
          this.torque[i] = 0; this.brakeTq[i] = tb; this.integ[i] = 0;
        } else if (DRIVEN[i] && ws === 0) {
          let tau = 0, tb = 0;
          if (this.holding) {
            tb = -(Iw * om) / h + HR;
            tb = Math.max(-D.brakeTorque, Math.min(D.brakeTorque, tb));
            om += (h * (tb - HR)) / Iw;
            this.integ[i] = 0;
          } else {
            let wc = (i & 1 ? this.vCmdR : this.vCmdL) / R;
            // slip limiter (anti-spin, works down to a standstill): the rim may outrun the ground by slipTarget plus a
            // small allowance. Without it a steep or soft climb spins the wheels to the setpoint, slip sinkage digs
            // them in and the rover stalls at a crawl where the torque-cut traction control below never engages.
            const g = i & 1 ? gR : gL;
            if (g === g) {
              const cap = (Math.abs(g) * (1 + D.slipTarget) + D.slipV0) / R;
              if (wc > 0 && g > -D.slipV0 && wc > cap) wc = cap; else if (wc < 0 && g < D.slipV0 && wc < -cap) wc = -cap;
            }
            let wn = (Iw * om + h * (kp * wc + ki * (this.integ[i]! + wc * h) - HR)) / (Iw + h * (kp + ki * h));
            const e = wc - wn;
            tau = kp * e + ki * (this.integ[i]! + e * h);
            const motoring = tau * om >= 0;
            const env = motoring ? D.peakTorque * Math.min(1, Math.max(0, (W0 - Math.abs(om)) / (0.5 * W0))) : D.peakTorque;
            const trac = this.W[i]! > 1 ? D.tractionMargin * D.tractionMu * this.W[i]! * R : 60;
            // traction control: cut this wheel's torque limit while it slips (drive spin or brake skid), restore it
            // once it grips again. Only once the rover is really moving and the rim slides fast over the ground: at a
            // crawl the slip ratio is ill-defined (tiny denominator) and cutting torque there stalls the start.
            const moving = Math.abs(this.vx[i]!) > D.tcsMinSpeed && Math.abs(om * R - this.vx[i]!) > 0.1;
            const ex = Math.abs(sw.slip) - D.tcsSlip;
            let tc = this.tcs[i]!;
            if (moving && ex > 0 && this.W[i]! > 1) tc -= h * D.tcsCut * ex; else tc += h * D.tcsRecover;
            tc = tc < D.tcsFloor ? D.tcsFloor : tc > 1 ? 1 : tc;
            this.tcs[i] = tc;
            const lim = Math.min(env, trac) * this.torqueScale[i]! * tc;
            if (tau > lim || tau < -lim) { tau = tau > 0 ? lim : -lim; wn = om + (h * (tau - HR)) / Iw; } else this.integ[i] = this.integ[i]! + e * h;
            om = wn;
            const pm = tau * om;
            const cu = D.copperK * tau * tau;
            energy += (pm >= 0 ? pm / D.efficiency : pm * D.regenEff) * h + cu * h;
            this.heatW[i] = this.heatW[i]! + ((pm >= 0 ? pm * (1 / D.efficiency - 1) : -pm * (1 - D.regenEff)) + cu) / SUBSTEPS;
          }
          this.torque[i] = tau; this.brakeTq[i] = tb;
        } else {
          if (DRIVEN[i]) { this.torque[i] = 0; this.brakeTq[i] = 0; this.integ[i] = 0; }
          const drag = D.idlerDrag * Math.tanh(om / 0.05) + D.idlerViscous * om;
          om += (h * (-HR - drag)) / Iw;
        }
        this.omega[i] = om;
      }
    }
    for (let i = 0; i < NW; i++) this.spin[i] = (this.spin[i]! + this.omega[i]! * dt) % (2 * Math.PI);
    this.elecW = energy / dt;
  }

  snapshot(): number[] {
    const out = [this.vCmdL, this.vCmdR, this.holding ? 1 : 0, ...this.link.snapshot()];
    for (let i = 0; i < NW; i++) out.push(this.omega[i]!, this.integ[i]!, this.spin[i]!, this.W[i]!, this.Fx[i]!, this.Fy[i]!, ...this.soil[i]!.snapshot());
    for (let i = 0; i < NW * 3; i++) out.push(this.t[i]!, this.s[i]!);
    for (let i = 0; i < NW; i++) out.push(this.wheelState[i]!, this.torqueScale[i]!);
    // last-tick outputs the systems read before the next physics step (power, thermal, sensors)
    out.push(this.elecW, +this.estopped, this.speed);
    for (const a of this.outputs()) for (let i = 0; i < a.length; i++) out.push(a[i]!);
    return out;
  }

  restore(s: readonly number[]): void {
    this.vCmdL = s[0]!; this.vCmdR = s[1]!; this.holding = s[2] === 1;
    this.link.restore(s.slice(3, 12));
    let k = 12;
    for (let i = 0; i < NW; i++) {
      this.omega[i] = s[k++]!; this.integ[i] = s[k++]!; this.spin[i] = s[k++]!; this.W[i] = s[k++]!; this.Fx[i] = s[k++]!; this.Fy[i] = s[k++]!;
      this.soil[i]!.restore([s[k++]!, s[k++]!]);
    }
    for (let i = 0; i < NW * 3; i++) { this.t[i] = s[k++]!; this.s[i] = s[k++]!; }
    for (let i = 0; i < NW; i++) { this.wheelState[i] = s[k++]!; this.torqueScale[i] = s[k++]!; }
    this.elecW = s[k++]!; this.estopped = s[k++] === 1; this.speed = s[k++]!;
    for (const a of this.outputs()) for (let i = 0; i < a.length; i++) a[i] = s[k++]!;
  }

  private outputs(): (Float64Array | Uint8Array)[] {
    return [this.tcs, this.torque, this.brakeTq, this.slip, this.sink, this.onRock, this.vx, this.vy, this.heatW, this.ax, this.wc, this.cp, this.n];
  }
}
