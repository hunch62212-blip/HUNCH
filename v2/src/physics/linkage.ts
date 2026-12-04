// Rocker-bogie linkage on both sides with the differential between the rockers (rho_L = +rho, rho_R = -rho).
// The links are massless and quasi-static: each tick the three joint angles (rho, betaL, betaR) are solved by
// Newton so the ground forces, linearised about the start-of-tick pose, are in moment balance about the joints.
// Body frame: x forward, y up, z right; left side is z < 0. Wheel order FL FR ML MR RL RR (left = even index).
import { PH } from '../params/physics.ts';
import { D, G } from '../params/vehicle.ts';

const PRX = G.rockerPivotX, PRY = G.rockerPivotY, PBX = G.bogiePivotX, PBY = G.bogiePivotY;
const FX = G.xFront - PRX, FY = G.wheelR - PRY; // front wheel from the rocker pivot
const BX = PBX - PRX, BY = PBY - PRY; // bogie pivot from the rocker pivot
const MX = G.xMid - PBX, MY = G.wheelR - PBY; // mid wheel from the bogie pivot
const RX = G.xRear - PBX, RY = G.wheelR - PBY; // rear wheel from the bogie pivot
const LIM_K = PH.jointStopK; // N m/rad, joint end-stop stiffness
const C_TYRE = D.tyreC; // N s/m, radial damping in the linearised load
const VMAX = PH.dampRateMax; // m/s, clamp on the penetration rate used for damping

function stop(x: number, lim: number): number {
  return x > lim ? LIM_K * (x - lim) : x < -lim ? LIM_K * (x + lim) : 0;
}

/** Wheel centres (x, y per wheel, body frame) and bogie pivots (x, y per side) for joint angles. */
export function linkPose(rho: number, bL: number, bR: number, pos: Float64Array, piv: Float64Array): void {
  for (let s = 0; s < 2; s++) {
    const a = s === 0 ? rho : -rho, b = a + (s === 0 ? bL : bR);
    const ca = Math.cos(a), sa = Math.sin(a), cb = Math.cos(b), sb = Math.sin(b);
    const px = PRX + BX * ca - BY * sa, py = PRY + BX * sa + BY * ca;
    piv[2 * s] = px; piv[2 * s + 1] = py;
    pos[2 * s] = PRX + FX * ca - FY * sa; pos[2 * s + 1] = PRY + FX * sa + FY * ca;
    pos[2 * (2 + s)] = px + MX * cb - MY * sb; pos[2 * (2 + s) + 1] = py + MX * sb + MY * cb;
    pos[2 * (4 + s)] = px + RX * cb - RY * sb; pos[2 * (4 + s) + 1] = py + RX * sb + RY * cb;
  }
}

export class Linkage {
  rho = 0; bL = 0; bR = 0;
  /** wheel centres and bogie pivots at the current angles (body x, y) */
  readonly pos = new Float64Array(12);
  readonly piv = new Float64Array(4);
  // Linearised contacts, filled by the vehicle before solve(); all in the body x-y plane.
  readonly nx = new Float64Array(6); readonly ny = new Float64Array(6); // contact normal
  readonly d0 = new Float64Array(6); // penetration at the linearisation pose (m)
  readonly w0 = new Float64Array(6); // spring load at d0 (N)
  readonly k = new Float64Array(6); // dW/dd (N/m)
  readonly dPrev = new Float64Array(6); // penetration at the end of the previous tick
  readonly mux = new Float64Array(6); readonly muy = new Float64Array(6); // tangential force / load
  readonly cpx = new Float64Array(6); readonly cpy = new Float64Array(6); // contact point - wheel centre
  readonly c0 = new Float64Array(12);
  /** loads and penetrations at the solved pose */
  readonly W = new Float64Array(6); readonly d = new Float64Array(6);
  iterations = 0; residual = 0;
  private readonly tp = new Float64Array(12); private readonly tv = new Float64Array(4);
  private readonly r = new Float64Array(3); private readonly rj = new Float64Array(3);
  private readonly J = new Float64Array(9);

  constructor() { linkPose(0, 0, 0, this.pos, this.piv); }

  /** Marks the current pose as the linearisation point. */
  linearise(): void { this.c0.set(this.pos); }

  private eval(rho: number, bL: number, bR: number, dt: number, out: Float64Array): void {
    const tp = this.tp, tv = this.tv;
    linkPose(rho, bL, bR, tp, tv);
    let TL = 0, TR = 0, ML = 0, MR = 0;
    for (let i = 0; i < 6; i++) {
      const dx = tp[2 * i]! - this.c0[2 * i]!, dy = tp[2 * i + 1]! - this.c0[2 * i + 1]!;
      const nx = this.nx[i]!, ny = this.ny[i]!;
      const d = this.d0[i]! - (nx * dx + ny * dy);
      let w = this.d0[i]! > 0 ? this.w0[i]! + this.k[i]! * (d - this.d0[i]!) : this.k[i]! * d;
      if (w <= 0) w = 0;
      else {
        let v = (d - this.dPrev[i]!) / dt;
        v = v > VMAX ? VMAX : v < -VMAX ? -VMAX : v;
        w = Math.max(0, w + C_TYRE * v);
      }
      this.W[i] = w; this.d[i] = d;
      const fx = w * (nx + this.mux[i]!), fy = w * (ny + this.muy[i]!);
      const px = tp[2 * i]! + this.cpx[i]!, py = tp[2 * i + 1]! + this.cpy[i]!;
      const s = i & 1;
      const t = (px - PRX) * fy - (py - PRY) * fx;
      if (s === 0) TL += t; else TR += t;
      if (i >= 2) {
        const m = (px - tv[2 * s]!) * fy - (py - tv[2 * s + 1]!) * fx;
        if (s === 0) ML += m; else MR += m;
      }
    }
    out[0] = TL - TR - G.jointRegK * rho - stop(rho, G.rockerLimit);
    out[1] = ML - G.jointRegK * bL - stop(bL, G.bogieLimit);
    out[2] = MR - G.jointRegK * bR - stop(bR, G.bogieLimit);
  }

  /** Newton solve for the joint angles; leaves loads in W and penetrations in d. */
  solve(dt: number, maxIter = PH.linkIter): void {
    const r = this.r, rj = this.rj, J = this.J, h = 1e-5;
    let x0 = this.rho, x1 = this.bL, x2 = this.bR, it = 0;
    for (; it < maxIter; it++) {
      this.eval(x0, x1, x2, dt, r);
      if (Math.abs(r[0]!) + Math.abs(r[1]!) + Math.abs(r[2]!) < 1) break;
      this.eval(x0 + h, x1, x2, dt, rj); J[0] = (rj[0]! - r[0]!) / h; J[3] = (rj[1]! - r[1]!) / h; J[6] = (rj[2]! - r[2]!) / h;
      this.eval(x0, x1 + h, x2, dt, rj); J[1] = (rj[0]! - r[0]!) / h; J[4] = (rj[1]! - r[1]!) / h; J[7] = (rj[2]! - r[2]!) / h;
      this.eval(x0, x1, x2 + h, dt, rj); J[2] = (rj[0]! - r[0]!) / h; J[5] = (rj[1]! - r[1]!) / h; J[8] = (rj[2]! - r[2]!) / h;
      const a = J[0]!, b = J[1]!, c = J[2]!, d = J[3]!, e = J[4]!, f = J[5]!, g = J[6]!, k = J[7]!, l = J[8]!;
      const A = e * l - f * k, B = f * g - d * l, C = d * k - e * g;
      const det = a * A + b * B + c * C;
      if (!(Math.abs(det) > 1e-9)) break;
      const r0 = -r[0]!, r1 = -r[1]!, r2 = -r[2]!;
      let dx0 = (r0 * A + b * (f * r2 - r1 * l) + c * (r1 * k - e * r2)) / det;
      let dx1 = (a * (r1 * l - f * r2) + r0 * B + c * (d * r2 - r1 * g)) / det;
      let dx2 = (a * (e * r2 - r1 * k) + b * (r1 * g - d * r2) + r0 * C) / det;
      const m = Math.max(Math.abs(dx0), Math.abs(dx1), Math.abs(dx2));
      if (m > 0.05) { const s = 0.05 / m; dx0 *= s; dx1 *= s; dx2 *= s; }
      x0 += dx0; x1 += dx1; x2 += dx2;
    }
    this.eval(x0, x1, x2, dt, r);
    this.iterations = it;
    this.residual = Math.abs(r[0]!) + Math.abs(r[1]!) + Math.abs(r[2]!);
    this.rho = x0; this.bL = x1; this.bR = x2;
    linkPose(x0, x1, x2, this.pos, this.piv);
  }

  snapshot(): number[] { return [this.rho, this.bL, this.bR, ...this.dPrev]; }
  restore(s: readonly number[]): void {
    this.rho = s[0]!; this.bL = s[1]!; this.bR = s[2]!;
    for (let i = 0; i < 6; i++) this.dPrev[i] = s[3 + i]!;
    linkPose(this.rho, this.bL, this.bR, this.pos, this.piv);
  }
}
