// Wheel-soil contact for one wheel: Bekker sinkage in series with the hoop tyre, compaction rolling resistance,
// Janosi-Hanamoto shear with transient shear-displacement states (longitudinal and lateral), friction ellipse.
// Rock contacts use the tyre spring and Coulomb friction with the same shear-state machinery.
import { SOIL } from '../params/env.ts';
import { PH } from '../params/physics.ts';
import { D, G } from '../params/vehicle.ts';

const B = G.wheelW;
const DIA = 2 * G.wheelR;
const EXP = 2 / (2 * SOIL.n + 1); // z = (W / a)^EXP
const ROCK_K = PH.rockShearK; // tyre-on-rock shear compliance
const ROCK_RR = PH.rockRollRes; // rolling resistance / load on rock

/** a in W = a z^((2n+1)/2) for the rigid-wheel Bekker solution. */
export function bekkerA(soilFactor = 1): number {
  return ((3 - SOIL.n) * (SOIL.kc + B * SOIL.kphi) * soilFactor * Math.sqrt(DIA)) / 3;
}

/** Static sinkage (m) of a rigid wheel under load W (N). */
export function sinkage(W: number, soilFactor = 1): number {
  return W > 0 ? Math.pow(W / bekkerA(soilFactor), EXP) : 0;
}

/** Compaction resistance (N) for sinkage z. */
export function compaction(z: number, soilFactor = 1): number {
  return ((SOIL.kc + B * SOIL.kphi) * soilFactor * Math.pow(z, SOIL.n + 1)) / (SOIL.n + 1);
}

/** Mean shear mobilisation over the patch for trailing-edge shear displacement j and modulus K (Janosi). */
export function janosi(j: number, K: number): number {
  const a = Math.abs(j) / K;
  const f = a < 1e-4 ? a / 2 : 1 - (1 - Math.exp(-a)) / a;
  return j < 0 ? -f : f;
}

export class WheelSoil {
  jx = 0; jy = 0;
  /** normal load (N), soil sinkage (m), tyre deflection (m), patch length (m), dW/dd (N/m) */
  W = 0; z = 0; tyre = 0; L = 0.05; kEff = 0;
  Hmax = 0; HmaxLat = 0; Rc = 0; onRock = false; soilFactor = 1;
  /** forces on the wheel from the ground in the contact frame: shear H (drives the wheel torque), net long Fx = H - Rc, lateral Fy */
  H = 0; Fx = 0; Fy = 0; slip = 0;

  /** Normal load from overlap d (m) and overlap rate ddot (m/s). */
  load(d: number, ddot: number, soilFactor: number, onRock: boolean): void {
    this.onRock = onRock;
    this.soilFactor = soilFactor;
    if (d <= 0) {
      this.W = 0; this.z = 0; this.tyre = 0; this.kEff = 0; this.Hmax = 0; this.HmaxLat = 0; this.Rc = 0; this.L = 0.05;
      return;
    }
    const kt = D.tyreK;
    let Wsp: number;
    if (onRock) {
      Wsp = kt * d; this.z = 0; this.tyre = d; this.kEff = kt;
    } else {
      // d = W/kt + (W/a)^EXP: Newton on z (convex), from the right
      const a = bekkerA(soilFactor), p = 1 / EXP;
      let z = Math.min(d, SOIL.zMax);
      for (let i = 0; i < 8; i++) {
        const Wz = a * Math.pow(z, p);
        const g = Wz / kt + z - d, dg = (p * a * Math.pow(z, p - 1)) / kt + 1;
        const zn = z - g / dg;
        z = zn <= 1e-7 ? z * 0.5 : zn;
        if (Math.abs(g) < 1e-9) break;
      }
      Wsp = a * Math.pow(z, p);
      this.z = z; this.tyre = Wsp / kt;
      const ks = p * a * Math.pow(Math.max(z, 1e-5), p - 1);
      this.kEff = 1 / (1 / kt + 1 / ks);
    }
    this.W = Math.max(0, Wsp + D.tyreC * ddot);
    this.L = Math.max(0.05, Math.sqrt(DIA * (this.z + this.tyre)) + Math.sqrt(DIA * this.tyre));
    if (onRock) {
      this.Hmax = D.tractionMu * this.W; this.HmaxLat = this.Hmax; this.Rc = ROCK_RR * this.W;
    } else {
      const A = B * this.L;
      this.Hmax = (A * SOIL.c * soilFactor + this.W * Math.tan(SOIL.phi)) * SOIL.cleatGain;
      this.HmaxLat = SOIL.latEff * (A * SOIL.c * soilFactor + this.W * Math.tan(SOIL.phi));
      this.Rc = compaction(this.z, soilFactor);
    }
  }

  /**
   * Advances the shear states by dt for contact velocities vx (along the wheel), vy (lateral, + left) and rim speed
   * vr = omega R, and sets H, Fx, Fy.
   */
  shear(vx: number, vy: number, vr: number, dt: number): void {
    if (this.W <= 0) { this.jx *= 0.5; this.jy *= 0.5; this.H = 0; this.Fx = 0; this.Fy = 0; this.slip = 0; return; }
    const L = this.L, avx = Math.abs(vx);
    const vs = vr - vx; // slip velocity of the rim over the ground
    const decay = Math.exp((-avx * dt) / L);
    this.jx = avx > 1e-6 ? this.jx * decay + (vs * L / avx) * (1 - decay) : this.jx + vs * dt;
    this.jy = avx > 1e-6 ? this.jy * decay + (-vy * L / avx) * (1 - decay) : this.jy - vy * dt;
    const K = this.onRock ? ROCK_K : SOIL.K, Kl = this.onRock ? ROCK_K : SOIL.latK;
    const lim = L + 12 * K;
    if (this.jx > lim) this.jx = lim; else if (this.jx < -lim) this.jx = -lim;
    if (this.jy > lim) this.jy = lim; else if (this.jy < -lim) this.jy = -lim;
    let H = this.Hmax * janosi(this.jx, K);
    let Fy = this.HmaxLat * janosi(this.jy, Kl);
    const e = (H / (this.Hmax || 1)) ** 2 + (Fy / (this.HmaxLat || 1)) ** 2;
    if (e > 1) { const s = 1 / Math.sqrt(e); H *= s; Fy *= s; }
    // slip sinkage raises compaction resistance
    const den = Math.max(Math.abs(vr), avx, 1e-3);
    this.slip = vs / den;
    const zEff = this.onRock ? 0 : this.z * (1 + SOIL.slipSinkK * Math.pow(Math.min(1, Math.abs(this.slip)), SOIL.slipSinkExp));
    const Rc = this.onRock ? this.Rc : compaction(zEff, this.soilFactor);
    const rr = Rc * Math.tanh(vx / 0.02);
    this.H = H;
    this.Fx = H - rr;
    this.Fy = Fy;
  }

  snapshot(): number[] { return [this.jx, this.jy]; }
  restore(s: readonly number[]): void { this.jx = s[0]!; this.jy = s[1]!; }
}
