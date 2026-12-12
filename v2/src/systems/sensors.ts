// Rover sensors and the onboard dead-reckoning estimate: gyro and tilt (IMU), sun-sensor heading fixes at 1 Hz,
// 4096-count wheel encoders, visual odometry at 4 Hz. Slip is estimated per side as encoder rim speed against VO
// ground speed. Noise comes from one seeded stream; faults switch sources off through the health effects.
import type { Rng } from '../core/rng.ts';
import { wrapPi } from '../core/vec.ts';
import { SN } from '../params/sensors.ts';
import { DRIVEN, G } from '../params/vehicle.ts';
import type { RoverPose } from '../physics/physworld.ts';
import type { RoverDyn } from '../physics/rover.ts';

const TICK = (2 * Math.PI) / SN.encoderCounts;

export class Sensors {
  /** IMU: yaw rate, pitch, roll (rad, rad/s) and the gyro bias the estimator carries */
  gyro = 0; pitch = 0; roll = 0; bias = 0; biasEst = 0;
  /** encoders: accumulated quantized angle and filtered rim speed per wheel (m/s) */
  readonly encAngle = new Float64Array(6); readonly encSpeed = new Float64Array(6);
  private readonly trueAngle = new Float64Array(6);
  /** visual odometry ground speed (m/s), last VO fix position */
  vo = 0;
  /** visual odometry ground-track angle to the heading (rad, + left): the crab angle of a side-slope slide, low-passed */
  beta = 0; private voX = NaN; private voZ = NaN; private nextVo = 0; private nextSun = 0;
  /** estimate: position, heading, speed; heading error budget grows without sun fixes */
  x = 0; z = 0; yaw = 0; speed = 0; headingSigma = 0;
  /** slip estimate (0 = rolling, 1 = spinning) left, right, mean */
  slipL = 0; slipR = 0; slip = 0;
  imuOk = true; sunOk = true; readonly encOk = new Uint8Array(6).fill(1);
  private readonly rng: Rng;

  constructor(rng: Rng) { this.rng = rng; }

  /** Start the estimate at a known pose (landing fix or dock fiducials). */
  fix(x: number, z: number, yaw: number): void { this.x = x; this.z = z; this.yaw = yaw; this.headingSigma = 0; this.voX = NaN; }

  step(t: number, dt: number, p: RoverPose, dyn: RoverDyn, sunVisible: boolean, vision = true): void {
    const r = this.rng;
    // IMU
    this.bias += SN.gyroBiasWalk * Math.sqrt(dt) * r.normal();
    if (this.imuOk) {
      this.gyro = p.yawRate + SN.gyroBias + this.bias + SN.gyroNoise * r.normal();
      this.pitch = p.pitch + SN.tiltNoise * r.normal();
      this.roll = p.roll + SN.tiltNoise * r.normal();
    } else { r.normal(); r.normal(); r.normal(); }
    // encoders (quantized angle, low-passed rim speed)
    const k = Math.min(1, dt / 0.1);
    for (let i = 0; i < 6; i++) {
      this.trueAngle[i] = this.trueAngle[i]! + dyn.omega[i]! * dt;
      const q = Math.floor(this.trueAngle[i]! / TICK) * TICK;
      const v = ((q - this.encAngle[i]!) / dt) * G.wheelR;
      this.encAngle[i] = q;
      this.encSpeed[i] = this.encSpeed[i]! + (v - this.encSpeed[i]!) * k;
    }
    // visual odometry
    if (!vision) {
      // Discard the old image baseline so recovery cannot turn the entire
      // outage distance into a single, very large velocity measurement.
      this.voX = this.voZ = NaN; this.beta = 0; this.vo = this.encMean();
    } else if (t >= this.nextVo) {
      const per = 1 / SN.voRate;
      this.nextVo = t + per;
      if (!Number.isNaN(this.voX)) {
        const dx = p.x - this.voX, dz = p.z - this.voZ;
        const dist = Math.sqrt(dx * dx + dz * dz) * (1 + SN.voNoiseRel * r.normal()) + SN.voNoiseAbs * r.normal();
        const fwd = dx * Math.cos(p.yaw) - dz * Math.sin(p.yaw), lat = -(dx * Math.sin(p.yaw) + dz * Math.cos(p.yaw));
        this.vo = (fwd >= 0 ? dist : -dist) / per;
        // the same frame pair gives the direction of travel in the camera frame: the slide angle on a side slope
        if (Math.abs(fwd) > 0.02) {
          const sg = fwd >= 0 ? 1 : -1, b = Math.atan2(sg * lat, sg * fwd) + SN.voBetaSigma * r.normal();
          this.beta += (Math.max(-0.35, Math.min(0.35, b)) - this.beta) * 0.5;
        } else this.beta *= 0.5;
      } else this.beta = 0;
      this.voX = p.x; this.voZ = p.z;
    }
    // heading: gyro integration, sun-sensor fixes
    if (this.imuOk) this.yaw = wrapPi(this.yaw + (this.gyro - SN.gyroBias - this.biasEst) * dt);
    else this.yaw = wrapPi(this.yaw + this.encYawRate() * dt);
    this.headingSigma += (this.imuOk ? SN.gyroNoise : 0.01) * dt;
    if (t >= this.nextSun) {
      this.nextSun = t + 1 / SN.sunRate;
      if (this.sunOk && sunVisible) {
        const meas = p.yaw + SN.sunNoise * r.normal();
        this.yaw = wrapPi(this.yaw + 0.5 * wrapPi(meas - this.yaw));
        this.headingSigma = SN.sunNoise;
      }
    }
    // speed and position: VO when it has a fix, else encoders
    const enc = this.encMean();
    this.speed = Number.isNaN(this.voX) ? enc : this.vo;
    // dead reckoning along the measured ground track (heading + VO crab angle), not the heading alone
    const course = this.yaw + this.beta;
    this.x += this.speed * Math.cos(course) * dt;
    this.z -= this.speed * Math.sin(course) * dt;
    // slip per side from the driven wheels with working encoders
    const sl = this.sideSpeed(0), sr = this.sideSpeed(1);
    const sv = (v: number): number => (Math.abs(v) > 0.05 ? Math.max(0, Math.min(1, (v - this.vo) / v)) : 0);
    if (!vision) { this.slipL = this.slipR = this.slip = 0; return; }
    this.slipL += (sv(sl) - this.slipL) * k; this.slipR += (sv(sr) - this.slipR) * k;
    this.slip = 0.5 * (this.slipL + this.slipR);
  }

  private sideSpeed(side: number): number {
    let s = 0, n = 0;
    for (let i = side; i < 6; i += 2) if (DRIVEN[i] && this.encOk[i]) { s += this.encSpeed[i]!; n++; }
    return n ? s / n : this.vo;
  }

  private encMean(): number { return 0.5 * (this.sideSpeed(0) + this.sideSpeed(1)); }

  /** yaw rate from the side speed difference (gyro fallback) */
  private encYawRate(): number { return (this.sideSpeed(1) - this.sideSpeed(0)) / (2 * G.halfTrack) * 0.6; }

  snapshot(): number[] {
    return [this.gyro, this.pitch, this.roll, this.bias, this.biasEst, ...this.encAngle, ...this.encSpeed, ...this.trueAngle, this.vo, this.voX, this.voZ,
      this.nextVo, this.nextSun, this.x, this.z, this.yaw, this.speed, this.headingSigma, this.slipL, this.slipR, this.slip, this.beta, +this.imuOk, +this.sunOk, ...this.encOk];
  }

  restore(a: readonly number[]): void {
    let k = 0;
    const n = (): number => a[k++]!;
    this.gyro = n(); this.pitch = n(); this.roll = n(); this.bias = n(); this.biasEst = n();
    for (const arr of [this.encAngle, this.encSpeed, this.trueAngle]) for (let i = 0; i < 6; i++) arr[i] = n();
    this.vo = n(); this.voX = n(); this.voZ = n(); this.nextVo = n(); this.nextSun = n();
    this.x = n(); this.z = n(); this.yaw = n(); this.speed = n(); this.headingSigma = n(); this.slipL = n(); this.slipR = n(); this.slip = n(); this.beta = n();
    this.imuOk = !!n(); this.sunOk = !!n();
    for (let i = 0; i < 6; i++) this.encOk[i] = n();
  }
}
