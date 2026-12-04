// Fixed-step time base. The sim advances in whole ticks of DT; wall time and warp only decide how many ticks to
// run, so a run is the same at any frame rate.
export const HZ = 120;
export const DT = 1 / HZ;

export const ticksFor = (seconds: number): number => Math.round(seconds * HZ);
export const timeOf = (tick: number): number => tick * DT;

/** Wall-clock to tick accumulator, shared by the worker and the tests. */
export class StepClock {
  acc = 0;
  dropped = 0;
  readonly maxSteps: number;
  constructor(maxSteps = 16) { this.maxSteps = maxSteps; }

  /** Ticks to run for `realDt` seconds of wall time at `warp`. Time beyond maxSteps is dropped, never queued. */
  advance(realDt: number, warp = 1): number {
    this.acc += Math.min(Math.max(realDt, 0), 0.25) * warp;
    let n = Math.floor(this.acc / DT + 1e-9);
    if (n > this.maxSteps) {
      this.dropped += n - this.maxSteps;
      n = this.maxSteps;
      this.acc = 0;
    } else {
      this.acc -= n * DT;
    }
    return n;
  }

  /** Fraction of a tick left in the accumulator, for render interpolation. */
  alpha(): number { return Math.min(1, Math.max(0, this.acc / DT)); }
}
