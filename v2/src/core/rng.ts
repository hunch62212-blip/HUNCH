// Seeded random streams (sfc32). Each subsystem draws from its own named stream, so adding a draw in one
// subsystem never shifts the numbers another one sees. The only randomness allowed in sim code.
import { fnv1a32 } from './hash.ts';

export type RngState = readonly [number, number, number, number, number, number];

export class Rng {
  a = 0; b = 0; c = 0; d = 0;
  spare = 0;
  hasSpare = 0;

  constructor(seed: number) { this.reseed(seed); }

  reseed(seed: number): void {
    let s = seed >>> 0;
    const mix = (): number => {
      s = (s + 0x9e3779b9) | 0;
      let z = s;
      z = Math.imul(z ^ (z >>> 16), 0x85ebca6b);
      z = Math.imul(z ^ (z >>> 13), 0xc2b2ae35);
      return (z ^ (z >>> 16)) | 0;
    };
    this.a = mix(); this.b = mix(); this.c = mix(); this.d = mix();
    this.hasSpare = 0;
    this.spare = 0;
    for (let i = 0; i < 15; i++) this.u32();
  }

  /** Uniform 32-bit unsigned integer. */
  u32(): number {
    const t = (((this.a + this.b) | 0) + this.d) | 0;
    this.d = (this.d + 1) | 0;
    this.a = this.b ^ (this.b >>> 9);
    this.b = (this.c + (this.c << 3)) | 0;
    this.c = ((this.c << 21) | (this.c >>> 11));
    this.c = (this.c + t) | 0;
    return t >>> 0;
  }

  /** Uniform in [0, 1). */
  next(): number { return this.u32() / 4294967296; }
  range(lo: number, hi: number): number { return lo + (hi - lo) * this.next(); }
  int(n: number): number { return Math.floor(this.next() * n); }
  chance(p: number): boolean { return this.next() < p; }

  /** Standard normal (Box-Muller, spare kept in state so snapshots stay exact). */
  normal(): number {
    if (this.hasSpare) { this.hasSpare = 0; return this.spare; }
    let u = this.next();
    if (u < 1e-12) u = 1e-12;
    const v = this.next();
    const r = Math.sqrt(-2 * Math.log(u));
    this.spare = r * Math.sin(2 * Math.PI * v);
    this.hasSpare = 1;
    return r * Math.cos(2 * Math.PI * v);
  }

  /** Power-law sample in [lo, hi] with density ~ x^-exp (exp != 1). */
  powerLaw(lo: number, hi: number, exp: number): number {
    const k = 1 - exp, u = this.next();
    return Math.pow(Math.pow(lo, k) + u * (Math.pow(hi, k) - Math.pow(lo, k)), 1 / k);
  }

  state(): RngState { return [this.a, this.b, this.c, this.d, this.hasSpare, this.spare]; }
  setState(s: RngState): void { [this.a, this.b, this.c, this.d, this.hasSpare, this.spare] = s; }
}

/** Named, independent streams derived from one run seed. */
export class RngStreams {
  readonly seed: number;
  private readonly streams = new Map<string, Rng>();
  constructor(seed: number) { this.seed = seed >>> 0; }

  get(name: string): Rng {
    let r = this.streams.get(name);
    if (!r) {
      r = new Rng(fnv1a32(name, (this.seed ^ 0x811c9dc5) >>> 0));
      this.streams.set(name, r);
    }
    return r;
  }

  snapshot(): Record<string, RngState> {
    const o: Record<string, RngState> = {};
    for (const [k, r] of this.streams) o[k] = r.state();
    return o;
  }

  restore(s: Record<string, RngState>): void {
    for (const k of Object.keys(s).sort()) this.get(k).setState(s[k]!);
  }
}
