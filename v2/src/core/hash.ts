// FNV-1a hashing for golden replays, params hashes and state digests. Two 32-bit lanes with different offset
// bases give a 64-bit digest; floats are hashed by their exact IEEE-754 bits.
const PRIME = 0x01000193;
const BASIS_A = 0x811c9dc5;
const BASIS_B = 0x050c5d1f;

export function fnv1a32(str: string, h = BASIS_A): number {
  for (let i = 0; i < str.length; i++) {
    let c = str.charCodeAt(i);
    if (c >= 0x80) { h = Math.imul(h ^ (c >>> 8), PRIME); c &= 0xff; }
    h = Math.imul(h ^ c, PRIME);
  }
  return h >>> 0;
}

const f64 = new Float64Array(1);
const f64b = new Uint8Array(f64.buffer);

/** Incremental 64-bit digest. Allocation-free after construction. */
export class Hasher {
  a = BASIS_A;
  b = BASIS_B;
  byte(x: number): this {
    this.a = Math.imul(this.a ^ (x & 0xff), PRIME);
    this.b = Math.imul(this.b ^ (x & 0xff), PRIME);
    return this;
  }
  u32(x: number): this {
    return this.byte(x).byte(x >>> 8).byte(x >>> 16).byte(x >>> 24);
  }
  f64(x: number): this {
    f64[0] = x === 0 ? 0 : x; // fold -0 into 0
    for (let i = 0; i < 8; i++) this.byte(f64b[i]!);
    return this;
  }
  arr(xs: ArrayLike<number>): this {
    for (let i = 0; i < xs.length; i++) this.f64(xs[i]!);
    return this;
  }
  str(s: string): this {
    for (let i = 0; i < s.length; i++) this.u32(s.charCodeAt(i));
    return this.u32(s.length);
  }
  hex(): string {
    return (this.a >>> 0).toString(16).padStart(8, '0') + (this.b >>> 0).toString(16).padStart(8, '0');
  }
  reset(): this { this.a = BASIS_A; this.b = BASIS_B; return this; }
}

export const hashString = (s: string): string => new Hasher().str(s).hex();
