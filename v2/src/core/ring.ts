// Fixed-capacity ring of rows of numbers (telemetry history for the energy ledger chart and the timeline).
// Allocation-free after construction.
export class RingTable {
  readonly buf: Float64Array;
  readonly cols: number;
  readonly cap: number;
  count = 0;
  head = 0; // next row to write

  constructor(cap: number, cols: number) {
    this.cap = cap;
    this.cols = cols;
    this.buf = new Float64Array(cap * cols);
  }

  /** Offset of the row to fill; call commit() after writing buf[o + c]. */
  begin(): number { return this.head * this.cols; }
  commit(): void {
    this.head = (this.head + 1) % this.cap;
    if (this.count < this.cap) this.count++;
  }
  push(values: ArrayLike<number>): void {
    const o = this.begin();
    for (let c = 0; c < this.cols; c++) this.buf[o + c] = values[c] ?? 0;
    this.commit();
  }
  /** Value at row i (0 = oldest) column c. */
  get(i: number, c: number): number {
    const row = (this.head - this.count + i + this.cap) % this.cap;
    return this.buf[row * this.cols + c]!;
  }
  last(c: number): number { return this.count ? this.get(this.count - 1, c) : NaN; }
  clear(): void { this.count = 0; this.head = 0; }
  snapshot(): { buf: Float64Array; count: number; head: number } { return { buf: this.buf.slice(), count: this.count, head: this.head }; }
  restore(s: { buf: Float64Array; count: number; head: number }): void { this.buf.set(s.buf); this.count = s.count; this.head = s.head; }
}
