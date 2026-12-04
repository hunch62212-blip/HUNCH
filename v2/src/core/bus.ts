// Typed event bus. Events are rare (mode changes, faults, captures), so emit may allocate; the per-tick path
// never emits. Every event is stamped with sim time and kept in a bounded log that feeds the judge timeline.
export interface LoggedEvent<M> { readonly type: keyof M & string; readonly t: number; readonly data: M[keyof M] }

type Handler<T> = (data: T, t: number) => void;

export class Bus<M extends object> {
  now = 0;
  readonly log: LoggedEvent<M>[] = [];
  private readonly subs = new Map<keyof M, Handler<never>[]>();
  private readonly anySubs: ((type: keyof M & string, data: M[keyof M], t: number) => void)[] = [];
  readonly logCap: number;
  constructor(logCap = 4000) { this.logCap = logCap; }

  on<K extends keyof M>(type: K, fn: Handler<M[K]>): () => void {
    let l = this.subs.get(type);
    if (!l) { l = []; this.subs.set(type, l); }
    l.push(fn as Handler<never>);
    return () => { const i = l.indexOf(fn as Handler<never>); if (i >= 0) l.splice(i, 1); };
  }

  onAny(fn: (type: keyof M & string, data: M[keyof M], t: number) => void): void { this.anySubs.push(fn); }

  emit<K extends keyof M & string>(type: K, data: M[K]): void {
    this.log.push({ type, t: this.now, data });
    if (this.log.length > this.logCap) this.log.splice(0, this.log.length - this.logCap);
    const l = this.subs.get(type);
    if (l) for (const fn of l.slice()) (fn as Handler<M[K]>)(data, this.now);
    for (const fn of this.anySubs) fn(type, data, this.now);
  }

  /** Events of one type since time t (for tests and the timeline). */
  since<K extends keyof M & string>(type: K, t = -Infinity): M[K][] {
    const out: M[K][] = [];
    for (const e of this.log) if (e.type === type && e.t >= t) out.push(e.data as M[K]);
    return out;
  }

  snapshot(): LoggedEvent<M>[] { return this.log.slice(); }
  restore(log: readonly LoggedEvent<M>[]): void { this.log.length = 0; this.log.push(...log); }
}
