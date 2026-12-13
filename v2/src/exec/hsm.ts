// Explicit hierarchical state machine. States are named, have a parent, an optional entry precondition, an
// optional timeout and a guard; a failing precondition, guard (on the state or any ancestor) or timeout takes the
// machine to its fail state with the reason, which is the exit-to-safe path every state has. Transitions are logged
// on the bus as 'state' events. The machine holds no closures over run data: its state is (state, since, reason),
// and the context's own plain data is snapshotted by its owner.
import type { Bus } from '../core/bus.ts';
import type { SimEvents } from '../core/events.ts';

export interface StateDef<C> {
  readonly id: string;
  readonly parent: string | null;
  readonly text: string;
  /** checked on entry: a reason string fails the machine */
  readonly pre?: (c: C) => string | null;
  /** seconds allowed in this state */
  readonly timeout?: (c: C) => number;
  readonly enter?: (c: C) => void;
  /** one tick: returns the next state id, or '' to stay */
  readonly run?: (c: C, dt: number) => string;
  /** checked every tick on this state and its ancestors */
  readonly guard?: (c: C) => string | null;
}

export class Hsm<C> {
  state: string; since = 0; reason = '';
  readonly name: string; readonly failState: string;
  private readonly defs = new Map<string, StateDef<C>>();
  private readonly bus: Bus<SimEvents> | null;
  /** transition reason set by run() before returning a state id */
  why = '';

  constructor(name: string, defs: readonly StateDef<C>[], initial: string, failState: string, bus: Bus<SimEvents> | null = null) {
    this.name = name; this.failState = failState; this.bus = bus;
    for (const d of defs) {
      if (this.defs.has(d.id)) throw new Error(`hsm ${name}: duplicate state ${d.id}`);
      this.defs.set(d.id, d);
    }
    for (const d of defs) if (d.parent && !this.defs.has(d.parent)) throw new Error(`hsm ${name}: ${d.id} has unknown parent ${d.parent}`);
    if (!this.defs.has(initial) || !this.defs.has(failState)) throw new Error(`hsm ${name}: unknown initial or fail state`);
    this.state = initial;
  }

  def(id: string): StateDef<C> {
    const d = this.defs.get(id);
    if (!d) throw new Error(`hsm ${this.name}: no state ${id}`);
    return d;
  }

  states(): StateDef<C>[] { return [...this.defs.values()]; }

  /** True if `id` is the current state or one of its ancestors. */
  inside(id: string): boolean {
    for (let s: string | null = this.state; s; s = this.def(s).parent) if (s === id) return true;
    return false;
  }

  go(c: C, to: string, reason: string, t: number): void {
    const from = this.state;
    this.state = to; this.since = t; this.reason = reason;
    this.bus?.emit('state', { machine: this.name, from, to, reason });
    const d = this.def(to);
    const bad = d.pre?.(c) ?? null;
    if (bad) { this.fail(c, bad, t); return; }
    d.enter?.(c);
  }

  fail(c: C, reason: string, t: number): void {
    if (this.state === this.failState) return;
    this.go(c, this.failState, reason, t);
  }

  step(c: C, t: number, dt: number): void {
    for (let s: string | null = this.state; s; s = this.def(s).parent) {
      const g = this.def(s).guard?.(c) ?? null;
      if (g) { this.fail(c, g, t); return; }
    }
    const d = this.def(this.state);
    if (d.timeout) {
      const lim = d.timeout(c);
      if (t - this.since > lim) { this.fail(c, `${d.id} timed out after ${lim.toFixed(0)} s`, t); return; }
    }
    if (!d.run) return;
    this.why = '';
    const next = d.run(c, dt);
    if (next) this.go(c, next, this.why || d.id + ' -> ' + next, t);
  }

  snapshot(): [string, number, string] { return [this.state, this.since, this.reason]; }
  restore(s: readonly [string, number, string]): void { this.state = s[0]; this.since = s[1]; this.reason = s[2]; }
}
