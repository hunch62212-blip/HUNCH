// Operator link. Earth mode: 2.6 s one way, direct to Earth or through the habitat relay; local mode: relay only.
// Line of sight is a terrain ray test at 2 Hz; after lossTimeout without it the link is lost (the executive makes a
// safe stop). Commands ride a delay line with seeded packet loss; while the link is down they wait in a bounded
// store-and-forward queue. The hard E-stop is a separate local radio: never queued, never dropped, local latency.
// Its 20 Hz heartbeat feeds the 250 ms watchdog, which latches an E-stop when heartbeats stop.
import type { Bus } from '../core/bus.ts';
import type { SimEvents } from '../core/events.ts';
import type { Rng } from '../core/rng.ts';
import { CM } from '../params/comms.ts';
import { W } from '../params/world.ts';
import type { Ground, XZ } from '../physics/terrain.ts';
import { EARTH_DIR } from './sun.ts';

export type LinkMode = 'earth' | 'local';

interface InFlight<T> { at: number; seq: number; data: T }

/** True when the straight segment from a to b clears the ground (heights are absolute). */
export function clearLine(g: Ground, ax: number, ay: number, az: number, bx: number, by: number, bz: number, step = CM.losStep): boolean {
  const dx = bx - ax, dz = bz - az, len = Math.sqrt(dx * dx + dz * dz);
  const n = Math.max(1, Math.ceil(len / step));
  for (let i = 1; i < n; i++) {
    const f = i / n;
    if (g.heightAt(ax + dx * f, az + dz * f) > ay + (by - ay) * f) return false;
  }
  return true;
}

export class Comms<T> {
  mode: LinkMode = 'earth';
  /** natural line of sight (terrain) and the comms fault (radio failed) */
  los = true; earthLos = true; relayLos = true; radioOk = true;
  /** seconds without a usable link; lost after CM.lossTimeout */
  outage = 0; lost = false;
  /** E-stop radio: heartbeat sender healthy, seconds since the last heartbeat, watchdog tripped (latched until reset) */
  hbOk = true; eslOk = true; sinceHb = 0; watchdog = false;
  dropped = 0; seq = 0;
  private readonly flight: InFlight<T>[] = [];
  private readonly held: InFlight<T>[] = [];
  private readonly estops: number[] = [];
  private nextLos = 0; private lastHb = 0;
  private readonly bus: Bus<SimEvents> | null;
  private readonly rng: Rng;

  constructor(rng: Rng, bus: Bus<SimEvents> | null = null) { this.rng = rng; this.bus = bus; }

  delay(): number { return this.mode === 'earth' ? CM.oneWayDelay : CM.localDelay; }
  linked(): boolean { return this.los && this.radioOk; }

  /** Queue an operator command sent at time t. */
  send(t: number, data: T): { accepted: boolean; reason: string } {
    const p: InFlight<T> = { at: t + this.delay(), seq: this.seq++, data };
    if (!this.linked()) {
      if (this.held.length >= CM.queueMax) { this.held.shift(); this.dropped++; this.bus?.emit('comms', { kind: 'dropped', detail: 'queue full' }); }
      this.held.push(p);
      this.bus?.emit('comms', { kind: 'queued', detail: `link down, ${this.held.length} queued` });
      return { accepted: true, reason: 'queued until the link returns' };
    }
    if (this.rng.chance(CM.packetLoss)) {
      this.dropped++;
      this.bus?.emit('comms', { kind: 'dropped', detail: 'packet lost' });
      return { accepted: true, reason: 'sent (packet lost in transit)' };
    }
    this.flight.push(p);
    return { accepted: true, reason: `sent, arrives in ${this.delay().toFixed(2)} s` };
  }

  /** Hard E-stop from the local radio: arrives after the local latency whatever the main link does. */
  sendEstop(t: number): void { if (this.eslOk) this.estops.push(t + CM.localDelay); }

  /** Clears the latched watchdog (operator reset). */
  resetWatchdog(t: number): void { this.watchdog = false; this.sinceHb = 0; this.lastHb = t; }

  /**
   * One tick at time t. Delivered commands go to `out`; returns the number of E-stops that arrived (radio or watchdog).
   * The mast position is absolute (ground height already added).
   */
  step(t: number, dt: number, g: Ground, mast: { x: number; y: number; z: number }, relay: XZ, out: T[]): number {
    if (t >= this.nextLos) {
      this.nextLos = t + 1 / CM.losCheckHz;
      const ry = g.heightAt(relay.x, relay.z) + W.relayHeight;
      const dx = relay.x - mast.x, dz = relay.z - mast.z;
      this.relayLos = dx * dx + dz * dz <= CM.relayRange * CM.relayRange && clearLine(g, mast.x, mast.y, mast.z, relay.x, ry, relay.z);
      const L = CM.relayRange;
      this.earthLos = clearLine(g, mast.x, mast.y, mast.z, mast.x + EARTH_DIR.x * L, mast.y + EARTH_DIR.y * L, mast.z + EARTH_DIR.z * L);
      this.los = this.mode === 'earth' ? this.earthLos || this.relayLos : this.relayLos;
    }
    const up = this.linked();
    this.outage = up ? 0 : this.outage + dt;
    if (!this.lost && this.outage >= CM.lossTimeout) {
      this.lost = true;
      this.bus?.emit('comms', { kind: 'loss', detail: this.radioOk ? 'no line of sight to Earth or the relay' : 'radio fault' });
    } else if (this.lost && up) {
      this.lost = false;
      this.bus?.emit('comms', { kind: 'restored', detail: `${this.held.length} queued commands released` });
    }
    if (up && this.held.length) {
      for (const p of this.held) { p.at = Math.max(p.at, t + this.delay()); this.flight.push(p); }
      this.held.length = 0;
    }
    // deliver in send order
    let k = 0;
    for (let i = 0; i < this.flight.length; i++) {
      const p = this.flight[i]!;
      if (p.at <= t + 1e-9) out.push(p.data); else this.flight[k++] = p;
    }
    this.flight.length = k;
    // E-stop radio and heartbeat watchdog
    let stops = 0;
    for (let i = this.estops.length - 1; i >= 0; i--) if (this.estops[i]! <= t + 1e-9) { this.estops.splice(i, 1); stops++; }
    // heartbeats go out every heartbeatPeriod while the sender and the E-stop radio work (exact for any step size)
    if (this.hbOk && this.eslOk) this.lastHb = Math.floor(t / CM.heartbeatPeriod + 1e-9) * CM.heartbeatPeriod;
    this.sinceHb = t - this.lastHb;
    if (!this.watchdog && this.sinceHb > CM.heartbeat) {
      this.watchdog = true;
      stops++;
      this.bus?.emit('estop', { latched: true, source: 'watchdog' });
    }
    return stops;
  }

  pending(): number { return this.flight.length + this.held.length; }

  snapshot(): { s: number[]; flight: InFlight<T>[]; held: InFlight<T>[]; estops: number[] } {
    return {
      s: [['earth', 'local'].indexOf(this.mode), +this.los, +this.earthLos, +this.relayLos, +this.radioOk, this.outage, +this.lost, +this.hbOk,
        +this.eslOk, this.sinceHb, +this.watchdog, this.dropped, this.seq, this.nextLos, this.lastHb],
      flight: this.flight.map((p) => ({ ...p })), held: this.held.map((p) => ({ ...p })), estops: this.estops.slice(),
    };
  }

  restore(o: ReturnType<Comms<T>['snapshot']>): void {
    const a = o.s;
    let k = 0;
    this.mode = a[k++] === 1 ? 'local' : 'earth';
    this.los = !!a[k++]; this.earthLos = !!a[k++]; this.relayLos = !!a[k++]; this.radioOk = !!a[k++]; this.outage = a[k++]!;
    this.lost = !!a[k++]; this.hbOk = !!a[k++]; this.eslOk = !!a[k++]; this.sinceHb = a[k++]!; this.watchdog = !!a[k++];
    this.dropped = a[k++]!; this.seq = a[k++]!; this.nextLos = a[k++]!; this.lastHb = a[k++]!;
    this.flight.length = 0; this.flight.push(...o.flight.map((p) => ({ ...p })));
    this.held.length = 0; this.held.push(...o.held.map((p) => ({ ...p })));
    this.estops.length = 0; this.estops.push(...o.estops);
  }
}
