// FDIR for the fault catalogue (params/faults.ts). Every mode instance can be injected; the failure acts at once
// (a seized wheel drags before anyone knows), it is detected after the mode's detection time while its symptom can
// show (a dead hub controller is only noticed when torque is commanded), and detection applies the automatic
// response. Physical effects and responses are written into Effects, which the systems step and the executive read.
// Random failures come from each LRU's MTBF on their own seeded stream (off unless mtbfScale > 0).
// Maintenance: a detected fault is fixed by swapping its line-replaceable unit. A swap takes the unit's repair time,
// needs the rover standing (field units) or coupled to the dock (dock units), holds the rover for its duration and
// uses a spare from the rover's field kit or the dock depot; docking tops the kit up from the depot. repair() is the
// test console's instant clear.
import type { Bus } from '../core/bus.ts';
import type { SimEvents } from '../core/events.ts';
import type { Rng } from '../core/rng.ts';
import { FAULT_MODES, LRUS, SPARES, type FaultMode } from '../params/faults.ts';
import { SN } from '../params/sensors.ts';
import { D } from '../params/vehicle.ts';

export type Need = 'always' | 'moving' | 'lift' | 'docked';
const NEED: Readonly<Record<string, Need>> = {
  mc: 'moving', seize: 'moving', idler_seize: 'moving', cool: 'moving', enc: 'moving', lift: 'lift', pin: 'lift', lcell: 'lift', coupler: 'docked',
};
/** seconds the rover is held stopped after detection (switchover, reset, brake-release jogs) */
const HOLD: Readonly<Record<string, number>> = { fc: 1, seu: 3, seize: 6 };
/** faults that clear themselves once their response has run */
const TRANSIENT = new Set(['seu']);
const WHEEL_I: Readonly<Record<string, number>> = { FL: 0, FR: 1, ML: 2, MR: 3, RL: 4, RR: 5 };
const HUB_I: Readonly<Record<string, number>> = { FL: 0, FR: 1, RL: 2, RR: 3 };

export interface FaultState {
  readonly mode: FaultMode; readonly inst: string; readonly key: string;
  active: boolean; detected: boolean; timer: number; at: number;
}

export interface HealthContext { moving: boolean; lifting: boolean; docked: boolean; carrying: boolean }

/** An LRU swap under way: the fault it fixes, the unit, seconds left of the total, where the spare comes from. */
export interface Swap { key: string; lru: string; inst: string; left: number; total: number; src: 'kit' | 'depot' | 'none' }
const SRC = ['kit', 'depot', 'none'] as const;
const LRU_I = new Map(LRUS.map((l, i) => [l.id, i]));

export class Effects {
  /** absolute speed cap (m/s) and a factor on the cruise speed */
  speedLimit = Infinity; speedFactor = 1;
  /** to the physics: per wheel 0 normal, 1 declutched, 2 seized; torque derate */
  readonly wheelState = new Uint8Array(6); readonly torqueScale = new Float64Array(6).fill(1);
  readonly encOk = new Uint8Array(6).fill(1);
  readonly stringOpen = new Uint8Array(4);
  readonly hubCoolFail = new Uint8Array(4);
  liftInhibit = false; noLoadedPivot = false; holdStop = false; driveStop = false; returnRequest = false;
  imuOk = true; sunOk = true; lidarOk = true; lidarRange = 1; camOk = true; fiducialScale = 1;
  radioOk = true; heatersOk = true; vaultLouverStuck = NaN; batLouverOpen = false; coverStuck = NaN;
  pinOk = true; decelScale = 1; loadCellOk = true; eslOk = true; hbOk = true; couplerOk = true; busDown = false;
  critical = 0; warning = 0; caution = 0;

  reset(): void {
    this.speedLimit = Infinity; this.speedFactor = 1;
    this.wheelState.fill(0); this.torqueScale.fill(1); this.encOk.fill(1); this.stringOpen.fill(0); this.hubCoolFail.fill(0);
    this.liftInhibit = false; this.noLoadedPivot = false; this.holdStop = false; this.driveStop = false; this.returnRequest = false;
    this.imuOk = true; this.sunOk = true; this.lidarOk = true; this.lidarRange = 1; this.camOk = true; this.fiducialScale = 1;
    this.radioOk = true; this.heatersOk = true; this.vaultLouverStuck = NaN; this.batLouverOpen = false; this.coverStuck = NaN;
    this.pinOk = true; this.decelScale = 1; this.loadCellOk = true; this.eslOk = true; this.hbOk = true; this.couplerOk = true; this.busDown = false;
    this.critical = 0; this.warning = 0; this.caution = 0;
  }
}

/** Speed that stops inside distance d with a 1 s reaction at the brake cap: v + v^2 / 2a = d. */
const stopSpeed = (d: number): number => { const a = D.brakeCap; return -a + Math.sqrt(a * a + 2 * a * d); };

export class Health {
  readonly faults: FaultState[] = [];
  readonly fx = new Effects();
  /** MTBF acceleration (0 = no random failures) */
  mtbfScale = 0;
  /** LRU swap under way, spares on the rover (field kit) and at the dock depot, per LRU in LRUS order; swaps done */
  maint: Swap | null = null;
  readonly kit = new Int32Array(LRUS.map((l) => SPARES[l.id]?.kit ?? 0));
  readonly depot = new Int32Array(LRUS.map((l) => SPARES[l.id]?.depot ?? 0));
  swaps = 0;
  private readonly byKey = new Map<string, FaultState>();
  private readonly bus: Bus<SimEvents> | null;
  private readonly rng: Rng;

  constructor(rng: Rng, bus: Bus<SimEvents> | null = null) {
    this.rng = rng; this.bus = bus;
    for (const mode of FAULT_MODES) for (const inst of mode.instances) {
      const f: FaultState = { mode, inst, key: `${mode.id}:${inst}`, active: false, detected: false, timer: 0, at: 0 };
      this.faults.push(f); this.byKey.set(f.key, f);
    }
  }

  find(id: string, inst?: string): FaultState | undefined {
    const mode = FAULT_MODES.find((m) => m.id === id);
    if (!mode) return undefined;
    return this.byKey.get(`${id}:${inst ?? mode.instances[0]}`);
  }

  inject(id: string, inst?: string): { accepted: boolean; reason: string } {
    const f = this.find(id, inst);
    if (!f) return { accepted: false, reason: `unknown fault ${id}${inst ? ':' + inst : ''}` };
    if (f.active) return { accepted: false, reason: `${f.key} already active` };
    f.active = true; f.detected = false; f.timer = 0;
    this.bus?.emit('log', { level: 'info', text: `fault injected: ${f.key}` });
    return { accepted: true, reason: `${f.key} injected` };
  }

  repair(id: string, inst?: string): { accepted: boolean; reason: string } {
    const f = this.find(id, inst);
    if (!f) return { accepted: false, reason: `unknown fault ${id}` };
    if (!f.active) return { accepted: false, reason: `${f.key} is not active` };
    this.clear(f, 'repaired');
    return { accepted: true, reason: `${f.key} repaired` };
  }

  repairAll(): void { for (const f of this.faults) if (f.active) this.clear(f, 'repaired'); }

  /** Can this fault be fixed by a swap now, and from which spare? Returns the refusal text, or the spare source. */
  swapCheck(key: string, stopped: boolean, docked: boolean): { ok: boolean; reason: string; src: Swap['src'] } {
    const f = this.byKey.get(key), no = (reason: string) => ({ ok: false, reason, src: 'none' as const });
    if (!f || !f.active || !f.detected) return no(`no detected fault ${key} to fix`);
    if (this.maint) return no(`a swap is already under way (${this.maint.lru})`);
    const i = LRU_I.get(f.mode.lru)!, lru = LRUS[i]!;
    if (!stopped) return no('the rover must be standing still');
    if (lru.repair === 'dock' && !docked) return no(`${lru.name} is a dock repair: park on the power dock first`);
    if (lru.qty === 0) return { ok: true, reason: '', src: 'none' };
    if (docked && this.depot[i]! > 0) return { ok: true, reason: '', src: 'depot' };
    if (lru.repair === 'field' && this.kit[i]! > 0) return { ok: true, reason: '', src: 'kit' };
    return no(`no ${lru.id} spare ${docked ? 'in the dock depot' : 'in the field kit (the depot is at the dock)'}`);
  }

  /** Start swapping the unit behind a detected fault. */
  startSwap(key: string, stopped: boolean, docked: boolean): { accepted: boolean; reason: string } {
    const c = this.swapCheck(key, stopped, docked);
    if (!c.ok) return { accepted: false, reason: c.reason };
    const f = this.byKey.get(key)!, lru = LRUS[LRU_I.get(f.mode.lru)!]!, total = lru.minutes * 60;
    this.maint = { key, lru: lru.id, inst: f.inst, left: total, total, src: c.src };
    const what = lru.qty === 0 ? `cleaning ${lru.name}` : `swapping ${lru.id}${f.inst !== '-' ? ' ' + f.inst : ''} from the ${c.src === 'kit' ? 'field kit' : 'dock depot'}`;
    this.bus?.emit('log', { level: 'info', text: `maintenance: ${what}, ${lru.minutes} min; rover held` });
    return { accepted: true, reason: `${what} (${lru.minutes} min)` };
  }

  cancelSwap(why = 'cancelled'): { accepted: boolean; reason: string } {
    if (!this.maint) return { accepted: false, reason: 'no swap under way' };
    this.bus?.emit('log', { level: 'caution', text: `maintenance: ${this.maint.lru} swap ${why}; the spare is kept` });
    this.maint = null;
    return { accepted: true, reason: `swap ${why}` };
  }

  private maintStep(dt: number, ctx: HealthContext): void {
    if (ctx.docked) {
      // the dock tops the field kit up from its depot
      for (let i = 0; i < LRUS.length; i++) {
        const full = SPARES[LRUS[i]!.id]?.kit ?? 0;
        while (this.kit[i]! < full && this.depot[i]! > 0) { this.kit[i]!++; this.depot[i]!--; }
      }
    }
    const m = this.maint;
    if (!m) return;
    if (ctx.moving) { this.cancelSwap('abandoned: the rover moved'); return; }
    m.left -= dt;
    if (m.left > 0) return;
    const i = LRU_I.get(m.lru)!;
    if (m.src === 'kit') this.kit[i]!--; else if (m.src === 'depot') this.depot[i]!--;
    // the new unit clears every fault of the old one (a wheel-end swap fixes a seize and a cooling fault together)
    for (const f of this.faults) if (f.active && f.mode.lru === m.lru && (f.inst === m.inst || f.mode.instances.length === 1)) this.clear(f, `fixed by an ${m.lru} swap`);
    this.swaps++;
    this.bus?.emit('log', { level: 'info', text: `maintenance: ${m.lru}${m.inst !== '-' ? ' ' + m.inst : ''} ${m.src === 'none' ? 'cleaned' : 'swapped'}; rover released` });
    this.maint = null;
  }

  active(): FaultState[] { return this.faults.filter((f) => f.active); }

  private clear(f: FaultState, why: string): void {
    const was = f.detected;
    f.active = false; f.detected = false; f.timer = 0;
    if (was) this.bus?.emit('fault', { id: f.mode.id, instance: f.inst, active: false, severity: f.mode.severity, text: `${f.mode.title}: ${why}` });
  }

  step(t: number, dt: number, ctx: HealthContext): Effects {
    if (this.mtbfScale > 0) this.randomFailures(dt);
    this.maintStep(dt, ctx);
    for (const f of this.faults) {
      if (!f.active) continue;
      if (!f.detected) {
        const need = NEED[f.mode.id] ?? 'always';
        const shows = need === 'always' || (need === 'moving' && ctx.moving) || (need === 'lift' && ctx.lifting) || (need === 'docked' && ctx.docked);
        if (shows) f.timer += dt;
        if (f.timer >= f.mode.detectS - 1e-9) {
          f.detected = true; f.at = t;
          this.bus?.emit('fault', { id: f.mode.id, instance: f.inst, active: true, severity: f.mode.severity, text: `${f.mode.title}. ${f.mode.response}` });
        }
      } else if (TRANSIENT.has(f.mode.id) && t - f.at >= (HOLD[f.mode.id] ?? 0)) {
        this.clear(f, 'recovered');
      }
    }
    this.effects(t, ctx);
    return this.fx;
  }

  private both(id: string): boolean {
    let n = 0, d = 0;
    for (const f of this.faults) if (f.mode.id === id) { n++; if (f.active) d++; }
    return d >= n;
  }

  private effects(t: number, ctx: HealthContext): void {
    const e = this.fx;
    e.reset();
    let lcells = 0, comDown = false, htrDown = false;
    for (const f of this.faults) {
      if (!f.active) continue;
      const id = f.mode.id, det = f.detected, w = WHEEL_I[f.inst] ?? -1, hub = HUB_I[f.inst] ?? -1, s = Number(f.inst) - 1;
      if (det) { if (f.mode.severity === 'critical') e.critical++; else if (f.mode.severity === 'warning') e.warning++; else e.caution++; }
      if (det && t - f.at < (HOLD[id] ?? 0)) e.holdStop = true;
      switch (id) {
        case 'mc': e.wheelState[w] = 1; if (det) e.speedFactor = Math.min(e.speedFactor, 0.5); break;
        case 'seize': e.wheelState[w] = 2; if (det) { e.speedLimit = Math.min(e.speedLimit, 0.3); e.noLoadedPivot = true; } break;
        case 'idler_seize': e.wheelState[w] = 2; if (det) e.speedLimit = Math.min(e.speedLimit, 1.0); break;
        case 'cool': e.hubCoolFail[hub] = 1; if (det) e.torqueScale[w] = 0.5; break;
        case 'enc': e.encOk[w] = 0; break;
        case 'lift': e.liftInhibit = true; break;
        case 'bat': if (det) e.stringOpen[s] = 1; break;
        case 'runaway': if (det) { e.stringOpen[s] = 1; e.batLouverOpen = true; e.driveStop = true; } break;
        case 'pdu': if (this.both('pdu')) { e.busDown = true; e.driveStop = true; } break;
        case 'imd': if (det) e.returnRequest = true; break;
        case 'fc': if (!det) e.holdStop = true; if (this.both('fc')) e.driveStop = true; break;
        case 'seu': e.holdStop = true; break;
        case 'imu': if (this.both('imu')) { e.imuOk = false; e.speedLimit = Math.min(e.speedLimit, 0.5); } break;
        case 'sun': e.sunOk = false; break;
        case 'lidar': e.lidarOk = false; if (det) e.speedLimit = Math.min(e.speedLimit, 1.0); break;
        case 'ldust': e.lidarRange = Math.min(e.lidarRange, 0.4); if (det) e.speedLimit = Math.min(e.speedLimit, stopSpeed(0.4 * SN.hazCamRange * 0.5)); break;
        case 'cam': e.camOk = false; e.lidarOk = false; if (det) e.speedLimit = Math.min(e.speedLimit, 1.0); break; // one camera: hazard depth goes too
        case 'cdust': e.fiducialScale = 2; break;
        case 'com': if (!det || this.both('com')) comDown = true; break;
        case 'htr': if (!det || this.both('htr')) htrDown = true; break;
        case 'louver': e.vaultLouverStuck = 1; break;
        case 'cover': e.coverStuck = det ? 1 : 0; break; // shut until the spring release fires on detection
        case 'pin': e.pinOk = false; if (det && ctx.carrying) e.decelScale = 0.5; break;
        case 'lcell': lcells++; break;
        case 'estop': e.eslOk = false; break;
        case 'hb': e.hbOk = false; break;
        case 'coupler': e.couplerOk = false; break;
        default: break;
      }
    }
    e.radioOk = !comDown; e.heatersOk = !htrDown; e.loadCellOk = lcells < 2;
    if (this.maint) e.holdStop = true; // held for the swap
  }

  private randomFailures(dt: number): void {
    for (const lru of LRUS) {
      if (lru.qty <= 0) continue;
      if (!this.rng.chance((lru.qty * dt * this.mtbfScale) / (lru.mtbfH * 3600))) continue;
      const modes = FAULT_MODES.filter((m) => m.lru === lru.id);
      if (!modes.length) continue;
      const m = modes[this.rng.int(modes.length)]!;
      this.inject(m.id, m.instances[this.rng.int(m.instances.length)]);
    }
  }

  snapshot(): number[] {
    const out = [this.mtbfScale];
    for (const f of this.faults) out.push(+f.active, +f.detected, f.timer, f.at);
    const m = this.maint;
    out.push(m ? this.faults.findIndex((f) => f.key === m.key) : -1, m ? m.left : 0, m ? m.total : 0, m ? SRC.indexOf(m.src) : 0, this.swaps, ...this.kit, ...this.depot);
    return out;
  }

  restore(a: readonly number[]): void {
    let k = 0;
    this.mtbfScale = a[k++]!;
    for (const f of this.faults) { f.active = !!a[k++]; f.detected = !!a[k++]; f.timer = a[k++]!; f.at = a[k++]!; }
    const fi = a[k++]!, left = a[k++]!, total = a[k++]!, src = SRC[a[k++]!] ?? 'none';
    const f = fi >= 0 ? this.faults[fi] : undefined;
    this.maint = f ? { key: f.key, lru: f.mode.lru, inst: f.inst, left, total, src } : null;
    this.swaps = a[k++]!;
    for (let i = 0; i < LRUS.length; i++) this.kit[i] = a[k++]!;
    for (let i = 0; i < LRUS.length; i++) this.depot[i] = a[k++]!;
  }
}
