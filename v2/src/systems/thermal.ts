// Thermal brain: lumped nodes for the avionics vault, the battery, the four hub motors and the camera / vision box (node id 'lidar' kept for logs).
// Louvered radiators (vault, battery), variable-emittance hub coatings, thermostatic heaters. Radiators see half sky
// (about 0 K) and half regolith; the regolith temperature follows the sun between ENV.sinkNightK and ENV.sinkDayK.
// The vault and battery radiators sit under hinged MLI dust covers (Apollo LRV practice): shut while driving, so
// wheel-thrown dust stays off, and opened at stops or when a node runs hot. While they are shut a wax heat sink in the
// vault melts and soaks up the electronics heat; at the next stop it refreezes. Dust on a radiator raises its solar
// absorptance; an electrodynamic dust shield cycle lifts most of it off. Closed covers also cut the night heat leak.
import type { Bus } from '../core/bus.ts';
import type { SimEvents } from '../core/events.ts';
import { ENV } from '../params/env.ts';
import { TH } from '../params/thermal.ts';
import type { SunState } from './sun.ts';

export const NODES = ['vault', 'battery', 'hubFL', 'hubFR', 'hubRL', 'hubRR', 'lidar'] as const;
export type NodeId = (typeof NODES)[number];
export const NV = 0, NB = 1, NH = 2, NL = 6;
const NN = NODES.length;

const C = [TH.vaultC, TH.batC, TH.hubC, TH.hubC, TH.hubC, TH.hubC, TH.lidarC];
const AREA = [TH.vaultRadArea, TH.batRadArea, TH.hubRadArea, TH.hubRadArea, TH.hubRadArea, TH.hubRadArea, TH.lidarRadArea];
const LEAK = [TH.vaultLeak, TH.batLeak, 0, 0, 0, 0, 0];
const HEAT_MAX = [TH.vaultHeaterMax, TH.batHeaterMax, TH.hubHeaterW, TH.hubHeaterW, TH.hubHeaterW, TH.hubHeaterW, TH.lidarHeaterW];
const HOT = [TH.vaultHot, TH.batHot, TH.hubHot, TH.hubHot, TH.hubHot, TH.hubHot, Infinity];
/** bang-bang heater set points (hubs, camera box): on below, off above set + hyst */
const BANG = [NaN, NaN, TH.hubFreeze + TH.hubHyst, TH.hubFreeze + TH.hubHyst, TH.hubFreeze + TH.hubHyst, TH.hubFreeze + TH.hubHyst,
  TH.lidarMin + TH.hubHyst];
const SKY = ENV.skyViewFraction;

export const COVER_MODES = ['auto', 'open', 'closed'] as const;
export type CoverMode = (typeof COVER_MODES)[number];
/** radiators that carry dust and sit under the covers: vault side panels, battery top panel */
export const RADS = ['vault', 'battery'] as const;

const louverFrac = (T: number, open: number, full: number): number =>
  TH.louverMin + (1 - TH.louverMin) * Math.min(1, Math.max(0, (T - open) / (full - open)));

export class Thermal {
  readonly T = new Float64Array(NN).fill(TH.initT);
  /** heater power per node (W) and the radiator factor (louver opening or hub emittance) */
  readonly heaterW = new Float64Array(NN);
  readonly rad = new Float64Array(NN);
  /** internal heat per node (W), written by the systems step before step() */
  readonly Q = new Float64Array(NN);
  /** fault hooks: heater failed; louver stuck at a fraction, or a hub radiator stuck at an emittance (NaN = free) */
  readonly heaterOk = new Uint8Array(NN).fill(1);
  readonly louverStuck = new Float64Array(NN).fill(NaN);
  readonly hot = new Uint8Array(NN);
  private readonly bang = new Uint8Array(NN);
  /** regolith (radiator sink) temperature, K */
  Tg = ENV.sinkDayK;
  survival = false;
  /** dust cover position (0 shut .. 1 open), the auto policy's target, the mode (index in COVER_MODES) and a fault
   *  hook: cover drive stuck at a position (NaN = free) */
  cover = 0; coverWant = 0; coverMode = 0; coverStuck = NaN;
  /** dust cover fraction on the vault and battery radiators */
  readonly dust = new Float64Array(RADS.length);
  /** vault wax heat sink: melted fraction */
  wax = 0;
  /** louver opening (0..1) of the vault and battery radiators, last step (readout only) */
  readonly louver = new Float64Array(RADS.length);
  /** seconds left in a dust shield cleaning cycle (0 = idle); cycles run */
  eds = 0; edsRuns = 0;
  /** the rover is driving; seconds it has stood still */
  moving = false; still = 0;
  private ds = 0;
  private readonly bus: Bus<SimEvents> | null;

  constructor(bus: Bus<SimEvents> | null = null) { this.bus = bus; }

  heaterTotal(): number { let w = 0; for (let i = 0; i < NN; i++) w += this.heaterW[i]!; return w; }

  /** Dust shield drive power (W) while a cycle runs with the covers open. */
  edsPower(): number { return this.eds > 0 && this.cover > 0.9 ? TH.edsW : 0; }

  /** Rover motion since the last step: distance (m) and whether it is driving. */
  motion(ds: number, moving: boolean): void { this.ds += ds; this.moving = moving; }

  /** Operator cover mode. Refused while the cover drive is failed (the covers stay where the fault left them). */
  setCovers(mode: CoverMode): { accepted: boolean; reason: string } {
    if (!Number.isNaN(this.coverStuck)) return { accepted: false, reason: `the cover drive is failed (covers ${this.coverStuck ? 'latched open by the spring release' : 'stuck shut'}): swap the DCV unit first` };
    this.coverMode = Math.max(0, COVER_MODES.indexOf(mode));
    return { accepted: true, reason: `radiator covers ${mode}` };
  }

  /** Start a dust shield cycle (the covers open for it unless they are forced shut). */
  startEds(): { accepted: boolean; reason: string } {
    if (this.eds > 0) return { accepted: false, reason: 'a dust shield cycle is already running' };
    if (this.coverStuck === 0) return { accepted: false, reason: 'the covers are stuck shut (cover drive failed)' };
    if (COVER_MODES[this.coverMode] === 'closed' && Number.isNaN(this.coverStuck)) return { accepted: false, reason: 'radiator covers are forced shut: set them to auto or open first' };
    this.eds = TH.edsS;
    return { accepted: true, reason: `dust shield cycle started (${TH.edsS} s, ${TH.edsW} W)` };
  }

  /** Auto cover policy and the cover drive, dust pick-up and the dust shield, once per step. */
  private covers(dt: number): void {
    const Tv = this.T[NV]!, Tb = this.T[NB]!;
    this.still = this.moving ? 0 : this.still + dt;
    const stop = this.still >= TH.coverStill;
    let want = this.coverWant;
    if (stop) {
      // at a stop: open to dump heat (and refreeze the wax) or for a cleaning cycle; shut again once cool, which also
      // keeps the night heat leak down
      if (Tv > TH.vaultLouverOpen + 2 || Tb > TH.batLouverOpen + 2 || this.eds > 0) want = 1;
      else if (Tv < TH.vaultLouverOpen - 2 && Tb < TH.batLouverOpen - 2) want = 0;
    } else if (Tv > TH.vaultLouverFull || Tb > TH.batLouverFull) want = 1; // driving: open only when running hot
    else if (Tv < TH.waxMelt - 3 && Tb < TH.batLouverOpen) want = 0;
    this.coverWant = want;
    const mode = COVER_MODES[this.coverMode];
    const target = mode === 'open' ? 1 : mode === 'closed' ? 0 : want;
    if (Number.isNaN(this.coverStuck)) {
      const step = dt / TH.coverStroke;
      this.cover = target > this.cover ? Math.min(target, this.cover + step) : Math.max(target, this.cover - step);
    } else this.cover = this.coverStuck;
    // wheel-thrown dust: mostly on open radiators, a little past the cover seals
    if (this.ds > 0) {
      const k = TH.dustPerM * this.ds * (this.cover + (1 - this.cover) * TH.dustClosed);
      this.dust[0] = this.dust[0]! + (1 - this.dust[0]!) * Math.min(1, k);
      this.dust[1] = this.dust[1]! + (1 - this.dust[1]!) * Math.min(1, k * TH.dustTop);
      this.ds = 0;
    }
    // dust shield: auto at a stop once a radiator is dusty; the cycle counts only with the covers open
    if (this.eds === 0 && stop && this.cover > 0.9 && Math.max(this.dust[0]!, this.dust[1]!) > TH.edsAutoAt) this.eds = TH.edsS;
    if (this.eds > 0 && this.cover > 0.9) {
      this.eds = Math.max(0, this.eds - dt);
      if (this.eds === 0) {
        this.edsRuns++;
        for (let r = 0; r < RADS.length; r++) {
          const d = this.dust[r]!;
          if (d > TH.edsFloor) this.dust[r] = TH.edsFloor + (d - TH.edsFloor) * (1 - TH.edsRemove);
        }
      }
    }
  }

  /** Drive derate for a hub (0..1): full torque until 20 K below the winding limit. */
  hubDerate(i: number): number { return Math.min(1, Math.max(0, (TH.hubHot - this.T[NH + i]!) / 20)); }

  step(dt: number, sun: SunState, dayS: number): void {
    const target = ENV.sinkNightK + (ENV.sinkDayK - ENV.sinkNightK) * sun.frac;
    this.Tg += (target - this.Tg) * Math.min(1, dt / (0.02 * dayS));
    const sink4 = (1 - SKY) * this.Tg ** 4;
    this.covers(dt);
    // covers and dust on the vault and battery radiators: emittance and solar absorptance
    const cv = this.cover, lat = TH.waxMass * TH.waxLatent;
    // substeps: explicit Euler stays well inside its stability limit (C / G > 1000 s for every node)
    const n = Math.max(1, Math.ceil(dt / 60)), h = dt / n;
    for (let s = 0; s < n; s++) {
      for (let i = 0; i < NN; i++) {
        const T = this.T[i]!;
        let f: number;
        if (i === NV) f = louverFrac(T, TH.vaultLouverOpen, TH.vaultLouverFull) * TH.vaultEmis;
        else if (i === NB) f = louverFrac(T, TH.batLouverOpen, TH.batLouverFull) * TH.vaultEmis;
        else if (i === NL) f = TH.vaultEmis;
        else f = TH.hubEmisCold + (TH.hubEmisHot - TH.hubEmisCold) * Math.min(1, Math.max(0, (T - TH.hubSwitchLo) / (TH.hubSwitchHi - TH.hubSwitchLo)));
        const stuck = this.louverStuck[i]!;
        if (!Number.isNaN(stuck)) f = i === NV || i === NB ? stuck * TH.vaultEmis : stuck; // louver stuck, or a hub coating degraded
        let absorb = 0;
        if (i === NV || i === NB) {
          const d = this.dust[i === NV ? 0 : 1]!;
          this.louver[i === NV ? 0 : 1] = f / TH.vaultEmis;
          f *= (TH.vaultEmis + (TH.dustEmis - TH.vaultEmis) * d) / TH.vaultEmis;
          f = TH.coverEmis + (f - TH.coverEmis) * cv;
          absorb = (TH.solarAbsorb + (TH.dustAbsorb - TH.solarAbsorb) * d) * cv;
        }
        this.rad[i] = f;
        // heaters
        let hw = 0;
        if (this.heaterOk[i]) {
          if (i === NV || i === NB) {
            const set = i === NV ? (this.survival ? TH.vaultSurvivalSet : TH.vaultSet) : (this.survival ? TH.batSurvivalSet : TH.batSet);
            hw = Math.min(HEAT_MAX[i]!, Math.max(0, TH.heaterGain * (set - T)));
          } else {
            const on = this.bang[i] ? T < BANG[i]! + TH.hubHyst : T < BANG[i]!;
            this.bang[i] = on ? 1 : 0;
            hw = on ? HEAT_MAX[i]! : 0;
          }
        }
        this.heaterW[i] = hw;
        const solar = absorb * AREA[i]! * sun.fluxHoriz;
        const qr = TH.sigma * f * AREA[i]! * (T ** 4 - sink4) + LEAK[i]! * (T - this.Tg);
        let e = (this.Q[i]! + hw + solar - qr) * h;
        if (i === NV && lat > 0) {
          // wax heat sink: sensible heat up to the melting point, then latent heat until it has all melted (or frozen)
          const Tm = TH.waxMelt, Cv = C[i]!;
          let Tn = T;
          if (e > 0) {
            if (Tn < Tm) { const to = (Tm - Tn) * Cv; if (e <= to) { Tn += e / Cv; e = 0; } else { e -= to; Tn = Tm; } }
            if (e > 0 && this.wax < 1) { const take = Math.min(e, (1 - this.wax) * lat); this.wax += take / lat; e -= take; }
          } else if (e < 0) {
            if (Tn > Tm) { const to = (Tn - Tm) * Cv; if (-e <= to) { Tn += e / Cv; e = 0; } else { e += to; Tn = Tm; } }
            if (e < 0 && this.wax > 0) { const give = Math.min(-e, this.wax * lat); this.wax -= give / lat; e += give; }
          }
          this.T[i] = Tn + e / Cv;
        } else this.T[i] = T + e / C[i]!;
      }
    }
    for (let i = 0; i < NN; i++) {
      const isHot = this.hot[i] ? this.T[i]! > HOT[i]! - 5 : this.T[i]! > HOT[i]!;
      if (isHot !== !!this.hot[i]) {
        this.hot[i] = isHot ? 1 : 0;
        this.bus?.emit('thermal', { kind: 'limit', detail: `${NODES[i]} ${isHot ? 'over' : 'back under'} ${(HOT[i]! - 273.15).toFixed(0)} C` });
      }
    }
  }

  snapshot(): number[] {
    return [...this.T, ...this.heaterW, ...this.rad, ...this.Q, ...this.heaterOk, ...this.louverStuck, ...this.hot, ...this.bang, this.Tg, +this.survival,
      this.cover, this.coverWant, this.coverMode, this.coverStuck, ...this.dust, this.wax, this.eds, this.edsRuns, +this.moving, this.still, this.ds];
  }

  restore(a: readonly number[]): void {
    let k = 0;
    for (const arr of [this.T, this.heaterW, this.rad, this.Q, this.heaterOk, this.louverStuck, this.hot, this.bang]) for (let i = 0; i < NN; i++) arr[i] = a[k++]!;
    this.Tg = a[k++]!; this.survival = !!a[k++];
    this.cover = a[k++]!; this.coverWant = a[k++]!; this.coverMode = a[k++]!; this.coverStuck = a[k++]!;
    for (let r = 0; r < RADS.length; r++) this.dust[r] = a[k++]!;
    this.wax = a[k++]!; this.eds = a[k++]!; this.edsRuns = a[k++]!; this.moving = !!a[k++]; this.still = a[k++]!; this.ds = a[k++]!;
  }
}
