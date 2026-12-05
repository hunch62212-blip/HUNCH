// Thermal brain: lumped nodes for the avionics vault, the battery, the four hub motors and the camera / vision box (node id 'lidar' kept for logs).
// Louvered radiators (vault, battery), variable-emittance hub coatings, thermostatic heaters. Radiators see half sky
// (about 0 K) and half regolith; the regolith temperature follows the sun between ENV.sinkNightK and ENV.sinkDayK.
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
  private readonly bus: Bus<SimEvents> | null;

  constructor(bus: Bus<SimEvents> | null = null) { this.bus = bus; }

  heaterTotal(): number { let w = 0; for (let i = 0; i < NN; i++) w += this.heaterW[i]!; return w; }

  /** Drive derate for a hub (0..1): full torque until 20 K below the winding limit. */
  hubDerate(i: number): number { return Math.min(1, Math.max(0, (TH.hubHot - this.T[NH + i]!) / 20)); }

  step(dt: number, sun: SunState, dayS: number): void {
    const target = ENV.sinkNightK + (ENV.sinkDayK - ENV.sinkNightK) * sun.frac;
    this.Tg += (target - this.Tg) * Math.min(1, dt / (0.02 * dayS));
    const sink4 = (1 - SKY) * this.Tg ** 4;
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
        const solar = i === NV || i === NB ? TH.solarAbsorb * AREA[i]! * sun.fluxHoriz : 0;
        const qr = TH.sigma * f * AREA[i]! * (T ** 4 - sink4) + LEAK[i]! * (T - this.Tg);
        this.T[i] = T + ((this.Q[i]! + hw + solar - qr) * h) / C[i]!;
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

  snapshot(): number[] { return [...this.T, ...this.heaterW, ...this.rad, ...this.Q, ...this.heaterOk, ...this.louverStuck, ...this.hot, ...this.bang, this.Tg, +this.survival]; }

  restore(a: readonly number[]): void {
    let k = 0;
    for (const arr of [this.T, this.heaterW, this.rad, this.Q, this.heaterOk, this.louverStuck, this.hot, this.bang]) for (let i = 0; i < NN; i++) arr[i] = a[k++]!;
    this.Tg = a[k++]!; this.survival = !!a[k++];
  }
}
