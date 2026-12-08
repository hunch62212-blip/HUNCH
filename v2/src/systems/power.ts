// Rover electrical system: a 150 kWh, 400 V LFP pack of four parallel strings behind contactors, the load bus with
// survival shedding, the keep-alive solar blanket, and an energy ledger that balances to the joule
// (stored0 + sources - loads - pack losses = stored; tests/fast/systems.test.ts).
import type { Bus } from '../core/bus.ts';
import type { SimEvents } from '../core/events.ts';
import { MI } from '../params/mission.ts';
import { BAT, DOCKP, LOAD, POWER_DERIVED } from '../params/power.ts';

export const LOAD_IDS = ['drive', 'avionics', 'lidar', 'camera', 'comms', 'lift', 'arm', 'heaters'] as const;
export type LoadId = (typeof LOAD_IDS)[number];
export const LD: { readonly [K in LoadId]: number } = { drive: 0, avionics: 1, lidar: 2, camera: 3, comms: 4, lift: 5, arm: 6, heaters: 7 };
export const SOURCE_IDS = ['dock', 'solar', 'regen'] as const;
export type SourceId = (typeof SOURCE_IDS)[number];
export const SRC_I: { readonly [K in SourceId]: number } = { dock: 0, solar: 1, regen: 2 };

const NS = BAT.strings;
const CS = POWER_DERIVED.stringCapacity.value;

/** LFP cell open-circuit voltage at a state of charge (linear in the V1 table). */
export function ocvCell(soc: number): number {
  const t = BAT.ocv;
  if (soc <= t[0]![0]) return t[0]![1];
  for (let i = 1; i < t.length; i++) {
    const a = t[i - 1]!, b = t[i]!;
    if (soc <= b[0]) return a[1] + ((b[1] - a[1]) * (soc - a[0])) / (b[0] - a[0]);
  }
  return t[t.length - 1]![1];
}
const OCV_NOM = 3.3;

/** Charge acceptance taper: constant current to 80 % SOC, then down to 8 % of it at full (V1 powerDock.js). */
export const chargeTaper = (soc: number): number => (soc < 0.8 ? 1 : Math.max(0.08, 1 - ((soc - 0.8) / 0.2) * 0.92));

export class Battery {
  /** chemical energy per string (J, at open-circuit voltage) */
  readonly E = new Float64Array(NS).fill(BAT.socInit * CS);
  readonly closed = new Uint8Array(NS).fill(1);
  /** pack temperature (K), written by the thermal model */
  T = 293.15;
  /** last tick: terminal voltage, current (+ discharge), resistance, heat (W) */
  V = BAT.nominalV; I = 0; R = BAT.internalR; heatW = 0;
  overload = false;
  /** dock charge cycle running: set at chargeStartSoc, cleared at chargeTargetSoc */
  charging = false;

  nClosed(): number { let n = 0; for (let i = 0; i < NS; i++) n += this.closed[i]!; return n; }
  /** stored energy in all strings (J) */
  stored(): number { let e = 0; for (let i = 0; i < NS; i++) e += this.E[i]!; return e; }
  /** energy reachable through closed contactors (J) */
  available(): number { let e = 0; for (let i = 0; i < NS; i++) if (this.closed[i]) e += this.E[i]!; return e; }
  /** state of charge of the closed strings (0 with every contactor open) */
  soc(): number { const n = this.nClosed(); return n ? this.available() / (n * CS) : 0; }

  resistance(): number {
    const n = this.nClosed();
    return n ? ((BAT.internalR * NS) / n) * (1 + BAT.coldRperK * Math.max(0, BAT.coldRref - this.T)) : Infinity;
  }

  /** Terminal power the pack takes right now (W). The dock waits for a charge cycle; regen and the blanket do not. */
  chargeAcceptW(dock = true): number {
    const n = this.nClosed();
    if (!n || this.T < BAT.chargeMinT) return 0;
    const soc = this.soc();
    if (soc >= BAT.chargeTargetSoc || (dock && !this.charging && soc > BAT.chargeStartSoc)) return 0;
    return Math.min(DOCKP.roverDockMaxW * (n / NS), DOCKP.chargeCRate * ((n * CS) / 3600) * chargeTaper(soc))
      * Math.min(1, (BAT.chargeTargetSoc - soc) / 0.005); // ease into the limit so long time steps do not overshoot it
  }

  /**
   * Moves `netW` (W at the terminals, + discharge) through the closed strings for dt seconds. Returns the energy lost
   * in the pack (J): I^2 R heat plus the coulombic loss on charge. `clamp` receives any energy that could not be taken
   * or stored because a string hit empty or full (zero in normal use).
   */
  step(dt: number, netW: number, out: { loss: number; clamp: number }): void {
    out.loss = 0; out.clamp = 0;
    const n = this.nClosed();
    if (!n) { this.V = 0; this.I = 0; this.heatW = 0; out.clamp = -netW * dt; return; }
    const voc = (BAT.nominalV * ocvCell(this.soc())) / OCV_NOM;
    const R = this.resistance();
    this.R = R;
    let dE: number; // change in chemical energy (J)
    if (netW >= 0) {
      this.overload = netW > (BAT.maxDischargeW * n) / NS;
      const disc = voc * voc - 4 * R * netW;
      const I = disc > 0 ? (voc - Math.sqrt(disc)) / (2 * R) : voc / (2 * R);
      const heat = I * I * R;
      this.I = I; this.V = I > 0 ? netW / I : voc; this.heatW = heat;
      dE = -(netW + heat) * dt;
      out.loss = heat * dt;
    } else {
      this.overload = false;
      const pin = -netW;
      const I = (-voc + Math.sqrt(voc * voc + 4 * R * pin)) / (2 * R);
      const heat = I * I * R;
      this.I = -I; this.V = voc + I * R; this.heatW = heat;
      const gain = (pin - heat) * BAT.coulombEff;
      dE = gain * dt;
      out.loss = (pin - gain) * dt;
    }
    const per = dE / n;
    for (let i = 0; i < NS; i++) {
      if (!this.closed[i]) continue;
      const e = this.E[i]! + per;
      const c = e < 0 ? e : e > CS ? e - CS : 0;
      this.E[i] = e - c;
      out.clamp += c;
    }
  }
}

export type SurvivalCmd = 'auto' | 'on' | 'off';

export class PowerSystem {
  readonly bat = new Battery();
  /** load demand this tick (W), indexed by LD; drive may be negative (regeneration) */
  readonly loadW = new Float64Array(LOAD_IDS.length);
  /** sources taken this tick (W), indexed by SRC_I */
  readonly srcW = new Float64Array(SOURCE_IDS.length);
  /** ledger: J to each load, J from each source, J lost in the pack, J clamped */
  readonly outJ = new Float64Array(LOAD_IDS.length);
  readonly inJ = new Float64Array(SOURCE_IDS.length);
  lossJ = 0; clampJ = 0;
  stored0: number;
  /** keep-alive blanket: commanded deployed, deploy fraction 0..1, available W */
  arrayCmd = false; arrayDeploy = 0; arrayW = 0;
  survivalCmd: SurvivalCmd = 'auto';
  survival = false; low = false; depleted = false;
  /** regeneration above what the pack and loads take is burned in the hub brakes (W, for the HUD) */
  dumpW = 0;
  private readonly res = { loss: 0, clamp: 0 };
  private readonly bus: Bus<SimEvents> | null;

  constructor(bus: Bus<SimEvents> | null = null) { this.bus = bus; this.stored0 = this.bat.stored(); }

  /** Terminal power the rover can take from an external source this tick: loads plus charge acceptance (W). */
  room(): number {
    let L = 0;
    for (let i = 0; i < this.loadW.length; i++) L += i === LD.drive ? Math.max(0, this.loadW[i]!) : this.loadW[i]!;
    return L + this.bat.chargeAcceptW();
  }

  setContactor(i: number, closed: boolean, why: string): void {
    if (i < 0 || i >= NS || !!this.bat.closed[i] === closed) return;
    this.bat.closed[i] = closed ? 1 : 0;
    this.bus?.emit('power', { kind: 'contactor', detail: `string ${i + 1} ${closed ? 'closed' : 'open'}: ${why}` });
  }

  /** Blanket output for a sun flux on a sun-facing panel (W/m^2). */
  solarAvail(dt: number, fluxVert: number): number {
    const rate = dt / LOAD.keepAliveDeployS;
    this.arrayDeploy = this.arrayCmd ? Math.min(1, this.arrayDeploy + rate) : Math.max(0, this.arrayDeploy - rate);
    this.arrayW = this.arrayDeploy >= 1 ? LOAD.keepAliveArea * LOAD.keepAliveEff * LOAD.keepAliveDerate * fluxVert : 0;
    return this.arrayW;
  }

  /** One tick: loadW must be filled; dockW is what the dock delivers (<= room()); solarW what the blanket offers. */
  step(dt: number, dockW: number, solarW: number): void {
    const lw = this.loadW;
    const regen = lw[LD.drive]! < 0 ? -lw[LD.drive]! : 0;
    if (regen) lw[LD.drive] = 0;
    let L = 0;
    for (let i = 0; i < lw.length; i++) L += lw[i]!;
    const room = L + this.bat.chargeAcceptW();
    const dockIn = Math.min(dockW, room), free = L + this.bat.chargeAcceptW(false);
    const regenIn = Math.min(regen, Math.max(0, free - dockIn));
    const solarIn = Math.min(solarW, Math.max(0, free - dockIn - regenIn));
    this.dumpW = regen - regenIn;
    const s = this.srcW;
    s[SRC_I.dock] = dockIn; s[SRC_I.solar] = solarIn; s[SRC_I.regen] = regenIn;
    this.bat.step(dt, L - dockIn - regenIn - solarIn, this.res);
    for (let i = 0; i < lw.length; i++) this.outJ[i] += lw[i]! * dt;
    for (let i = 0; i < s.length; i++) this.inJ[i] += s[i]! * dt;
    this.lossJ += this.res.loss;
    this.clampJ += this.res.clamp;
    this.updateModes();
  }

  private updateModes(): void {
    const soc = this.bat.soc();
    if (soc <= BAT.chargeStartSoc) this.bat.charging = true;
    else if (soc >= BAT.chargeTargetSoc - 0.001) this.bat.charging = false;
    const want = this.survivalCmd === 'on' ? true : this.survivalCmd === 'off' ? false
      : this.survival ? soc < BAT.survivalExit : soc < BAT.survivalEnter;
    if (want !== this.survival) {
      this.survival = want;
      this.bus?.emit('power', { kind: 'survival', detail: `${want ? 'enter' : 'exit'} survival at ${(soc * 100).toFixed(1)} % SOC` });
    }
    const low = this.low ? soc < MI.reserveSoc + 0.02 : soc < MI.reserveSoc;
    if (low !== this.low) {
      this.low = low;
      this.bus?.emit('power', { kind: low ? 'low' : 'restored', detail: `SOC ${(soc * 100).toFixed(1)} %` });
    }
    this.depleted = soc < BAT.depleted;
  }

  /** Ledger residual (J): stored0 + sources - loads - losses - clamp - stored. Zero to rounding. clamp is the
   * chemical change a string could not make (empty or full, or no string closed). */
  balance(): number {
    let e = this.stored0;
    for (let i = 0; i < this.inJ.length; i++) e += this.inJ[i]!;
    for (let i = 0; i < this.outJ.length; i++) e -= this.outJ[i]!;
    return e - this.lossJ - this.clampJ - this.bat.stored();
  }

  snapshot(): number[] {
    const b = this.bat;
    return [...b.E, ...b.closed, b.T, b.V, b.I, b.R, b.heatW, +b.overload, ...this.loadW, ...this.srcW, ...this.outJ, ...this.inJ,
      this.lossJ, this.clampJ, this.stored0, +this.arrayCmd, this.arrayDeploy, this.arrayW,
      ['auto', 'on', 'off'].indexOf(this.survivalCmd), +this.survival, +this.low, +this.depleted, this.dumpW, +b.charging];
  }

  restore(a: readonly number[]): void {
    let k = 0;
    const b = this.bat, next = (): number => a[k++]!;
    for (let i = 0; i < NS; i++) b.E[i] = next();
    for (let i = 0; i < NS; i++) b.closed[i] = next();
    b.T = next(); b.V = next(); b.I = next(); b.R = next(); b.heatW = next(); b.overload = !!next();
    for (const arr of [this.loadW, this.srcW, this.outJ, this.inJ]) for (let i = 0; i < arr.length; i++) arr[i] = next();
    this.lossJ = next(); this.clampJ = next(); this.stored0 = next();
    this.arrayCmd = !!next(); this.arrayDeploy = next(); this.arrayW = next();
    this.survivalCmd = (['auto', 'on', 'off'] as const)[next()] ?? 'auto';
    this.survival = !!next(); this.low = !!next(); this.depleted = !!next(); this.dumpW = next(); b.charging = !!next();
  }
}

export interface NightPlan {
  /** seconds to drive to the dock, seconds of daylight left after that and the margin */
  driveS: number; spareS: number;
  /** J needed to survive the night in survival mode and J above the survival floor */
  nightJ: number; availJ: number;
  survivable: boolean;
  action: 'continue' | 'return-to-dock' | 'stranded-survival';
}

/**
 * Night planning for the executive: keep working, head for the dock now, or (if the dock cannot be reached before
 * sunset) the stranded contingency: stop, deploy the keep-alive blanket, enter survival and ride out the night.
 */
export function nightPlan(o: { energyJ: number; capJ: number; distToDock: number; speed: number; toSunset: number; nightS: number;
  marginS: number; survivalW?: number; }): NightPlan {
  const driveS = o.speed > 0 ? o.distToDock / o.speed : Infinity;
  const spareS = o.toSunset - driveS - o.marginS;
  const nightJ = (o.survivalW ?? POWER_DERIVED.survivalNightJ.value / (354 * 3600)) * o.nightS;
  const availJ = o.energyJ - BAT.survivalEnter * o.capJ;
  const action = spareS > 0 ? 'continue' : o.toSunset >= driveS ? 'return-to-dock' : 'stranded-survival';
  return { driveS, spareS, nightJ, availJ, survivable: availJ >= nightJ, action };
}
