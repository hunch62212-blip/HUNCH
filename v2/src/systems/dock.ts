// Power dock beside the habitat: two sun-tracking array masts charge a battery bank by day; a self-aligning wireless coupler
// in the shed floor (no exposed contacts for dust to foul) charges a parked rover and, through the night, carries the rover's bus so its own pack stays full (night park).
// The dock is specified in prototype units (V1 POWER_DOCK) and coupled to the full-scale rover by SCALE.packRatio,
// the ratio of the two packs' energies, so every dock power and energy below is prototype value x packRatio.
import type { Bus } from '../core/bus.ts';
import type { SimEvents } from '../core/events.ts';
import { DOCKP } from '../params/power.ts';
import { S } from '../params/scale.ts';
import type { SunState } from './sun.ts';

const K = S.packRatio;

export class PowerDock {
  /** bank energy and capacity (J, full-scale equivalent) */
  readonly bankCap = DOCKP.bankWh * 3600 * K;
  bank = this.bankCap;
  /** bank vault temperature (K, prototype vault) */
  vaultT = DOCKP.vaultSet;
  /** last tick (W, full-scale): array output, dock hotel + vault heater, link input, delivered to the rover */
  solarW = 0; hotelW = 0; linkInW = 0; deliveredW = 0; bankW = 0; curtailW = 0;
  /** coupler mated (rover parked within tolerance), link efficiency, coupler healthy */
  coupled = false; eff = 0; couplerOk = true;
  /** coupler engage progress 0..1: lid, XY stage and column; power flows only at 1 */
  align = 0;
  night = false; bankLow = false;
  /** the bank could not carry the dock hotel load (dock browned out) */
  dark = false;
  /** dock ledger (J): solar in, hotel, link input, curtailed, bank losses */
  readonly led = { solar: 0, hotel: 0, link: 0, curtail: 0, loss: 0, bank0: this.bankCap };
  private readonly bus: Bus<SimEvents> | null;

  constructor(bus: Bus<SimEvents> | null = null) { this.bus = bus; }

  bankSoc(): number { return this.bank / this.bankCap; }

  /** Rover parked with its coupler `offset` metres from the pad coupler (Infinity when not on the pad). */
  linkLimit(offset: number, dt: number): number {
    const u = offset / DOCKP.couplerTol, inReach = this.couplerOk && u <= 1;
    this.align = inReach ? Math.min(1, this.align + dt / DOCKP.engageS) : 0;
    this.coupled = inReach && this.align >= 1;
    this.eff = this.coupled ? DOCKP.linkEff * (1 - DOCKP.linkOffsetLoss * u * u) : 0;
    return this.coupled ? DOCKP.linkMaxW * K * this.eff : 0;
  }

  /**
   * One tick. `room` is what the rover can take (bus load + charge acceptance, W); `busW` the part that is its bus
   * load. Returns the power delivered to the rover (W).
   */
  step(dt: number, sun: SunState, offset: number, room: number, busW: number): number {
    const prevNight = this.night;
    this.solarW = DOCKP.masts * DOCKP.panelArea * DOCKP.cellEff * DOCKP.arrayDerate * DOCKP.mpptEff * sun.fluxVert * K;
    this.night = this.solarW < DOCKP.nightSolarW * K;
    if (this.night !== prevNight) this.bus?.emit('log', { level: 'info', text: `power dock: ${this.night ? 'night' : 'day'} policy` });
    // bank vault (prototype units): heater + RHU against the bermed sink
    const sink = this.night ? DOCKP.vaultSinkNight : DOCKP.vaultSinkDay;
    const heater = Math.min(DOCKP.vaultHeaterMaxW, Math.max(0, DOCKP.vaultHeaterGain * (DOCKP.vaultSet - this.vaultT)));
    this.vaultT += ((heater + DOCKP.vaultRhuW - DOCKP.vaultG * (this.vaultT - sink)) * dt) / DOCKP.vaultC;
    const hotelDemand = (DOCKP.hotelW + DOCKP.padStandbyW + heater) * K;
    // what may go to the rover: by day everything it takes; by night the bus load always (night park), charging only
    // while the bank is above its night reserve
    const limit = this.linkLimit(offset, dt);
    const soc = this.bankSoc();
    let want = 0;
    if (this.coupled) {
      const charge = Math.max(0, room - busW);
      want = Math.min(this.night ? busW + (soc > DOCKP.nightReserveSoc ? charge : 0) : room, limit);
    }
    // the dock's own hotel load comes first (the bank may run it to empty); the rover link takes the array output
    // left over, then the bank down to its floor; any array surplus charges the bank, the rest is curtailed
    const rate = DOCKP.bankMaxDischargeW * K;
    const bankAll = Math.min(rate, (this.bank * DOCKP.bankEff) / dt);
    const bankRover = Math.min(rate, Math.max(0, ((this.bank - DOCKP.bankFloor * this.bankCap) * DOCKP.bankEff) / dt));
    const sunHotel = Math.min(this.solarW, hotelDemand);
    const bankHotel = Math.min(hotelDemand - sunHotel, bankAll);
    this.hotelW = sunHotel + bankHotel;
    this.dark = this.hotelW < hotelDemand - 1e-9;
    const sunLeft = this.solarW - sunHotel;
    const linkWant = this.eff > 0 ? want / this.eff : 0;
    const sunLink = Math.min(sunLeft, linkWant);
    const bankLink = Math.min(linkWant - sunLink, Math.max(0, Math.min(bankRover, rate - bankHotel)));
    this.linkInW = sunLink + bankLink;
    const delivered = this.linkInW * this.eff;
    this.deliveredW = delivered;
    const surplus = sunLeft - sunLink;
    const toBank = Math.min(surplus, DOCKP.bankMaxChargeW * K, Math.max(0, (this.bankCap - this.bank) / (DOCKP.bankEff * dt)));
    const fromBank = bankHotel + bankLink;
    this.bank = Math.max(0, this.bank + (toBank * DOCKP.bankEff - fromBank / DOCKP.bankEff) * dt);
    this.bankW = toBank - fromBank;
    this.curtailW = surplus - toBank;
    const L = this.led;
    L.solar += this.solarW * dt; L.hotel += this.hotelW * dt; L.link += this.linkInW * dt; L.curtail += this.curtailW * dt;
    L.loss += (toBank * (1 - DOCKP.bankEff) + fromBank * (1 / DOCKP.bankEff - 1)) * dt;
    const low = this.bankLow ? soc < DOCKP.nightReserveSoc + 0.05 : soc < DOCKP.nightReserveSoc;
    if (low !== this.bankLow) {
      this.bankLow = low;
      if (low) this.bus?.emit('dock', { kind: 'bank-low', detail: `bank ${(soc * 100).toFixed(0)} %` });
    }
    return delivered;
  }

  /** Dock ledger residual (J): bank0 + solar - hotel - link - curtail - loss - bank. */
  balance(): number {
    const L = this.led;
    return L.bank0 + L.solar - L.hotel - L.link - L.curtail - L.loss - this.bank;
  }

  snapshot(): number[] {
    const L = this.led;
    return [this.bank, this.vaultT, this.solarW, this.hotelW, this.linkInW, this.deliveredW, this.bankW, this.curtailW, +this.coupled, this.eff,
      +this.couplerOk, +this.night, +this.bankLow, +this.dark, L.solar, L.hotel, L.link, L.curtail, L.loss, L.bank0, this.align];
  }

  restore(a: readonly number[]): void {
    let k = 0;
    const n = (): number => a[k++]!;
    this.bank = n(); this.vaultT = n(); this.solarW = n(); this.hotelW = n(); this.linkInW = n(); this.deliveredW = n(); this.bankW = n();
    this.curtailW = n(); this.coupled = !!n(); this.eff = n(); this.couplerOk = !!n(); this.night = !!n(); this.bankLow = !!n(); this.dark = !!n();
    const L = this.led;
    L.solar = n(); L.hotel = n(); L.link = n(); L.curtail = n(); L.loss = n(); L.bank0 = n(); this.align = n();
  }
}
