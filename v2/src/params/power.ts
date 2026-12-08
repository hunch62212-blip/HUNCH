// Electrical power: rover pack, loads, keep-alive array and the power dock. Energies in J, powers in W.
import { assumed, cited, derived, SRC, vals } from './types.ts';
import { cToK, HOUR, KWH } from './units.ts';

export const BATTERY = {
  capacity: cited(150 * KWH, 'J', SRC.USER, '150 kWh pack'),
  nominalV: cited(400, 'V', SRC.USER),
  strings: cited(4, '-', SRC.SPEC, '4 x 37.5 kWh strings, each with contactors'),
  internalR: assumed(0.02, 'ohm', 'pack resistance at 20 C (V1)'),
  coldRperK: assumed(0.03, '1/K', 'R rises 3 %/K below coldRref (V1)'),
  coldRref: assumed(cToK(20), 'K', 'reference temperature of internalR'),
  coulombEff: assumed(0.995, '-', 'charge coulombic efficiency'),
  socInit: assumed(0.8, '-', 'state of charge at scenario start (the daily charge limit)'),
  chargeTargetSoc: assumed(0.8, '-', 'charging stops here to reduce cell wear'),
  chargeStartSoc: assumed(0.25, '-', 'the dock starts charging only once the pack has dropped to this (operator rule); then runs to chargeTargetSoc'),
  survivalEnter: assumed(0.06, '-', 'enter survival below this SoC (V1 FAILURES)'),
  survivalExit: assumed(0.3, '-', 'leave survival above this SoC (V1)'),
  depleted: assumed(0.005, '-', 'pack treated as empty'),
  maxDischargeW: assumed(120000, 'W', '0.8 C pack discharge limit'),
  chargeMinT: cited(cToK(0), 'K', 'LiFePO4 datasheets', 'no charge below 0 C (lithium plating)'),
  ocv: assumed([[0, 2.5], [0.05, 3.0], [0.1, 3.2], [0.2, 3.25], [0.5, 3.3], [0.8, 3.33], [0.9, 3.35], [1, 3.4]] as const, 'V/cell',
    'typical LiFePO4 rest OCV (V1 LFP_OCV); pack V = ocv x nominalV / 3.3'),
} as const;

export const LOADS = {
  avionics: assumed(900, 'W', 'FC A/B, PDU, IMU, drives idle (V1)'),
  lidar: assumed(12, 'W', 'hazard vision computer: depth from motion on the nose camera images (load id kept as lidar for the logs)'),
  camera: assumed(4, 'W', 'one nose camera head + three time-of-flight range sensors'),
  comms: assumed(90, 'W', 'surface-network radio'),
  driveIdlePerHub: assumed(8, 'W', 'motor controller idle per powered hub (V1 hub motorW)'),
  survivalVault: cited(60, 'W', SRC.V1, 'vault electronics left on in survival'),
  sleepAvionics: assumed(150, 'W', 'parked, FC in low-power mode (night park on the dock)'),
  keepAliveArea: assumed(12, 'm^2', 'emergency solar blanket (V1 KEEPALIVE)'),
  keepAliveEff: assumed(0.3, '-', 'triple-junction cells'),
  keepAliveDerate: assumed(0.77, '-', 'dust x temperature x MPPT'),
  keepAliveDeployS: assumed(90, 's', 'mast deploy time'),
} as const;

// Prototype dock (V1 POWER_DOCK, prototype units), coupled to the full-scale pack by SCALE.packRatio.
export const DOCK_POWER = {
  bankWh: cited(2400, 'Wh', SRC.USER, 'prototype bank nameplate 24 V 100 Ah'),
  bankFloor: assumed(0.1, '-', 'BMS low-voltage margin'),
  nightReserveSoc: derived(0.5, '-', '0.10 floor + 0.30 night + 0.10 margin (V1)'),
  bankEff: assumed(0.97, '-', 'bank efficiency each way'),
  bankMaxDischargeW: assumed(1200, 'W', '0.5 C BMS limit (prototype W)'),
  bankMaxChargeW: assumed(1200, 'W', '0.5 C (prototype W)'),
  hotelW: assumed(0.8, 'W', 'BMS + MPPT + controller sleep + beacon (prototype W)'),
  padStandbyW: assumed(0.5, 'W', 'inductive pilot while a rover is parked (prototype W)'),
  panelArea: assumed(0.2016, 'm^2', 'per mast, prototype 0.42 x 0.48 m wing (V1)'),
  masts: assumed(2, '-', 'azimuth-tracking vertical masts (VSAT-style)'),
  cellEff: cited(0.3, '-', 'Spectrolab XTJ-class datasheet', 'AM0 BOL'),
  arrayDerate: assumed(0.8, '-', 'dust 0.93 x temp 0.90 x wiring 0.97 x ageing 0.98'),
  mpptEff: assumed(0.96, '-', 'MPPT efficiency'),
  linkEff: assumed(0.92, '-', 'inductive DC-DC, self-centred head at a ~2 cm gap'),
  linkOffsetLoss: assumed(0.02, '-', 'efficiency loss at full park offset, quadratic (residual after the stage centres)'),
  engageS: assumed(8, 's', 'lid open, stage centres under the receiver, column rises (must stay under the 10 s park retry)'),
  linkMaxW: cited(125, 'W', 'WiBotic / Astrobotic UFPC 125 W', 'prototype W'),
  couplerTol: assumed(1.0, 'm', 'park offset the self-aligning stage can reach (V1 used 3 m)'),
  chargeCRate: cited(0.14, '1/h', SRC.V1DOCK, 'rover charge C-rate (same at both scales)'),
  roverDockMaxW: assumed(20000, 'W', 'full-scale charger cap (V1 dockMaxW)'),
  vaultC: assumed(25000, 'J/K', 'bank vault heat capacity'),
  vaultG: assumed(0.04, 'W/K', 'bermed MLI vault conductance'),
  vaultRhuW: assumed(1, 'W', 'radioisotope heater unit'),
  vaultSet: assumed(cToK(5), 'K', 'vault heater set point'),
  vaultHeaterMaxW: assumed(10, 'W', 'vault heater (prototype W)'),
  vaultHeaterGain: assumed(2, 'W/K', 'vault heater thermostat gain (V1)'),
  nightSolarW: assumed(2, 'W', 'array output below which the dock runs its night policy (prototype W, V1)'),
  vaultSinkDay: assumed(cToK(-10), 'K', 'bermed vault sink by day'),
  vaultSinkNight: assumed(cToK(-50), 'K', 'bermed vault sink by night'),
} as const;

export const BAT = vals(BATTERY);
export const LOAD = vals(LOADS);
export const DOCKP = vals(DOCK_POWER);

export const POWER_DERIVED = {
  stringCapacity: derived(BATTERY.capacity.value / 4, 'J', 'capacity / strings'),
  survivalNightJ: derived(154 * 354 * HOUR, 'J', '154 W measured survival load x 354 h (V1 fdir E)', '~36 % of the pack'),
} as const;
