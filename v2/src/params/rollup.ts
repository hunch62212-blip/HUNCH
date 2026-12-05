// Cost / mass / power rollup (full scale) and the prototype power budget. Feeds docs/ROLLUP.md.
import { assumed, cited, derived, SRC, vals } from './types.ts';
import { BASE_ITEMS, MASS_ITEMS } from './mass.ts';
import { LOAD } from './power.ts';
import { TH } from './thermal.ts';

export const PROTO_POWER = {
  v5BatteryV: cited(12.8, 'V', SRC.VEX, 'V5 robot battery Li-ion 1100 mAh'),
  v5BatteryAh: cited(1.1, 'Ah', SRC.VEX),
  v5MotorW: cited(11, 'W', SRC.VEX, 'V5 Smart Motor peak mechanical power'),
  motors: cited(4, '-', SRC.PROTO, '4 driven outer wheels'),
  motorDuty: assumed(0.5, '-', 'mean motor power fraction while driving'),
  brainW: assumed(3, 'W', 'V5 Brain with screen on'),
  piW: assumed(6.4, 'W', 'Raspberry Pi 4 Model B under vision load'),
  cameraW: assumed(1.0, 'W', 'Pi camera (OV5647)'),
  distW: assumed(0.3, 'W', 'V5 Distance Sensor, each (3: left, right, rear)'),
  auxBankWh: assumed(37, 'Wh', '10,000 mAh USB power bank for the Pi 4 and camera'),
} as const;

export const PP = vals(PROTO_POWER);

export interface PowerMode { readonly mode: string; readonly loads: readonly [string, number][]; readonly total: number }

export function fullScalePowerModes(): PowerMode[] {
  const hotel = LOAD.avionics + LOAD.lidar + LOAD.camera + LOAD.comms;
  const mk = (mode: string, loads: [string, number][]): PowerMode => ({ mode, loads, total: loads.reduce((s, [, w]) => s + w, 0) });
  return [
    mk('drive, empty, 2 m/s flat (traction power estimated)', [['hotel', hotel], ['drive 4 hubs', 4 * 1100], ['heaters', 0]]),
    mk('drive, loaded, 1.5 m/s flat', [['hotel', hotel], ['drive 4 hubs', 4 * 3300], ['heaters', 0]]),
    mk('lift 40-ft module', [['hotel', hotel], ['lift', 14940 * 1.62 * 0.06 / 0.6]]),
    mk('idle, day', [['hotel', hotel], ['drive idle', 4 * LOAD.driveIdlePerHub]]),
    mk('night park on dock', [['avionics sleep', LOAD.sleepAvionics], ['hub heaters', 6 * TH.hubHeaterW], ['vault + battery heaters (est.)', 180]]),
    mk('survival', [['vault electronics', LOAD.survivalVault], ['hub heaters', 6 * TH.hubHeaterW], ['heaters (est.)', 120]]),
  ];
}

export function protoBudget(): { item: string; w: number; source: 'v5' | 'aux' }[] {
  return [
    { item: `V5 motors x ${PP.motors} at ${PP.motorDuty * 100} % duty`, w: PP.motors * PP.v5MotorW * PP.motorDuty, source: 'v5' },
    { item: 'V5 Brain', w: PP.brainW, source: 'v5' },
    { item: 'Raspberry Pi 4', w: PP.piW, source: 'aux' },
    { item: 'Pi camera', w: PP.cameraW, source: 'aux' },
    { item: 'V5 Distance Sensors x 3', w: 3 * PP.distW, source: 'v5' },
  ];
}

export const ROLLUP_DERIVED = (() => {
  const v5Wh = PP.v5BatteryV * PP.v5BatteryAh;
  const b = protoBudget();
  const v5W = b.filter((x) => x.source === 'v5').reduce((s, x) => s + x.w, 0);
  const auxW = b.filter((x) => x.source === 'aux').reduce((s, x) => s + x.w, 0);
  const cost = BASE_ITEMS.reduce((s, i) => s + i.kg * i.costPerKg, 0);
  const costArm = MASS_ITEMS.reduce((s, i) => s + i.kg * i.costPerKg, 0);
  return {
    v5Wh: derived(+v5Wh.toFixed(2), 'Wh', 'v5BatteryV x v5BatteryAh'),
    v5RuntimeMin: derived(+(v5Wh / v5W * 60).toFixed(1), 'min', 'v5Wh / (motors + Brain)'),
    auxRuntimeMin: derived(+(PP.auxBankWh / auxW * 60).toFixed(0), 'min', 'auxBankWh / (Pi + LiDAR + camera)'),
    costUsd: derived(Math.round(cost), 'USD', 'sum kg x costPerKg (no arm kit)', 'order of magnitude only'),
    costUsdArm: derived(Math.round(costArm), 'USD', 'sum incl. arm kit'),
  } as const;
})();
