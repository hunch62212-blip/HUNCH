// VEX V5 prototype profile: as-built numbers next to the K-scaled design, and the link protocol constants.
import { cited, derived, assumed, SRC, vals } from './types.ts';
import { G } from './vehicle.ts';

const K = 8.16;

export const PROTO = {
  trackAsBuilt: cited(0.554, 'm', SRC.PROTO, 'VEX CAD tr_z 277 mm'),
  wheelRAsBuilt: cited(0.0508, 'm', SRC.PROTO, '4 in wheels'),
  trackDesign: derived(+(2 * G.halfTrack / K).toFixed(4), 'm', 'full-scale track / K'),
  wheelRDesign: derived(+(G.wheelR / K).toFixed(4), 'm', 'full-scale wheel radius / K'),
  wheelbaseDesign: derived(+((G.xFront - G.xRear) / K).toFixed(4), 'm', 'full-scale wheelbase / K'),
  motorRpm: assumed(200, 'rpm', 'V5 green 18:1 cartridge'),
  watchdog: cited(0.25, 's', SRC.PROTO, 'kill PWM if the heartbeat drops'),
  header0: cited(0xaa, '-', SRC.PROTO, 'frame header byte 0'),
  header1: cited(0x55, '-', SRC.PROTO, 'frame header byte 1'),
  terminator: cited(0x0a, '-', SRC.SPEC, 'frame terminator'),
  crcPoly: cited(0x1021, '-', SRC.SPEC, 'CRC16 CCITT-FALSE polynomial, init 0xFFFF, no reflection, xorout 0'),
} as const;

export const PR = vals(PROTO);
