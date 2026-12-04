// Comms: Earth direct line of sight, habitat relay, delay, loss; the hard E-stop is a separate local path.
import { assumed, cited, SRC, vals } from './types.ts';

export const COMMS = {
  oneWayDelay: cited(2.6, 's', SRC.SPEC, 'operator command delay (Earth)'),
  localDelay: assumed(0.05, 's', 'habitat relay latency'),
  packetLoss: assumed(0.01, '-', 'random command packet loss when linked'),
  relayRange: assumed(3000, 'm', 'habitat relay mast radio range'),
  losCheckHz: assumed(2, 'Hz', 'line-of-sight evaluation rate'),
  lossTimeout: assumed(10, 's', 'link lost this long in operator mode -> safe stop'),
  queueMax: assumed(32, '-', 'queued commands kept while the link is down'),
  heartbeat: cited(0.25, 's', SRC.PROTO, 'prototype link watchdog: drive killed after 250 ms without heartbeat'),
  mastHeight: assumed(5.2, 'm', 'rover antenna height above the ground'),
  losStep: assumed(2.5, 'm', 'terrain sampling step of the line-of-sight test'),
  heartbeatPeriod: assumed(0.05, 's', 'heartbeat send period (20 Hz)'),
} as const;

export const CM = vals(COMMS);
