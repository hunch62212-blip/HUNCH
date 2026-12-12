// The sim's event vocabulary. Plain data only (strings, numbers, booleans) so events serialize to the UI,
// the judge timeline and run reports unchanged.
export type Severity = 'info' | 'caution' | 'warning' | 'critical';

export interface SimEvents {
  mode: { from: string; to: string; reason: string };
  state: { machine: string; from: string; to: string; reason: string };
  command: { name: string; source: string; accepted: boolean; reason: string };
  fault: { id: string; instance: string; active: boolean; severity: Severity; text: string };
  capture: { cargo: string; kind: 'contact' | 'pins' | 'lifted' | 'lowered' | 'released' | 'miss'; detail: string };
  berth: { port: number; cargo: string; kind: 'contact' | 'captured' | 'miss' | 'latched' | 'leak-ok' | 'seal-failed' | 'hatch-open' | 'berthed' | 'force-limit'; detail: string };
  dock: { kind: 'contact' | 'latched' | 'charging' | 'released' | 'bank-low'; detail: string };
  mission: { id: string; kind: 'start' | 'done' | 'abort' | 'refused'; reason: string };
  estop: { latched: boolean; source: string };
  comms: { kind: 'loss' | 'restored' | 'queued' | 'dropped'; detail: string };
  power: { kind: 'contactor' | 'survival' | 'low' | 'restored'; detail: string };
  thermal: { kind: 'heater' | 'louver' | 'limit'; detail: string };
  log: { level: Severity; text: string };
}

export type SimEventType = keyof SimEvents & string;
