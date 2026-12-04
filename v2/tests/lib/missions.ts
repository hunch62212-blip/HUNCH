// Shared mission runner for the fast and slow mission suites.
import type { MissionId } from '../../src/exec/commands.ts';
import { Sim, type SimOptions } from '../../src/exec/sim.ts';

export interface Run { ok: boolean; t: number; report: Record<string, unknown>; events: string[] }

/** Run missions in sequence on one sim (local source: no link delay); each must finish within maxS. */
export async function runMissions(ids: readonly MissionId[], maxS: number, o: SimOptions = {}): Promise<{ sim: Sim; runs: Run[] }> {
  const sim = await Sim.create({ seed: 1, ...o });
  const events: string[] = [];
  sim.bus.onAny((type, d, t) => { if (type === 'mission' || type === 'berth' || type === 'mode') events.push(`${t.toFixed(1)} ${type} ${JSON.stringify(d)}`); });
  const runs: Run[] = [];
  for (const id of ids) {
    const r = sim.submit({ kind: 'mission', id }, 'local');
    if (!r.accepted) throw new Error(`${id} refused: ${r.reason}`);
    const ok = sim.runUntil((s) => s.exec.mission === '', maxS);
    runs.push({ ok, t: sim.t, report: { ...sim.exec.report }, events: events.splice(0) });
  }
  return { sim, runs };
}

/** Assertion message with the tail of the event log. */
export const why = (r: Run): string => `${JSON.stringify(r.report)}\n${r.events.slice(-12).join('\n')}`;
