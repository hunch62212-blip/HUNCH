// Run report for judges: Markdown and CSV with the seed, parameter hash, sim state hash, test status, mission
// result, energy ledger with its balance residual, radiators and maintenance, faults and the event timeline.
import type { EventRec, StartOptions, UiState } from '../worker/protocol.ts';

export interface TestStatus { generated: string; quick: { pass: number; fail: number; ok: boolean }; long?: { pass: number; fail: number; ok: boolean }; typecheck?: boolean; lint?: boolean }

export interface ReportInput {
  opts: StartOptions; paramsHash: string; simHash: string; tick: number; t: number;
  ui: UiState; events: readonly EventRec[]; tests: TestStatus | null; build: string; tier: string; fps: number;
}

const kwh = (v: number): string => v.toFixed(3);

export function balanceKwh(p: UiState['power']): number { return p.balanceJ / 3.6e6; }

export function reportMarkdown(r: ReportInput): string {
  const u = r.ui, w = u.world, p = u.power;
  const L: string[] = [];
  L.push(`# AEGIS-V2 run report`, '');
  L.push(`| field | value |`, `|---|---|`);
  L.push(`| cargo setup | ${r.opts.singlePod ? 'one pod on carrier' : 'standard manifest'} |`, `| collar | ${r.opts.dirtySeal ? 'contaminated' : 'nominal'} |`);
  L.push(`| build | ${r.build} |`, `| seed | ${r.opts.seed} |`, `| sun model | ${r.opts.sun}${r.opts.phase0 !== undefined ? ` (phase0 ${r.opts.phase0})` : ''} |`);
  L.push(`| params hash | \`${r.paramsHash}\` |`, `| sim hash | \`${r.simHash}\` at tick ${r.tick} (t = ${r.t.toFixed(2)} s) |`);
  const ts = r.tests;
  L.push(`| tests | ${ts ? `quick ${ts.quick.ok ? 'PASS' : 'FAIL'} (${ts.quick.pass}/${ts.quick.pass + ts.quick.fail})${ts.long ? `, long ${ts.long.ok ? 'PASS' : 'FAIL'} (${ts.long.pass}/${ts.long.pass + ts.long.fail})` : ''}, recorded ${ts.generated}` : 'not recorded (run npm run test:status)'} |`);
  L.push(`| graphics | ${r.tier} tier, ${r.fps.toFixed(0)} fps |`, '');
  L.push(`## State`, '');
  L.push(`- mode **${w.mode}**${w.modeReason ? ` (${w.modeReason})` : ''}; mission ${w.mission || 'none'} / ${w.state}${w.note ? `: ${w.note}` : ''}`);
  L.push(`- pose x ${w.x.toFixed(1)} m, z ${w.z.toFixed(1)} m; tip margin ${u.tip.toFixed(2)}; SoC ${(p.soc * 100).toFixed(1)} %`);
  L.push(`- berthed ${w.berthed}; carrying ${w.carrying >= 0 ? w.carrying : 'none'}; docked ${w.docked}; survival ${w.survival}`);
  const rep = Object.entries(u.report);
  if (rep.length) { L.push('', '### Mission report', ''); for (const [k, v] of rep) L.push(`- ${k}: ${typeof v === 'number' ? +v.toFixed(4) : v}`); }
  L.push('', `## Energy ledger (kWh)`, '', `| item | kWh |`, `|---|---:|`);
  for (const s of p.sources) L.push(`| in: ${s.name} | ${kwh(s.kwh)} |`);
  for (const s of p.loads) L.push(`| out: ${s.name} | ${kwh(s.kwh)} |`);
  L.push(`| losses | ${kwh(p.lossKwh)} |`, `| clamped (full/empty) | ${kwh(p.clampKwh)} |`, `| stored change | ${kwh(p.storedKwh - p.stored0Kwh)} |`);
  L.push(`| **balance residual** | **${balanceKwh(p).toExponential(2)}** |`, '');
  const R = u.rad, M = u.maint, pc = (x: number): string => `${(x * 100).toFixed(0)} %`;
  L.push(`## Radiators and maintenance`, '');
  L.push(`- vault ${R.vaultC.toFixed(1)} °C, battery ${R.batC.toFixed(1)} °C; louvers ${pc(R.louverV)} / ${pc(R.louverB)}; heaters ${R.heaterW.toFixed(0)} W`);
  L.push(`- dust covers ${pc(R.cover)} open (${R.coverFail ? 'drive failed' : R.coverMode}); dust ${pc(R.dustV)} side, ${pc(R.dustB)} top; ${R.edsRuns} dust shield cycles; wax ${pc(R.wax)} melted`);
  L.push(`- field kit ${M.kitKg.toFixed(0)} of ${M.kitFullKg.toFixed(0)} kg; ${M.swaps} swaps done${M.swap ? `; swapping ${M.swap.lru} ${M.swap.inst}, ${(M.swap.left / 60).toFixed(1)} min left` : ''}`);
  L.push(`- spares (rover / dock): ${M.spares.filter((x) => x.kit + x.depot > 0).map((x) => `${x.id} ${x.kit}/${x.depot}`).join(', ')}`, '');
  L.push(`## Faults`, '');
  if (!u.faults.length) L.push('none');
  for (const f of u.faults) L.push(`- ${f.id}${f.inst ? `/${f.inst}` : ''} ${f.title} (${f.severity}) ${f.active ? 'ACTIVE' : 'cleared'}${f.detected ? ', detected' : ''}`);
  L.push('', `## Timeline (${r.events.length} events)`, '');
  for (const e of r.events.slice(-400)) L.push(`- ${e.t.toFixed(1)} s ${e.type}: ${describeEvent(e)}`);
  return L.join('\n') + '\n';
}

const csvq = (s: unknown): string => { const v = String(s); return /[",\n]/.test(v) ? `"${v.replace(/"/g, '""')}"` : v; };

export function reportCsv(r: ReportInput): string {
  const rows: unknown[][] = [['section', 'key', 'value']];
  rows.push(['run', 'single_pod', Number(!!r.opts.singlePod)], ['run', 'dirty_seal', Number(!!r.opts.dirtySeal)]);
  rows.push(['run', 'seed', r.opts.seed], ['run', 'sun', r.opts.sun], ['run', 'params_hash', r.paramsHash], ['run', 'sim_hash', r.simHash], ['run', 'tick', r.tick], ['run', 't_s', r.t]);
  rows.push(['run', 'tests_quick', r.tests ? (r.tests.quick.ok ? 'pass' : 'fail') : 'unknown'], ['run', 'tests_long', r.tests?.long ? (r.tests.long.ok ? 'pass' : 'fail') : 'unknown']);
  const p = r.ui.power;
  for (const s of p.sources) rows.push(['energy_in_kwh', s.name, s.kwh]);
  for (const s of p.loads) rows.push(['energy_out_kwh', s.name, s.kwh]);
  rows.push(['energy', 'loss_kwh', p.lossKwh], ['energy', 'clamp_kwh', p.clampKwh], ['energy', 'stored_change_kwh', p.storedKwh - p.stored0Kwh], ['energy', 'balance_residual_kwh', balanceKwh(p)]);
  for (const [k, v] of Object.entries(r.ui.report)) rows.push(['mission', k, v]);
  const R = r.ui.rad, M = r.ui.maint;
  rows.push(['thermal', 'vault_c', R.vaultC], ['thermal', 'battery_c', R.batC], ['thermal', 'cover_open', R.cover], ['thermal', 'cover_mode', R.coverFail ? 'drive failed' : R.coverMode],
    ['thermal', 'dust_side', R.dustV], ['thermal', 'dust_top', R.dustB], ['thermal', 'eds_cycles', R.edsRuns], ['thermal', 'wax_melted', R.wax]);
  rows.push(['maint', 'swaps', M.swaps], ['maint', 'kit_kg', M.kitKg]);
  for (const x of M.spares) rows.push(['spares_rover_dock', x.id, `${x.kit}/${x.depot}`]);
  for (const f of r.ui.faults) rows.push(['fault', `${f.id}${f.inst ? `/${f.inst}` : ''}`, f.active ? 'active' : 'cleared']);
  for (const e of r.events) rows.push(['event', `${e.t.toFixed(2)} ${e.type}`, describeEvent(e)]);
  return rows.map((row) => row.map(csvq).join(',')).join('\n') + '\n';
}

export function describeEvent(e: EventRec): string {
  const d = e.data as Record<string, unknown>;
  switch (e.type) {
    case 'command': return `${d.name} from ${d.source}: ${d.accepted ? 'accepted' : 'REFUSED'}${d.reason ? ` (${d.reason})` : ''}`;
    case 'mode': return `${d.from} → ${d.to}${d.reason ? ` (${d.reason})` : ''}`;
    case 'state': return `${d.machine}: ${d.from} → ${d.to}${d.reason ? ` (${d.reason})` : ''}`;
    case 'fault': return `${d.id}${d.instance ? `/${d.instance}` : ''} ${d.active ? 'ACTIVE' : 'cleared'} [${d.severity}] ${d.text}`;
    case 'mission': return `${d.id} ${d.kind}${d.reason ? `: ${d.reason}` : ''}`;
    case 'estop': return `${d.latched ? 'latched' : 'cleared'} by ${d.source}`;
    default: return Object.entries(d).map(([k, v]) => `${k}=${v}`).join(' ');
  }
}
