// Judge view: a drawer with the event timeline, the energy ledger and its balance residual, the fault console
// (inject / repair every LRU instance), the assumptions panel, the scenario picker and the run report export.
import type { MissionId } from '../../exec/commands.ts';
import { FAULT_MODES } from '../../params/faults.ts';
import { allParams } from '../../params/index.ts';
import type { StartOptions } from '../worker/protocol.ts';
import { download, el, fmt } from './dom.ts';
import type { AppCtx } from './hud.ts';
import { balanceKwh, describeEvent, reportCsv, reportMarkdown, type ReportInput, type TestStatus } from './report.ts';

type Tab = 'timeline' | 'energy' | 'faults' | 'assumptions' | 'scenarios' | 'report' | 'copilot';
const TABS: { id: Tab; label: string }[] = [
  { id: 'timeline', label: 'Timeline' }, { id: 'energy', label: 'Energy ledger' }, { id: 'faults', label: 'Faults' },
  { id: 'assumptions', label: 'Assumptions' }, { id: 'scenarios', label: 'Scenarios' }, { id: 'report', label: 'Report' }, { id: 'copilot', label: 'Copilot' },
];

const SCENARIOS: { id: string; title: string; opts: Partial<StartOptions>; missions?: MissionId[] }[] = [
  { id: 'M1', title: 'Drive to staging', opts: {}, missions: ['M1'] },
  { id: 'M2', title: 'Line up on cargo', opts: {}, missions: ['M2'] },
  { id: 'POD', title: 'One 4 ft × 2 ft pod · pickup through berth', opts: { singlePod: true }, missions: ['M3', 'M4', 'M5'] },
  { id: 'SEAL', title: 'Contaminated collar · expect safe stop', opts: { dirtySeal: true }, missions: ['M8'] },
  { id: 'M3', title: 'Pick up cargo', opts: {}, missions: ['M3'] },
  { id: 'M4', title: 'Transport (M3, then M4)', opts: {}, missions: ['M3', 'M4'] },
  { id: 'M5', title: 'Berth (M3, M4, then M5)', opts: {}, missions: ['M3', 'M4', 'M5'] },
  { id: 'CY', title: 'Haul modules until charge is due, then dock', opts: {}, missions: ['CY'] },
  { id: 'M6', title: 'Full logistics cycle', opts: {}, missions: ['M6'] },
  { id: 'M7', title: 'Dead-reckoning loop', opts: {}, missions: ['M7'] },
  { id: 'M8', title: 'Box cargo cycle', opts: {}, missions: ['M8'] },
  { id: 'M10', title: 'Fault on the move', opts: {}, missions: ['M10'] },
  { id: 'M11', title: 'Container haul to the drop-off', opts: {}, missions: ['M11'] },
  { id: 'NP', title: 'Night park (demo sun, near sunset)', opts: { sun: 'demo', phase0: 0.45 }, missions: ['NP'] },
  { id: 'free', title: 'Free drive, real sun', opts: {} },
];

export class Judge {
  readonly root: HTMLElement;
  private readonly ctx: AppCtx;
  private readonly body: HTMLElement;
  private tab: Tab = 'timeline';
  private readonly btns = new Map<Tab, HTMLButtonElement>();
  private filter = '';
  private tests: TestStatus | null | undefined;
  copilotPane: HTMLElement | null = null;
  private last = 0;

  constructor(ctx: AppCtx) {
    this.ctx = ctx;
    const tabs = el('div', { class: 'tabs' });
    for (const t of TABS) {
      const b = el('button', { text: t.label, onclick: () => this.show(t.id) });
      this.btns.set(t.id, b); tabs.append(b);
    }
    tabs.append(el('span', { style: 'flex:1' }), el('button', { text: '✕', title: 'Close (J)', onclick: () => this.toggle() }));
    this.body = el('div', { class: 'body' });
    this.root = el('div', { id: 'judge', class: 'panel' }, tabs, this.body);
    this.show('timeline');
    void fetch('./test-status.json', { cache: 'no-store' }).then((r) => (r.ok ? r.json() : null)).then((j) => { this.tests = j as TestStatus | null; }).catch(() => { this.tests = null; });
  }

  get open(): boolean { return this.root.classList.contains('open'); }
  toggle(): void { this.root.classList.toggle('open'); if (this.open) this.render(true); }

  show(t: Tab): void {
    this.tab = t;
    for (const [id, b] of this.btns) b.classList.toggle('on', id === t);
    this.render(true);
  }

  /** Called at the UI rate; live tabs refresh at most twice a second. */
  update(now: number): void {
    if (!this.open || now - this.last < 500) return;
    if (this.tab === 'timeline' || this.tab === 'energy' || this.tab === 'faults') this.render(false);
  }

  private render(force: boolean): void {
    this.last = performance.now();
    const b = this.body;
    switch (this.tab) {
      case 'timeline': return this.timeline(force);
      case 'energy': return void b.replaceChildren(this.energy());
      case 'faults': return this.faults(force);
      case 'assumptions': if (force) this.assumptions(); return;
      case 'scenarios': if (force) b.replaceChildren(this.scenarios()); return;
      case 'report': if (force) b.replaceChildren(this.report()); return;
      case 'copilot': if (force) b.replaceChildren(this.copilotPane ?? el('div', { class: 'dim', text: 'Copilot is loading.' })); return;
    }
  }

  private timeline(force: boolean): void {
    const b = this.body;
    let list = b.querySelector<HTMLElement>('.ev');
    if (force || !list) {
      const inp = el('input', { placeholder: 'filter (e.g. command, fault, M3, refused)', value: this.filter, style: 'width:100%;margin-bottom:6px',
        oninput: (e) => { this.filter = (e.target as HTMLInputElement).value.toLowerCase(); this.timeline(false); } });
      list = el('div', { class: 'ev' });
      b.replaceChildren(inp, list);
    }
    const rows: string[] = [];
    const evs = this.ctx.events;
    for (let i = evs.length - 1; i >= 0 && rows.length < 300; i--) {
      const e = evs[i]!, text = `${e.type}: ${describeEvent(e)}`;
      if (this.filter && !text.toLowerCase().includes(this.filter)) continue;
      const bad = /REFUSED|ACTIVE|abort|latched/.test(text);
      rows.push(`<div${bad ? ' class="bad"' : ''}><span class="t">${e.t.toFixed(1).padStart(9)} s</span>  ${esc(text)}</div>`);
    }
    list.innerHTML = rows.join('') || '<span class="dim">no events yet</span>';
  }

  private energy(): HTMLElement {
    const u = this.ctx.ui;
    if (!u) return el('div', { class: 'dim', text: 'waiting for the sim' });
    const p = u.power, res = balanceKwh(p);
    const row = (a: string, v: number, cls = ''): HTMLElement => el('tr', { class: cls }, el('td', { text: a }), el('td', { class: 'n', text: fmt(v, 3) }));
    const t = el('table', {}, el('tr', {}, el('th', { text: 'Energy ledger since start' }), el('th', { text: 'kWh' })));
    for (const s of p.sources) t.append(row(`in · ${s.name}`, s.kwh));
    for (const s of p.loads) t.append(row(`out · ${s.name}`, s.kwh));
    t.append(row('losses (wiring, conversion, battery)', p.lossKwh), row('clamped at full / empty', p.clampKwh), row('stored change', p.storedKwh - p.stored0Kwh));
    const ok = Math.abs(res) < 1e-3;
    t.append(el('tr', {}, el('td', { html: '<b>balance residual</b> (in − out − losses − clamp − Δstored)' }), el('td', { class: `n ${ok ? 'ok' : 'bad'}`, text: `${res.toExponential(2)} ${ok ? '✓' : '✗'}` })));
    const d = u.dock;
    return el('div', {}, t, el('div', { class: 'h', text: 'Power dock' }),
      el('div', { class: 'mono', text: `bank ${fmt(d.bankKwh, 1)} / ${fmt(d.bankCapKwh, 0)} kWh · solar ${fmt(d.solarW / 1000, 2)} kW · delivering ${fmt(d.deliveredW / 1000, 2)} kW · ${d.coupled ? 'coupled' : 'uncoupled'} · ${d.night ? 'night' : 'day'}` }),
      el('div', { class: 'h', text: 'Thermal (°C)' }),
      el('div', { class: 'mono', text: u.thermal.map((n) => `${n.name} ${fmt(n.c, 0)}`).join(' · ') }));
  }

  private faults(force: boolean): void {
    const u = this.ctx.ui, b = this.body;
    const state = new Map<string, { active: boolean; detected: boolean }>();
    for (const f of u?.faults ?? []) state.set(`${f.id}|${f.inst}`, f);
    if (!force) {
      // refresh only the state cells
      for (const td of b.querySelectorAll<HTMLElement>('td[data-k]')) {
        const s = state.get(td.dataset.k!);
        td.textContent = s ? (s.active ? (s.detected ? 'ACTIVE, detected' : 'ACTIVE') : 'cleared') : 'ok';
        td.className = s?.active ? 'bad' : 'ok';
      }
      return;
    }
    const t = el('table', {}, el('tr', {}, el('th', { text: 'Fault' }), el('th', { text: 'LRU / instance' }), el('th', { text: 'Severity' }), el('th', { text: 'State' }), el('th', { text: '' }), el('th', { text: 'Detect → response' })));
    for (const m of FAULT_MODES) for (const inst of m.instances.length ? m.instances : ['']) {
      const k = `${m.id}|${inst}`;
      t.append(el('tr', {},
        el('td', { text: `${m.id} · ${m.title}` }), el('td', { class: 'mono', text: `${m.lru}${inst ? ` / ${inst}` : ''}` }), el('td', { text: m.severity }),
        el('td', { 'data-k': k, class: 'ok', text: 'ok' }),
        el('td', {}, el('button', { text: 'Inject', onclick: () => void this.ctx.send({ kind: 'fault', op: 'inject', id: m.id, ...(inst ? { inst } : {}) }, 'judge') }),
          ' ', el('button', { text: 'Repair', onclick: () => void this.ctx.send({ kind: 'fault', op: 'repair', id: m.id, ...(inst ? { inst } : {}) }, 'judge') })),
        el('td', { class: 'dim', text: `${m.detect} → ${m.response}` })));
    }
    b.replaceChildren(el('div', { class: 'dim', text: 'Faults injected here come from the judge console (not the operator link). Operator procedures: docs/FAULT_PROCEDURES.md.' }), t);
    this.faults(false);
  }

  private assumptions(): void {
    const all = allParams();
    let only = true, q = '';
    const tbody = el('tbody');
    const fill = (): void => {
      const rows = all.filter(({ group, key, p }) => (!only || p.confidence === 'assumed') && (!q || `${group}.${key} ${p.source} ${p.note ?? ''}`.toLowerCase().includes(q)));
      tbody.replaceChildren(...rows.slice(0, 600).map(({ group, key, p }) => el('tr', {},
        el('td', { class: 'mono', text: `${group}.${key}` }), el('td', { class: 'n', text: `${fmtVal(p.value)} ${p.unit}` }),
        el('td', { class: p.confidence === 'assumed' ? 'warn' : 'ok', text: p.confidence }), el('td', { class: 'dim', text: `${p.source}${p.note ? ` · ${p.note}` : ''}` }))));
      count.textContent = `${rows.length} of ${all.length} parameters (${all.filter((x) => x.p.confidence === 'assumed').length} assumed)`;
    };
    const count = el('span', { class: 'dim' });
    const cb = el('input', { type: 'checkbox', onchange: (e) => { only = (e.target as HTMLInputElement).checked; fill(); } }); cb.checked = true;
    const head = el('div', { style: 'display:flex;gap:10px;align-items:center;margin-bottom:6px;flex-wrap:wrap' },
      el('label', {}, cb, ' assumed only'), el('input', { placeholder: 'search', oninput: (e) => { q = (e.target as HTMLInputElement).value.toLowerCase(); fill(); } }), count);
    this.body.replaceChildren(head, el('table', {}, el('thead', {}, el('tr', {}, el('th', { text: 'Parameter' }), el('th', { text: 'Value' }), el('th', { text: 'Confidence' }), el('th', { text: 'Source / note' }))), tbody));
    fill();
  }

  private scenarios(): HTMLElement {
    const o = this.ctx.opts;
    const seed = el('input', { type: 'number', value: String(o.seed), style: 'width:120px' });
    const sun = el('select', {}, el('option', { value: 'real', text: 'real sun (354 h night)' }), el('option', { value: 'demo', text: 'demo sun (fast day)' }));
    sun.value = o.sun;
    const opts = (extra: Partial<StartOptions>): StartOptions => ({ seed: Number(seed.value) || o.seed, sun: (sun.value as 'real' | 'demo'), ...extra });
    const list = el('div', { class: 'mgrid', style: 'grid-template-columns:repeat(2,1fr)' });
    for (const s of SCENARIOS) list.append(el('button', { style: 'text-align:left', text: `${s.id === 'M11' ? 'DROP' : s.id === 'M7' ? 'DR' : s.id} · ${s.title}`,
      onclick: () => { this.ctx.runScenario(opts(s.opts), s.missions ?? []); this.toggle(); } }));
    return el('div', {},
      el('div', { style: 'display:flex;gap:8px;align-items:center;margin-bottom:8px;flex-wrap:wrap' }, 'Seed', seed, 'Sun', sun,
        el('button', { text: 'Restart with these', onclick: () => this.ctx.restart(opts({})) })),
      el('div', { class: 'dim', text: 'Each scenario restarts the sim from the seed and starts its mission. Refusals show their reason as a toast and in the timeline.' }),
      el('p', { text: 'HUNCH P2 · Choose POD for one small load, M6 for the 2 km route and all three cargo formats, or SEAL to test a failed pressure hold. DR measures dead reckoning. DROP places a container beside the dock.' }),
      el('div', { style: 'margin-top:6px' }, list));
  }

  private report(): HTMLElement {
    const pre = el('pre', { class: 'report', text: 'Build the report to preview it here.' });
    const build = async (): Promise<ReportInput | null> => {
      const c = this.ctx, u = c.ui, r = c.ready;
      if (!u || !r) return null;
      const h = await c.bridge.hash();
      const s = c.scene;
      return { opts: c.opts, paramsHash: r.paramsHash, simHash: h.hash, tick: h.tick, t: h.t, ui: u, events: c.events, tests: this.tests ?? null,
        build: `aegis-v2 ${import.meta.env.MODE}`, tier: s?.tier.name ?? '-', fps: s?.governor.fps ?? 0 };
    };
    const stamp = (): string => `seed${this.ctx.opts.seed}`;
    return el('div', {},
      el('div', { style: 'display:flex;gap:6px;margin-bottom:8px;flex-wrap:wrap' },
        el('button', { text: 'Preview', onclick: async () => { const r = await build(); pre.textContent = r ? reportMarkdown(r) : 'sim not ready'; } }),
        el('button', { text: 'Download .md', onclick: async () => { const r = await build(); if (r) download(`aegis-v2-report-${stamp()}.md`, reportMarkdown(r), 'text/markdown'); } }),
        el('button', { text: 'Download .csv', onclick: async () => { const r = await build(); if (r) download(`aegis-v2-report-${stamp()}.csv`, reportCsv(r), 'text/csv'); } }),
        el('span', { class: 'dim', text: this.tests ? `tests recorded ${this.tests.generated}: quick ${this.tests.quick.ok ? 'pass' : 'FAIL'}` : 'test status not recorded (npm run test:status)' })),
      pre);
  }
}

function fmtVal(v: unknown): string {
  if (typeof v === 'number') return Math.abs(v) >= 1e5 || (Math.abs(v) < 1e-3 && v !== 0) ? v.toExponential(3) : String(+v.toFixed(4));
  if (Array.isArray(v)) return `[${v.map(fmtVal).join(', ')}]`;
  if (v && typeof v === 'object') return JSON.stringify(v);
  return String(v);
}

const esc = (s: string): string => s.replace(/[&<>]/g, (c) => (c === '&' ? '&amp;' : c === '<' ? '&lt;' : '&gt;'));
