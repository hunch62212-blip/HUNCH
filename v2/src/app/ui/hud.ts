// The operator HUD: top bar (mode, mission, time, sun, warp, quality, frame rate, link), the mission and control
// panel on the left, gauges and the site map on the right, and toasts that show every command's {accepted, reason}.
import { MISSIONS, type Command, type MissionId } from '../../exec/commands.ts';
import type { Result } from '../../exec/executive.ts';
import type { SimBridge, Ready } from '../bridge.ts';
import { OVERLAYS } from '../render/overlays.ts';
import { TIERS } from '../render/quality.ts';
import type { Scene3D, CameraMode } from '../render/scene.ts';
import type { EventRec, StartOptions, UiState } from '../worker/protocol.ts';
import { clock, el, fmt, hours } from './dom.ts';
import { Minimap } from './minimap.ts';

export type LinkSource = 'operator' | 'local';

export interface AppCtx {
  bridge: SimBridge;
  scene: Scene3D | null;
  ready: Ready | null;
  ui: UiState | null;
  path: Float32Array | null;
  opts: StartOptions;
  source: LinkSource;
  send(cmd: Command, source?: 'operator' | 'local' | 'judge'): Promise<Result>;
  toast(text: string, ok?: boolean): void;
  events: EventRec[];
  restart(opts: StartOptions): void;
  runScenario(opts: StartOptions, missions: MissionId[]): void;
  toggleJudge(): void;
}

const WARPS = [1, 10, 100, 1000];

export class Hud {
  private readonly ctx: AppCtx;
  private readonly root: HTMLElement;
  private readonly $: Record<string, HTMLElement> = {};
  private minimap: Minimap | null = null;
  private readonly missionBtns = new Map<string, HTMLButtonElement>();
  private readonly warpBtns: HTMLButtonElement[] = [];
  private fpsT = 0;
  private readonly toasts: HTMLElement;

  constructor(root: HTMLElement, ctx: AppCtx) {
    this.root = root; this.ctx = ctx;
    const $ = this.$;
    const span = (id: string, cls = ''): HTMLElement => ($[id] = el('span', { class: cls }));

    // ---- top bar
    const tierSel = el('select', { title: 'Graphics quality: Auto lets the governor hold the frame rate', onchange: (e) => this.setTier((e.target as HTMLSelectElement).value) },
      el('option', { value: 'auto', text: 'Quality: auto' }), ...TIERS.map((t) => el('option', { value: t.name, text: `Quality: ${t.name}` })));
    $.tier = tierSel;
    const link = el('button', { title: 'Where commands come from: Earth (2.6 s light-time and relay) or the local site radio', onclick: () => this.toggleLink() });
    $.link = link;
    const cam = el('button', { title: 'Camera: chase / hero / free / top (C)', onclick: () => this.cycleCam() });
    $.cam = cam;
    for (const w of WARPS) {
      const b = el('button', { class: 'mono', text: `${w}×`, title: `Time warp ${w}×`, onclick: () => { ctx.bridge.warp(w); ctx.bridge.pause(false); } });
      this.warpBtns.push(b);
    }
    const pause = el('button', { text: '❚❚', title: 'Pause / run (P)', onclick: () => ctx.bridge.pause(!(ctx.ui?.paused ?? false)) });
    $.pause = pause;
    const top = el('div', { id: 'top', class: 'panel' },
      el('div', { class: 'grp' }, el('b', { text: 'AEGIS-V2' }), span('mode', 'badge')),
      el('div', { class: 'grp' }, span('mission', 'mono')),
      el('div', { class: 'sep' }),
      el('div', { class: 'grp mono' }, span('time'), span('sun', 'dim')),
      el('div', { class: 'sep' }),
      el('div', { class: 'grp' }, pause, ...this.warpBtns, span('ach', 'mono dim')),
      el('div', { class: 'sep' }),
      el('div', { class: 'grp' }, tierSel, span('fps', 'mono dim')),
      el('div', { class: 'grp' }, link, cam,
        el('button', { text: 'Overlays', title: 'Engineering overlays (O)', onclick: () => this.toggleOverlays() }),
        el('button', { text: 'Judge', title: 'Judge view: timeline, energy ledger, faults, assumptions, scenarios, report (J)', onclick: () => ctx.toggleJudge() })),
    );

    // ---- left: missions and controls
    const mgrid = el('div', { class: 'mgrid' });
    for (const m of MISSIONS) {
      if (m.id === 'CY') continue;
      const b = el('button', { text: m.id, title: `${m.title}: ${m.text}`, onclick: () => void ctx.send({ kind: 'mission', id: m.id as MissionId }) });
      this.missionBtns.set(m.id, b); mgrid.append(b);
    }
    // one-press full delivery round: next module -> free port -> back to the dock
    const cy = MISSIONS.find((m) => m.id === 'CY')!;
    const round = el('button', { class: 'round', text: '⟳  FULL ROUND', title: `${cy.title} (F): ${cy.text}`, onclick: () => void ctx.send({ kind: 'mission', id: 'CY' }) });
    this.missionBtns.set('CY', round);
    const rbox = el('div', { class: 'rbox' }, round, el('div', { class: 'rprog' }, ($.rprogBar = el('i'))), span('rstep', 'mono dim'));
    const c = (label: string, cmd: Command, title: string, cls = ''): HTMLButtonElement =>
      el('button', { text: label, title, class: cls, onclick: () => void ctx.send(cmd) });
    const left = el('div', { id: 'left', class: 'panel' },
      el('div', { class: 'h', text: 'Autonomous round' }), rbox,
      el('div', { class: 'h', text: 'Missions' }), mgrid,
      span('mission-note', 'dim'),
      el('div', { class: 'h', text: 'Mission control' }),
      el('div', { class: 'cgrid' },
        c('Hold', { kind: 'hold' }, 'Pause the mission (H)'), c('Resume', { kind: 'resume' }, 'Resume a held mission'), c('Abort', { kind: 'abort' }, 'Abort the mission'),
        c('Stop', { kind: 'stop' }, 'Stop driving (Space)'), c('Reset', { kind: 'reset' }, 'Clear a latched E-stop or safe stop (R)'),
        el('button', { class: 'danger', text: 'E-STOP', title: 'Emergency stop on the dedicated radio (Esc)', onclick: () => void ctx.send({ kind: 'estop' }, 'local') })),
      el('div', { class: 'h', text: 'Lift · arm · scout' }),
      el('div', { class: 'cgrid' },
        c('Lift ▲', { kind: 'lift', s: 1 }, 'Raise the belly carriage'), c('Lift ▼', { kind: 'lift', s: 0 }, 'Lower the belly carriage'), c('Lift ½', { kind: 'lift', s: 0.5 }, 'Carriage to mid travel'),
        c('Arm pick', { kind: 'arm', op: 'pick' }, 'Arm kit: pick the nearest ACM'), c('Arm place', { kind: 'arm', op: 'place' }, 'Arm kit: place the held ACM'),
        c('Scout lead', { kind: 'scout', mode: 'lead' }, 'Send the scout ahead'), c('Scout hold', { kind: 'scout', mode: 'hold' }, 'Scout stops'),
        c('Scout recall', { kind: 'scout', mode: 'recall' }, 'Scout returns to the rover'), c('Survival', { kind: 'survival', mode: 'on' }, 'Force survival mode (use Auto to release)')),
      el('div', { class: 'cgrid', style: 'margin-top:4px' }, c('Surv. auto', { kind: 'survival', mode: 'auto' }, 'Survival mode by pack charge')),
      el('div', { class: 'h', text: 'Drive' }),
      el('div', { class: 'dim', text: 'W/S forward/back, A/D turn, Space stop, Esc E-stop, F full round, U hide UI. Gamepad: left stick.' }),
    );

    // ---- right: gauges, wheels, map
    const g = (label: string, id: string): HTMLElement => el('div', { class: 'g' }, el('span', { class: 'dim', text: label }), el('div', { class: 'bar' }, ($[`${id}Bar`] = el('i'))), span(id, 'mono'));
    const wheels = el('div', { class: 'wheels' });
    const tcsRow = el('div', { class: 'wheels' });
    for (let i = 0; i < 6; i++) tcsRow.append(($[`t${i}`] = el('div', { class: 'mono' })));
    // accelerator / brake bar: fills up (green) with drive effort, down (red) with braking; zero at the middle
    const pedal = el('div', { id: 'pedal', class: 'panel', title: 'Drive effort (up) and braking (down): hub torque share, regen and friction brake' },
      el('div', { class: 'dim', text: 'DRIVE' }),
      el('div', { class: 'vbar' }, ($.pedUp = el('i', { class: 'up' })), ($.pedDn = el('i', { class: 'dn' })), el('b')),
      el('div', { class: 'dim', text: 'BRAKE' }), span('ped', 'mono'), span('pedAcc', 'mono dim'));
    $.pedal = pedal;
    for (let i = 0; i < 6; i++) wheels.append(($[`w${i}`] = el('div', { class: 'mono' })));
    const right = el('div', { id: 'right', class: 'panel' },
      el('div', { class: 'h', text: 'Vehicle' }),
      g('Pack SoC', 'soc'), g('Pack power', 'pw'), g('Speed', 'spd'), g('Tip margin', 'tip'), g('Lift', 'lift'), g('Dock bank', 'bank'),
      el('div', { class: 'h', text: 'Wheel slip (FL FR ML MR RL RR)' }), wheels,
      el('div', { class: 'h', text: 'Traction control (torque share)' }), tcsRow,
      el('div', { class: 'h', text: 'Drive and stability' }), span('dyn', 'mono dyn'),
      el('div', { class: 'h', text: 'Navigation' }), span('nav', 'mono dyn'),
      el('div', { class: 'h', text: 'Status' }), span('status', 'mono'),
      el('div', { class: 'h', text: 'Site map' }), span('mapslot'),
    );

    // ---- overlays menu
    const ovl = el('div', { id: 'ovl', class: 'panel' }, el('div', { class: 'h', text: 'Engineering overlays' }));
    for (const o of OVERLAYS) {
      const cb = el('input', { type: 'checkbox', onchange: (e) => { const s = ctx.scene; if (!s) return; s.overlays.on[o.id] = (e.target as HTMLInputElement).checked; s.overlays.apply(); } });
      if (o.id === 'path' || o.id === 'hazards') cb.checked = true;
      ovl.append(el('label', {}, cb, o.label));
    }
    $.ovl = ovl;
    this.toasts = el('div', { id: 'toasts' });
    root.append(top, left, right, $.pedal!, ovl, this.toasts);
    // the side panels sit below the top bar whatever its height (it wraps on narrow windows)
    new ResizeObserver(() => root.style.setProperty('--top-h', `${top.offsetHeight}px`)).observe(top);
    this.renderLink();
    this.renderCam();
  }

  attach(r: Ready): void {
    this.minimap = new Minimap(r.terrain, r.scene);
    const slot = this.$.mapslot!;
    slot.replaceChildren(this.minimap.canvas);
  }

  toast(text: string, ok?: boolean): void {
    const t = el('div', { class: `toast ${ok === undefined ? '' : ok ? 'yes' : 'no'}`, text });
    this.toasts.append(t);
    while (this.toasts.childElementCount > 4) this.toasts.firstElementChild!.remove();
    setTimeout(() => t.remove(), ok === false ? 6500 : 3500);
  }

  private setTier(v: string): void {
    const s = this.ctx.scene; if (!s) return;
    if (v === 'auto') { s.governor.enabled = true; return; }
    s.governor.enabled = false;
    s.setTierIndex(TIERS.findIndex((t) => t.name === v));
  }

  toggleLink(): void { this.ctx.source = this.ctx.source === 'operator' ? 'local' : 'operator'; this.renderLink(); }
  private renderLink(): void {
    this.$.link!.textContent = this.ctx.source === 'operator' ? 'Link: Earth 2.6 s' : 'Link: local radio';
  }
  cycleCam(): void {
    const s = this.ctx.scene; if (!s) return;
    const order: CameraMode[] = ['chase', 'hero', 'free', 'top'];
    s.setCamMode(order[(order.indexOf(s.camMode) + 1) % order.length]!);
    this.renderCam();
  }
  private renderCam(): void { this.$.cam!.textContent = `Cam: ${this.ctx.scene?.camMode ?? 'chase'}`; }
  toggleOverlays(): void { this.$.ovl!.classList.toggle('open'); }

  /** Per frame: only the cheap frame-rate readout (twice a second) and the map. */
  frame(now: number, f: Float64Array | null): void {
    if (now - this.fpsT < 500) return;
    this.fpsT = now;
    const s = this.ctx.scene;
    if (s) {
      const gv = s.governor;
      this.$.fps!.textContent = `${fmt(gv.fps, 0)} fps · ${s.tier.name}${gv.enabled ? '' : ' (fixed)'} · ${s.calls} draws`;
      (this.$.tier as HTMLSelectElement).value = gv.enabled ? 'auto' : s.tier.name;
    }
    this.renderCam();
    this.minimap?.draw(f, this.ctx.ui ? { ...this.ctx.ui, path: this.ctx.path } : null);
  }

  /** At the UI rate (5 Hz). */
  update(u: UiState): void {
    const $ = this.$, w = u.world;
    $.mode!.textContent = w.mode.toUpperCase(); $.mode!.className = `badge ${w.mode}`;
    $.mode!.title = w.modeReason || w.safeReason;
    $.mission!.textContent = w.mission ? `${w.mission} · ${w.state}${w.held ? ' (held)' : ''}` : 'no mission';
    $['mission-note']!.textContent = w.note || (w.safeReason ? `safe: ${w.safeReason}` : '');
    $.time!.textContent = `T+ ${clock(w.t)}`;
    const sun = u.sun;
    $.sun!.textContent = ` sun ${fmt(sun.elev, 1)}° ${sun.day ? `day, sunset in ${hours(w.toSunset)}` : `night, sunrise in ${hours(w.toSunrise)}`}`;
    $.ach!.textContent = u.paused ? 'paused' : u.macro > 1 ? `macro ×${fmt(u.macro, 0)}` : `×${fmt(u.achieved, u.achieved < 10 ? 1 : 0)}`;
    $.pause!.classList.toggle('on', u.paused);
    WARPS.forEach((v, i) => this.warpBtns[i]!.classList.toggle('on', !u.paused && u.warp === v));
    for (const [id, b] of this.missionBtns) b.classList.toggle('on', w.mission === id);
    const nv = u.nav, frac = nv.steps ? (nv.step - (w.mission ? 0.5 : 0)) / nv.steps : 0;
    $.rprogBar!.style.width = `${Math.max(0, Math.min(1, frac)) * 100}%`;
    $.rstep!.textContent = w.mission ? `${w.mission} step ${nv.step}/${nv.steps}: ${nv.task}` : 'one press: next module → free port → dock';
    const crab = (nv.crab * 180) / Math.PI;
    $.nav!.innerHTML = [
      `rocks mapped ${nv.nHaz}, replans ${nv.replans}`,
      `guard ${nv.guard < 0 ? '<span class="ok">clear</span>' : nv.guard < 3 ? `<span class="bad">rock ${fmt(nv.guard, 1)} m</span>` : `<span class="warn">rock ${fmt(nv.guard, 1)} m</span>`}`,
      `crab ${Math.abs(crab) > 2 ? `<span class="warn">${fmt(crab, 1)}°</span>` : `${fmt(crab, 1)}°`} (VO slide compensation)`,
    ].join('<br>');
    const P = u.power;
    this.gauge('soc', P.soc, `${fmt(P.soc * 100, 1)} %`, P.soc < 0.2 ? 'var(--bad)' : P.soc < 0.35 ? 'var(--warn)' : 'var(--ok)');
    this.gauge('pw', Math.min(1, Math.abs(P.packW) / 60000), `${fmt(P.packW / 1000, 1)} kW`);
    const d = u.drive;
    this.gauge('spd', Math.abs(u.speed) / d.cap, `${fmt(u.speed, 2)} m/s`, Math.abs(u.speed) > d.cap * 1.02 ? 'var(--bad)' : undefined);
    const e = d.effort;
    $.pedUp!.style.height = `${Math.max(0, e) * 50}%`; $.pedDn!.style.height = `${Math.max(0, -e) * 50}%`;
    $.ped!.textContent = e >= 0 ? `+${fmt(e * 100, 0)}%` : `−${fmt(-e * 100, 0)}%`;
    $.ped!.style.color = e < -0.02 ? 'var(--bad)' : e > 0.02 ? 'var(--ok)' : '';
    $.pedAcc!.textContent = `${fmt(d.accel, 2)} m/s²`;
    for (let i = 0; i < 6; i++) {
      const t = $[`t${i}`]!, idler = i === 2 || i === 3, c = d.tcs[i] ?? 1;
      t.textContent = idler ? 'idle' : `${fmt(c * 100, 0)}%`;
      t.style.background = idler ? 'rgba(255,255,255,0.03)' : c < 0.6 ? 'rgba(248,113,113,0.35)' : c < 0.95 ? 'rgba(251,191,36,0.3)' : 'rgba(255,255,255,0.05)';
    }
    const kN = (i: number): string => fmt((u.loads[i] ?? 0) / 1000, 1);
    $.dyn!.innerHTML = [
      `set ${fmt(d.cmdV, 2)} / cap ${fmt(d.cap, 1)} m/s, accel cap ${fmt(d.accelCap, 2)}`,
      `accel ${fmt(d.accel, 2)} m/s², yaw ${fmt(d.yawRate * 180 / Math.PI, 1)}°/s`,
      `pitch ${fmt(d.pitch, 1)}°, roll ${fmt(d.roll, 1)}°, tip ${fmt(u.tip * 180 / Math.PI, 1)}°`,
      `counterweight ${d.ballastAuto ? '<span class="ok">auto</span>' : 'off'} x ${fmt(d.ballastX, 2)} z ${fmt(d.ballastZ, 2)} m`,
      `  → target x ${fmt(d.ballastTx, 2)} z ${fmt(d.ballastTz, 2)} m`,
      `grip ${d.grip < 0.95 ? `<span class="warn">${fmt(d.grip * 100, 0)}%</span>` : '100%'}, side slide ${fmt(d.slide * 100, 1)} cm/s`,
      `brake ${d.holding ? '<span class="warn">held</span>' : 'off'}, mass ${fmt(d.mass / 1000, 2)} t`,
      `hub torque kN·m ${[0, 1, 4, 5].map((i) => fmt((d.torque[i] ?? 0) / 1000, 1)).join(' ')}`,
      `loads kN ${[0, 1, 2, 3, 4, 5].map(kN).join(' ')}`,
    ].join('<br>');
    this.gauge('tip', Math.max(0, Math.min(1, u.tip / 0.6)), fmt(u.tip, 2), u.tip < 0.15 ? 'var(--bad)' : u.tip < 0.3 ? 'var(--warn)' : 'var(--ok)');
    this.gauge('lift', u.lift, `${fmt(u.lift * 100, 0)} %`);
    this.gauge('bank', u.dock.bankKwh / Math.max(1, u.dock.bankCapKwh), `${fmt(u.dock.bankKwh, 0)} kWh`);
    for (let i = 0; i < 6; i++) {
      // slip ratio is meaningless at a standstill (creep over ~0 wheel speed): show a dash instead of 100 %
      const still = Math.abs(u.speed) < 0.05, s = still ? 0 : u.slip[i] ?? 0, e = $[`w${i}`]!;
      e.textContent = still ? '–' : `${fmt(Math.abs(s) * 100, 0)}%`;
      e.style.background = Math.abs(s) > 0.3 ? 'rgba(248,113,113,0.35)' : Math.abs(s) > 0.15 ? 'rgba(251,191,36,0.3)' : 'rgba(255,255,255,0.05)';
    }
    const act = u.faults.filter((f) => f.active);
    $.status!.innerHTML = [
      `link ${w.linked ? '<span class="ok">up</span>' : '<span class="bad">down</span>'}, queue ${u.comms.pending}`,
      `${u.dock.coupled ? '<span class="ok">coupled to dock</span>' : 'not docked'}${w.survival ? ', <span class="warn">survival</span>' : ''}`,
      `faults ${act.length ? `<span class="bad">${act.map((f) => `${f.id}${f.inst ? `/${f.inst}` : ''}`).join(' ')}</span>` : '<span class="ok">none</span>'}`,
      `carrying ${w.carrying >= 0 ? `#${w.carrying}` : '—'}, berthed ${w.berthed}`,
      `scout ${u.scout.mode} ${fmt(u.scout.batt * 100, 0)} %`,
    ].join('<br>');
    if (w.estop) { $.mode!.textContent = 'E-STOP'; $.mode!.className = 'badge estop'; }
  }

  private gauge(id: string, frac: number, text: string, color?: string): void {
    const b = this.$[`${id}Bar`]!;
    b.style.width = `${Math.max(0, Math.min(1, frac)) * 100}%`;
    if (color) b.style.background = color;
    this.$[id]!.textContent = text;
  }

  get rootEl(): HTMLElement { return this.root; }
}
