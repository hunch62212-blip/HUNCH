// Browser entry. Starts the sim worker, measures the display refresh while the terrain is generated, picks the
// starting quality tier from the GPU, then runs one requestAnimationFrame loop: pull the newest sim frame, blend it,
// render, feed the governor. URL options: ?seed=N &sun=demo|real &phase0=0..1 &tier=low|medium|high|ultra &governor=off
import type { Command, MissionId } from '../exec/commands.ts';
import { W } from '../params/world.ts';
import { initCopilot } from './ai/copilot.ts';
import { SimBridge, type Ready } from './bridge.ts';
import { detectTier, GOVERNOR, refreshFromFrames, tierIndex, TIERS } from './render/quality.ts';
import { Scene3D } from './render/scene.ts';
import { Hud, type AppCtx } from './ui/hud.ts';
import { Input } from './ui/input.ts';
import { Judge } from './ui/judge.ts';
import type { StartOptions } from './worker/protocol.ts';

const q = new URLSearchParams(location.search);
const opts: StartOptions = {
  seed: Number(q.get('seed')) || W.seed,
  sun: q.get('sun') === 'demo' ? 'demo' : 'real',
  ...(q.get('phase0') !== null ? { phase0: Number(q.get('phase0')) } : {}),
};

function gpuInfo(): string {
  try {
    const c = document.createElement('canvas'), gl = c.getContext('webgl2');
    if (!gl) return 'no-webgl2';
    const ext = gl.getExtension('WEBGL_debug_renderer_info');
    const s = String(ext ? gl.getParameter(ext.UNMASKED_RENDERER_WEBGL) : gl.getParameter(gl.RENDERER));
    gl.getExtension('WEBGL_lose_context')?.loseContext();
    return s;
  } catch { return ''; }
}

const gpu = gpuInfo();
const bootText = document.getElementById('boot-text')!;
if (gpu === 'no-webgl2') bootText.textContent = 'This browser has no WebGL2. Use a current Chrome, Edge, Firefox or Safari.';
const nav = navigator as Navigator & { deviceMemory?: number };
const autoTier = detectTier({ gpu, platform: navigator.platform || '', ua: navigator.userAgent, touchPoints: navigator.maxTouchPoints || 0, ...(nav.deviceMemory ? { memoryGB: nav.deviceMemory } : {}), cores: navigator.hardwareConcurrency || 4 });
const forced = q.get('tier');
const startTier = forced && TIERS.some((t) => t.name === forced) ? tierIndex(forced) : autoTier;

const ui = document.getElementById('ui')!;
const bridge = new SimBridge();
const missionQueue: MissionId[] = [];

const recent = new Map<string, number>();
const ctx: AppCtx = {
  bridge, scene: null, ready: null, ui: null, path: null, opts, source: 'operator', events: [],
  async send(cmd: Command, source?: 'operator' | 'local' | 'judge') {
    const r = await bridge.cmd(cmd, source ?? ctx.source);
    const name = cmd.kind === 'mission' ? `${cmd.id}` : cmd.kind === 'fault' ? `fault ${cmd.op} ${cmd.id}${cmd.inst ? `/${cmd.inst}` : ''}` : cmd.kind;
    if (!r.accepted) ctx.toast(`${name} refused: ${r.reason}`, false);
    else if (cmd.kind !== 'drive') ctx.toast(`${name}: ${r.reason || 'accepted'}`, true);
    return r;
  },
  toast(text: string, ok?: boolean) {
    const now = performance.now();
    if ((recent.get(text) ?? -1e9) > now - 2000) return; // no repeats of a streamed refusal
    recent.set(text, now);
    hud.toast(text, ok);
  },
  restart(o: StartOptions) {
    missionQueue.length = 0; firstSent = false;
    Object.assign(ctx.opts, { singlePod: false, dirtySeal: false }, o);
    if (o.phase0 === undefined) delete ctx.opts.phase0;
    bootText.textContent = 'restarting';
    document.getElementById('boot')!.classList.remove('gone');
    bridge.restart(ctx.opts);
  },
  runScenario(o: StartOptions, missions: MissionId[]) { ctx.restart(o); missionQueue.push(...missions); },
  toggleJudge() {
    document.getElementById('ovl')?.classList.remove('open');
    judge.toggle();
  },
};
const hud = new Hud(ui, ctx);
const judge = new Judge(ctx);
ui.append(judge.root);
const input = new Input(ctx, hud);
judge.copilotPane = initCopilot(ctx);

// display refresh from the first frames (the governor's target is min(60, refresh))
const frameMs: number[] = [];
let refresh = 60;
let canvas = document.getElementById('view') as HTMLCanvasElement;

function build(r: Ready): void {
  if (ctx.scene) {
    // a restart: new canvas and renderer (the map may differ)
    const tier = ctx.scene.governor.tier, enabled = ctx.scene.governor.enabled;
    const overlayFlags = ctx.scene.overlays.on;
    ctx.scene.dispose();
    const c = document.createElement('canvas'); c.id = 'view'; canvas.replaceWith(c); canvas = c;
    ctx.scene = new Scene3D(canvas, r.terrain, r.scene, tier);
    ctx.scene.governor.enabled = enabled;
    Object.assign(ctx.scene.overlays.on, overlayFlags);
    ctx.scene.overlays.apply();
  } else {
    ctx.scene = new Scene3D(canvas, r.terrain, r.scene, startTier);
    if (forced || q.get('governor') === 'off') ctx.scene.governor.enabled = false;
  }
  ctx.scene.governor.cfg = { ...GOVERNOR, target: Math.min(60, refresh) };
  if (import.meta.env.DEV) (globalThis as { aegisScene?: unknown }).aegisScene = ctx.scene; // dev console / visual checks
  ctx.scene.resize(innerWidth, innerHeight);
  hud.attach(r);
}

bridge.onProgress = (t) => { bootText.textContent = t; };
bridge.onError = (m) => { bootText.textContent = `error: ${m.split('\n')[0]}`; console.error(m); hud.toast(`sim error: ${m.split('\n')[0]}`, false); };
bridge.onReady = (r) => {
  ctx.ready = r; ctx.events.length = 0; ctx.path = null; ctx.ui = null;
  build(r);
  document.getElementById('boot')!.classList.add('gone');
};
bridge.onUi = (u, evs) => {
  ctx.ui = u;
  if (u.path) { ctx.path = u.path; ctx.scene?.overlays.setPath(u.path, u.pathVersion); }
  ctx.scene?.overlays.setHazards(u.hazards, u.nHaz);
  const R = u.rad, M = u.maint;
  ctx.scene?.setService({
    louverV: R.louverV, louverB: R.louverB, cover: R.cover, dustV: R.dustV, dustB: R.dustB,
    failed: M.faults.map((f) => `${f.lru}:${f.key.split(':')[1] ?? '-'}`),
    swapping: M.swap ? `${M.swap.lru}:${M.swap.inst}` : null, swapFrac: M.swap ? 1 - M.swap.left / Math.max(1, M.swap.total) : 0,
  });
  for (const e of evs) {
    ctx.events.push(e);
    if (e.type === 'mission') {
      const d = e.data as { id: string; kind: string; reason: string };
      if (d.kind === 'done' || d.kind === 'abort' || d.kind === 'refused') hud.toast(`${d.id} ${d.kind}${d.reason ? `: ${d.reason}` : ''}`, d.kind === 'done');
      if (d.kind === 'done' && missionQueue[0] === d.id) { missionQueue.shift(); if (missionQueue[0]) void ctx.send({ kind: 'mission', id: missionQueue[0] }); }
      if (d.kind !== 'done' && d.kind !== 'start') missionQueue.length = 0;
    }
  }
  if (ctx.events.length > 6000) ctx.events.splice(0, ctx.events.length - 5000);
  // a scenario's first mission goes once the sim is up
  if (missionQueue.length && !firstSent) {
    firstSent = true;
    void ctx.send({ kind: 'mission', id: missionQueue[0]! }).then((r) => { if (!r.accepted) missionQueue.length = 0; });
  }
  hud.update(u);
  judge.update(performance.now());
};
let firstSent = false;

bridge.start(opts);

addEventListener('resize', () => ctx.scene?.resize(innerWidth, innerHeight));

let last = performance.now();
function loop(now: number): void {
  requestAnimationFrame(loop);
  const dt = now - last; last = now;
  if (frameMs.length < 90) { frameMs.push(dt); if (frameMs.length === 90) { refresh = refreshFromFrames(frameMs); if (ctx.scene) ctx.scene.governor.cfg = { ...GOVERNOR, target: Math.min(60, refresh) }; } }
  input.tick(now);
  const f = bridge.poll(now);
  const s = ctx.scene;
  if (s && f) s.render(f, dt, ctx.ui?.world.linked ?? true);
  hud.frame(now, f);
}
requestAnimationFrame(loop);

// handle for debugging and automated checks (read-only use)
(globalThis as unknown as { aegis: unknown }).aegis = { ctx, bridge, get scene() { return ctx.scene; }, gpu, autoTier, get refresh() { return refresh; } };
