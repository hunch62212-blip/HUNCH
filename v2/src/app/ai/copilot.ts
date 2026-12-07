// Optional AI copilot (judge panel, Copilot tab). The operator pastes their own Anthropic API key at runtime; it is
// kept in sessionStorage for this tab only and is never written to the repo, the URL or a report. The copilot reads a
// short summary of the sim state, answers questions, and may PROPOSE commands with the propose_command tool. A
// proposal is only a card: nothing reaches the rover until the operator presses Send, and then it goes through the
// normal command bus (same link delay, same preconditions, same refusal reasons as a button press).
// The SDK is loaded on first use so the main bundle does not grow for users who never open the copilot.
import type Anthropic from '@anthropic-ai/sdk';
import { MISSION_IDS, MISSIONS, type Command, type MissionId } from '../../exec/commands.ts';
import type { AppCtx } from '../ui/hud.ts';
import { el } from '../ui/dom.ts';

const KEY_STORE = 'aegis.copilot.key';
const MODEL = 'claude-opus-5-5';

const KINDS = ['stop', 'estop', 'reset', 'mission', 'abort', 'hold', 'resume', 'lift', 'arm', 'scout', 'survival', 'covers', 'eds', 'maint'] as const;

const TOOLS: Anthropic.Beta.BetaTool[] = [{
  name: 'propose_command',
  description: 'Propose one rover command to the operator. The operator sees it as a card and decides whether to send it; it is not executed by this call. Use it only when a command would clearly help, and give the reason in one sentence.',
  strict: true,
  input_schema: {
    type: 'object',
    additionalProperties: false,
    required: ['kind', 'reason'],
    properties: {
      kind: { type: 'string', enum: [...KINDS], description: 'Command kind.' },
      reason: { type: 'string', description: 'One sentence the operator reads before deciding.' },
      mission: { type: 'string', enum: [...MISSION_IDS], description: 'For kind "mission": the mission id.' },
      lift: { type: 'number', description: 'For kind "lift": carriage set point 0..1.' },
      arm: { type: 'string', enum: ['pick', 'place'], description: 'For kind "arm".' },
      scout: { type: 'string', enum: ['lead', 'hold', 'recall'], description: 'For kind "scout".' },
      survival: { type: 'string', enum: ['auto', 'on', 'off'], description: 'For kind "survival".' },
      covers: { type: 'string', enum: ['auto', 'open', 'closed'], description: 'For kind "covers": radiator dust cover mode.' },
      maint: { type: 'string', enum: ['swap', 'cancel'], description: 'For kind "maint": swap the unit behind a detected fault, or cancel the swap under way.' },
      fault: { type: 'string', description: 'For kind "maint" with "swap": the fault key from the state summary, e.g. "mc:FL".' },
    },
  },
}];

interface Proposal { kind: string; reason: string; mission?: string; lift?: number; arm?: string; scout?: string; survival?: string; covers?: string; maint?: string; fault?: string }

/** Turns a tool input into a command, or null when a field is missing or out of range. */
export function toCommand(p: Proposal): Command | null {
  switch (p.kind) {
    case 'stop': case 'estop': case 'reset': case 'abort': case 'hold': case 'resume': return { kind: p.kind };
    case 'mission': return (MISSION_IDS as readonly string[]).includes(p.mission ?? '') ? { kind: 'mission', id: p.mission as MissionId } : null;
    case 'lift': return typeof p.lift === 'number' && p.lift >= 0 && p.lift <= 1 ? { kind: 'lift', s: p.lift } : null;
    case 'arm': return p.arm === 'pick' || p.arm === 'place' ? { kind: 'arm', op: p.arm } : null;
    case 'scout': return p.scout === 'lead' || p.scout === 'hold' || p.scout === 'recall' ? { kind: 'scout', mode: p.scout } : null;
    case 'survival': return p.survival === 'auto' || p.survival === 'on' || p.survival === 'off' ? { kind: 'survival', mode: p.survival } : null;
    case 'covers': return p.covers === 'auto' || p.covers === 'open' || p.covers === 'closed' ? { kind: 'covers', mode: p.covers } : null;
    case 'eds': return { kind: 'eds' };
    case 'maint': return p.maint === 'cancel' ? { kind: 'maint', op: 'cancel' } : p.maint === 'swap' && p.fault ? { kind: 'maint', op: 'swap', key: p.fault } : null;
    default: return null;
  }
}

const SYSTEM = [
  'You are the copilot for AEGIS-V2, a simulator of a 5000 kg six-wheel rocker-bogie lunar cargo rover that carries',
  '12 m habitat modules (up to 14.9 t) under its belly from a landing pad to habitat ports, and parks on a power dock',
  'through the 354 h lunar night. Commands from Earth arrive after a 2.6 s light-time delay and are checked again on',
  'arrival; refusals come back with a reason. Help the operator understand state, refusals, faults and energy, and',
  'propose commands with propose_command when one would help. Never claim a command was sent: the operator decides.',
  'Keep answers short and concrete, using the numbers in the state summary.',
  '',
  'Missions:',
  ...MISSIONS.map((m) => `- ${m.id} ${m.title}: ${m.text}`),
].join('\n');

function stateSummary(ctx: AppCtx): string {
  const u = ctx.ui;
  if (!u) return 'Sim not running yet.';
  const w = u.world, p = u.power;
  const faults = u.faults.filter((f) => f.active).map((f) => `${f.id}${f.inst ? `/${f.inst}` : ''} ${f.title} (${f.severity})`);
  const recent = ctx.events.slice(-12).map((e) => `${e.t.toFixed(1)}s ${e.type} ${JSON.stringify(e.data)}`);
  return [
    `t = ${w.t.toFixed(1)} s, mode ${w.mode}${w.modeReason ? ` (${w.modeReason})` : ''}, mission ${w.mission || 'none'} / ${w.state}${w.note ? ` (${w.note})` : ''}`,
    `pose x ${w.x.toFixed(1)} m z ${w.z.toFixed(1)} m, speed ${u.speed.toFixed(2)} m/s, tip margin ${u.tip.toFixed(2)}, lift ${u.lift.toFixed(2)}`,
    `SoC ${(p.soc * 100).toFixed(1)} %, pack ${(p.packW / 1000).toFixed(1)} kW, survival ${p.survival}, docked ${w.docked}, carrying ${w.carrying >= 0 ? w.carrying : 'none'}, berthed ${w.berthed}`,
    `sun elevation ${u.sun.elev.toFixed(1)} deg (${u.sun.day ? 'day' : 'night'}), dock bank ${u.dock.bankKwh.toFixed(0)}/${u.dock.bankCapKwh.toFixed(0)} kWh`,
    `link ${u.comms.linked ? 'up' : 'DOWN'}, ${u.comms.pending} commands in flight, operator source ${ctx.source}`,
    `active faults: ${faults.length ? faults.join('; ') : 'none'}`,
    `radiators: vault ${u.rad.vaultC.toFixed(1)} C, battery ${u.rad.batC.toFixed(1)} C, covers ${(u.rad.cover * 100).toFixed(0)} % open (${u.rad.coverFail ? 'drive failed' : u.rad.coverMode}), dust ${(u.rad.dustV * 100).toFixed(0)} % side / ${(u.rad.dustB * 100).toFixed(0)} % top, wax ${(u.rad.wax * 100).toFixed(0)} % melted`,
    `maintenance: ${u.maint.swap ? `swapping ${u.maint.swap.lru} ${u.maint.swap.inst}, ${(u.maint.swap.left / 60).toFixed(1)} min left` : 'no swap under way'}; swappable faults: ${u.maint.faults.map((f) => `${f.key} -> ${f.lru} (${f.where} ${f.minutes} min${f.why ? `, not now: ${f.why}` : ''})`).join('; ') || 'none'}`,
    'recent events:', ...recent,
  ].join('\n');
}

export function initCopilot(ctx: AppCtx): HTMLElement {
  const log = el('div', { class: 'cp-log' });
  const keyIn = el('input', { type: 'password', placeholder: 'Anthropic API key (kept in this tab only)', autocomplete: 'off' }) as HTMLInputElement;
  const q = el('textarea', { rows: '2', placeholder: 'Ask about the rover, a refusal, a fault, the energy budget…' }) as HTMLTextAreaElement;
  const sendBtn = el('button', { text: 'Ask' }) as HTMLButtonElement;
  const keyRow = el('div', { class: 'row' }, keyIn, el('button', { text: 'Use key', onclick: () => { const k = keyIn.value.trim(); if (k) { sessionStorage.setItem(KEY_STORE, k); keyIn.value = ''; refreshKey(); } } }));
  const forget = el('button', { text: 'Forget key', onclick: () => { sessionStorage.removeItem(KEY_STORE); client = null; refreshKey(); } });
  const keyState = el('span', { class: 'dim' });
  const root = el('div', { class: 'copilot' },
    el('p', { class: 'dim', text: 'Optional. Uses your own Anthropic API key, sent only to api.anthropic.com from this browser and kept in sessionStorage until the tab closes. Proposed commands need your confirmation.' }),
    keyRow, el('div', { class: 'row' }, keyState, forget), log, el('div', { class: 'row' }, q, sendBtn));

  let client: Anthropic | null = null;
  const history: Anthropic.Beta.BetaMessageParam[] = [];
  // tool_use ids still waiting for a decision; their results go at the start of the next user turn
  const pending = new Map<string, string>();
  let busy = false;

  function refreshKey(): void {
    const has = !!sessionStorage.getItem(KEY_STORE);
    keyState.textContent = has ? 'Key set for this tab.' : 'No key set.';
    keyRow.style.display = has ? 'none' : '';
    forget.style.display = has ? '' : 'none';
    sendBtn.disabled = !has || busy;
  }
  refreshKey();

  const line = (cls: string, text: string): HTMLElement => { const d = el('div', { class: cls, text }); log.append(d); log.scrollTop = log.scrollHeight; return d; };

  function card(id: string, p: Proposal): void {
    const cmd = toCommand(p);
    const label = cmd ? (cmd.kind === 'mission' ? `mission ${cmd.id}` : `${cmd.kind}${'s' in cmd ? ` ${cmd.s}` : 'op' in cmd ? ` ${cmd.op}` : 'mode' in cmd ? ` ${cmd.mode}` : ''}`) : `${p.kind} (incomplete)`;
    const status = el('span', { class: 'dim' });
    const send = el('button', { text: 'Send', onclick: async () => {
      if (!cmd) return;
      send.disabled = dismiss.disabled = true;
      const r = await ctx.send(cmd);
      const text = r.accepted ? `sent: ${r.reason || 'accepted'}` : `refused: ${r.reason}`;
      status.textContent = text; pending.set(id, `Operator sent it. Result: ${text}`);
    } }) as HTMLButtonElement;
    const dismiss = el('button', { text: 'Dismiss', onclick: () => { send.disabled = dismiss.disabled = true; status.textContent = 'dismissed'; pending.set(id, 'Operator dismissed the proposal.'); } }) as HTMLButtonElement;
    if (!cmd) { send.disabled = true; pending.set(id, 'Proposal was incomplete (missing or invalid field) and could not be sent.'); }
    else pending.set(id, 'Operator has not decided yet.');
    log.append(el('div', { class: 'cp-card' }, el('b', { text: `Proposed: ${label}` }), el('div', { text: p.reason }), el('div', { class: 'row' }, send, dismiss, status)));
    log.scrollTop = log.scrollHeight;
  }

  async function ask(): Promise<void> {
    const text = q.value.trim();
    const key = sessionStorage.getItem(KEY_STORE);
    if (!text || !key || busy) return;
    busy = true; sendBtn.disabled = true; q.value = '';
    line('cp-user', text);
    const content: Anthropic.Beta.BetaContentBlockParam[] = [];
    for (const [id, result] of pending) content.push({ type: 'tool_result', tool_use_id: id, content: result });
    pending.clear();
    content.push({ type: 'text', text: `Current sim state:\n${stateSummary(ctx)}\n\nOperator: ${text}` });
    history.push({ role: 'user', content });
    const wait = line('dim', 'thinking…');
    try {
      const { default: Anthropic } = await import('@anthropic-ai/sdk');
      client ??= new Anthropic({ apiKey: key, dangerouslyAllowBrowser: true });
      const res = await client.beta.messages.create({
        model: MODEL,
        max_tokens: 16000,
        betas: ['server-side-fallback-2026-07-01'],
        fallbacks: 'default',
        output_config: { effort: 'medium' },
        system: SYSTEM,
        tools: TOOLS,
        messages: history,
      });
      wait.remove();
      history.push({ role: 'assistant', content: res.content }); // whole content, unedited
      if (res.stop_reason === 'refusal') { line('cp-err', `The model declined this request${res.stop_details?.category ? ` (${res.stop_details.category})` : ''}.`); return; }
      for (const b of res.content) {
        if (b.type === 'text' && b.text.trim()) line('cp-bot', b.text);
        else if (b.type === 'tool_use' && b.name === 'propose_command') card(b.id, b.input as Proposal);
      }
      if (res.stop_reason === 'max_tokens') line('cp-err', 'Reply was cut off at the token limit.');
    } catch (e) {
      wait.remove();
      history.pop(); // drop the unanswered user turn; its tool results go out again with the next question
      for (const c of content) if (c.type === 'tool_result') pending.set(c.tool_use_id, typeof c.content === 'string' ? c.content : 'Operator has not decided yet.');
      const { default: Anthropic } = await import('@anthropic-ai/sdk');
      if (e instanceof Anthropic.AuthenticationError) { sessionStorage.removeItem(KEY_STORE); client = null; line('cp-err', 'The key was rejected. Enter a valid key.'); }
      else if (e instanceof Anthropic.RateLimitError) line('cp-err', 'Rate limited; try again shortly.');
      else if (e instanceof Anthropic.APIError) line('cp-err', `API error ${e.status ?? ''}: ${e.message}`);
      else line('cp-err', `Request failed: ${e instanceof Error ? e.message : String(e)}`);
    } finally {
      busy = false; refreshKey();
    }
  }

  sendBtn.addEventListener('click', () => void ask());
  q.addEventListener('keydown', (e) => { if (e.key === 'Enter' && !e.shiftKey) { e.preventDefault(); void ask(); } });
  return root;
}
