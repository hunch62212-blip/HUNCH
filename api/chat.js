// Vercel serverless function: the AEGIS-V1 website copilot. Claude Haiku 5.5 at low effort, key stays server-side.
// The browser sends only { question, state, history }; the system prompt is built here, so the endpoint cannot
// be used as a free general-purpose proxy. Set ANTHROPIC_API_KEY in the Vercel project settings.
import { createHmac, timingSafeEqual } from 'node:crypto';
import Anthropic from '@anthropic-ai/sdk';
import { systemPrompt } from '../src/ai/copilot.js';

const MODEL = 'claude-haiku-5-5';
const MAX_Q = 600, MAX_STATE = 12000, MAX_HIST = 6, PER_MIN = 12;
const MAX_QUESTIONS = 5;        // per visitor: signed cookie, plus a per-IP count as a backstop (best effort, resets on cold start)
const COOKIE = 'aegis_q', DAY = 86400;
const ipCount = new Map();
const hits = new Map(); // best-effort per-instance rate limit

const EXTRA = `\nYou are also answering visitors of the public AEGIS-V1 website who may be new to the project: explain simply, stay on the topic of the rover, this simulator and the NASA HUNCH project, and decline unrelated requests.`;

let client;
const sign = (n) => createHmac('sha256', process.env.ANTHROPIC_API_KEY).update(`aegis:${n}`).digest('hex').slice(0, 24);
function cookieCount(req) {
  const m = /(?:^|;\s*)aegis_q=(\d+)\.([0-9a-f]+)/.exec(req.headers.cookie || '');
  if (!m) return 0;
  const a = Buffer.from(m[2]), b = Buffer.from(sign(m[1]));
  return a.length === b.length && timingSafeEqual(a, b) ? Number(m[1]) : MAX_QUESTIONS; // tampered cookie = used up
}
function limited(ip) {
  const now = Date.now(), a = (hits.get(ip) || []).filter((t) => now - t < 60000);
  a.push(now); hits.set(ip, a);
  if (hits.size > 5000) hits.clear();
  return a.length > PER_MIN;
}

export default async function handler(req, res) {
  if (req.method === 'GET') return res.status(200).json({ ok: true, model: MODEL });
  if (req.method !== 'POST') return res.status(405).json({ error: 'POST only' });
  if (!process.env.ANTHROPIC_API_KEY) return res.status(503).json({ error: 'ANTHROPIC_API_KEY not set' });
  const ip = String(req.headers['x-forwarded-for'] || 'x').split(',')[0].trim();
  if (limited(ip)) return res.status(429).json({ error: 'too many requests, wait a minute' });

  const used = Math.max(cookieCount(req), ipCount.get(ip) || 0);
  if (used >= MAX_QUESTIONS) return res.status(429).json({ error: `Question limit reached (${MAX_QUESTIONS} per visitor).`, limit: true, remaining: 0 });

  const b = typeof req.body === 'string' ? JSON.parse(req.body || '{}') : req.body || {};
  const question = String(b.question || '').slice(0, MAX_Q);
  if (!question) return res.status(400).json({ error: 'question required' });
  const state = JSON.stringify(b.state ?? {}).slice(0, MAX_STATE);
  const history = (Array.isArray(b.history) ? b.history : []).slice(-MAX_HIST)
    .filter((m) => m && (m.role === 'user' || m.role === 'assistant'))
    .map((m) => ({ role: m.role, content: String(m.content).slice(0, 1500) }));

  try {
    client ||= new Anthropic();
    const r = await client.messages.create({
      model: MODEL,
      max_tokens: 700,
      output_config: { effort: 'low' },
      system: systemPrompt() + EXTRA,
      messages: [...history, { role: 'user', content: `STATE:\n${state}\n\nOPERATOR: ${question}` }],
    });
    if (r.stop_reason === 'refusal') return res.status(200).json({ content: JSON.stringify({ reply: 'I cannot help with that.', commands: [] }) });
    const n = used + 1;
    ipCount.set(ip, n); if (ipCount.size > 5000) ipCount.clear();
    res.setHeader('Set-Cookie', `${COOKIE}=${n}.${sign(n)}; Path=/; Max-Age=${DAY * 30}; HttpOnly; Secure; SameSite=Lax`);
    const text = r.content.filter((c) => c.type === 'text').map((c) => c.text).join('');
    return res.status(200).json({ content: text, remaining: MAX_QUESTIONS - n });
  } catch (e) {
    return res.status(e instanceof Anthropic.APIError ? 502 : 500).json({ error: e.message });
  }
}
