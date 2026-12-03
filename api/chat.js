// Vercel serverless function: the AEGIS-V1 website copilot. Claude Haiku 5.5 at low effort, key stays server-side.
// The browser sends only { question, state, history }; the system prompt is built here, so the endpoint cannot
// be used as a free general-purpose proxy. Set ANTHROPIC_API_KEY in the Vercel project settings.
import Anthropic from '@anthropic-ai/sdk';
import { systemPrompt } from '../src/ai/copilot.js';

const MODEL = 'claude-haiku-5-5';
const MAX_Q = 600, MAX_STATE = 12000, MAX_HIST = 6, PER_MIN = 12;
const hits = new Map(); // best-effort per-instance rate limit

const EXTRA = `\nYou are also answering visitors of the public AEGIS-V1 website who may be new to the project: explain simply, stay on the topic of the rover, this simulator and the NASA HUNCH project, and decline unrelated requests.`;

let client;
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
    const text = r.content.filter((c) => c.type === 'text').map((c) => c.text).join('');
    return res.status(200).json({ content: text });
  } catch (e) {
    return res.status(e instanceof Anthropic.APIError ? 502 : 500).json({ error: e.message });
  }
}
