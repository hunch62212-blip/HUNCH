// FPS and screenshot bench for the max tier: headless Chrome with the real GPU, 1920x1080 at dpr 1.
// Needs the dev server on :5174. Usage: node scripts/fps-bench.mjs [shotDir] [--drive]
import { spawn } from 'node:child_process';
import { mkdtempSync, mkdirSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

const shotDir = process.argv[2] && !process.argv[2].startsWith('--') ? process.argv[2] : null;
const drive = process.argv.includes('--drive');
const url = 'http://localhost:5174/?tier=max&governor=off';
const profile = mkdtempSync(join(tmpdir(), 'fps-bench-'));
const chrome = spawn('/Applications/Google Chrome.app/Contents/MacOS/Google Chrome', [
  '--headless=new', '--use-angle=metal', '--enable-gpu', '--ignore-gpu-blocklist', '--window-size=1920,1080',
  '--remote-debugging-port=0', `--user-data-dir=${profile}`, '--no-first-run', 'about:blank',
], { stdio: ['ignore', 'ignore', 'pipe'] });

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const port = await new Promise((resolve, reject) => {
  let buf = '';
  chrome.stderr.on('data', (d) => { buf += d; const m = buf.match(/ws:\/\/127\.0\.0\.1:(\d+)\//); if (m) resolve(m[1]); });
  setTimeout(() => reject(new Error('chrome did not start')), 30000);
});

try {
  const page = (await (await fetch(`http://127.0.0.1:${port}/json/list`)).json()).find((t) => t.type === 'page');
  const ws = new WebSocket(page.webSocketDebuggerUrl);
  await new Promise((r) => { ws.onopen = r; });
  let id = 0; const pending = new Map(); const errors = [];
  ws.onmessage = (e) => {
    const m = JSON.parse(e.data);
    if (m.id) { pending.get(m.id)?.(m); pending.delete(m.id); return; }
    if (m.method === 'Runtime.exceptionThrown') errors.push(m.params.exceptionDetails.exception?.description ?? m.params.exceptionDetails.text);
    if (m.method === 'Runtime.consoleAPICalled' && m.params.type === 'error') errors.push(m.params.args.map((a) => a.value ?? a.description).join(' '));
  };
  const send = (method, params = {}) => new Promise((resolve) => { pending.set(++id, resolve); ws.send(JSON.stringify({ id, method, params })); });
  const js = async (expression) => (await send('Runtime.evaluate', { expression, awaitPromise: true, returnByValue: true })).result?.result?.value;
  const key = async (code, k) => { for (const type of ['keyDown', 'keyUp']) await send('Input.dispatchKeyEvent', { type, code, key: k }); };

  await send('Runtime.enable'); await send('Page.enable');
  await send('Emulation.setDeviceMetricsOverride', { width: 1920, height: 1080, deviceScaleFactor: 1, mobile: false });
  await send('Page.navigate', { url });
  let ready = false;
  for (let i = 0; i < 240 && !ready; i++) { await sleep(1000); ready = await js(`!!window.aegis?.scene && document.getElementById('boot').classList.contains('gone')`); }
  if (!ready) throw new Error(`sim not ready: ${errors.join('; ')}`);
  await sleep(8000);
  if (drive) { await key('KeyF', 'f'); await sleep(12000); }

  const out = {};
  for (let i = 0; i < 5; i++) {
    const cam = await js('window.aegis.scene.camMode');
    await sleep(2500);
    out[cam] = await js(`new Promise((res) => { let n = 0; const t0 = performance.now(); (function f() { n++; const dt = performance.now() - t0; if (dt < 4000) requestAnimationFrame(f); else res(Math.round(n / dt * 10000) / 10); })(); })`);
    if (shotDir) {
      mkdirSync(shotDir, { recursive: true });
      const shot = await send('Page.captureScreenshot', { format: 'png' });
      writeFileSync(join(shotDir, `${cam}${drive ? '-drive' : ''}.png`), Buffer.from(shot.result.data, 'base64'));
    }
    await key('KeyC', 'c');
    await sleep(500);
  }
  console.log(JSON.stringify({ tier: 'max', drive, fps: out, min: Math.min(...Object.values(out)), errors: errors.slice(0, 5) }));
  ws.close();
} finally {
  chrome.kill();
  await sleep(500);
  rmSync(profile, { recursive: true, force: true });
}
