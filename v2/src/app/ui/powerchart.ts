// Rolling chart of electrical power: what comes in (dock, solar, regen braking) above the zero line, what the rover
// draws below it. One sample per UI update (5 Hz), so the window is the last 60 s of wall time at any time warp.
import type { UiState } from '../worker/protocol.ts';
import { el, fmt } from './dom.ts';

const N = 300, W = 240, H = 96;
const SERIES = [
  { key: 'dockW', label: 'dock', color: '#60a5fa' },
  { key: 'solarW', label: 'solar', color: '#fbbf24' },
  { key: 'regenW', label: 'regen', color: '#4ade80' },
  { key: 'outW', label: 'out', color: '#f87171' },
] as const;

export class PowerChart {
  private readonly canvas = el('canvas', { id: 'pchart', width: String(W), height: String(H) });
  private readonly legend = el('div', { class: 'mono dyn' });
  readonly root = el('div', { title: 'Power in (above the line) and out (below), last 60 s' }, this.canvas, this.legend);
  private readonly hist = SERIES.map(() => new Float64Array(N));
  private n = 0; private t = 0;

  push(u: UiState): void {
    const P = u.power, t = u.world.t;
    if (t < this.t) this.n = 0; // restart or restore
    this.t = t;
    if (!u.paused) {
      const i = this.n++ % N;
      SERIES.forEach((s, k) => { this.hist[k]![i] = P[s.key]; });
      this.draw();
    }
    const kw = (w: number): string => `${fmt(w / 1000, 1)} kW`;
    const net = P.dockW + P.solarW + P.regenW - P.outW;
    this.legend.innerHTML = SERIES.map((s) => `<span style="color:${s.color}">${s.label} ${kw(P[s.key])}</span>`).join(' · ')
      + `<br>pack ${Math.abs(net) < 50 ? 'holding' : `${net > 0 ? 'charging' : 'draining'} ${kw(Math.abs(net))}`}${P.dumpW > 50 ? `, brakes burn ${kw(P.dumpW)}` : ''}`;
  }

  private draw(): void {
    const g = this.canvas.getContext('2d');
    if (!g) return;
    const count = Math.min(this.n, N), first = this.n - count, mid = H / 2;
    const at = (k: number, j: number): number => this.hist[k]![(first + j) % N]!;
    let max = 1000;
    for (let j = 0; j < count; j++) max = Math.max(max, at(0, j) + at(1, j) + at(2, j), at(3, j));
    const scale = (mid - 4) / max, dx = W / N;
    g.clearRect(0, 0, W, H);
    for (let j = 0; j < count; j++) {
      const x = W - (count - j) * dx;
      let y = mid;
      for (let k = 0; k < 3; k++) { // sources stacked upwards
        const h = at(k, j) * scale;
        g.fillStyle = SERIES[k]!.color; g.fillRect(x, y - h, dx + 0.5, h); y -= h;
      }
      g.fillStyle = SERIES[3].color; g.fillRect(x, mid, dx + 0.5, at(3, j) * scale);
    }
    g.fillStyle = 'rgba(255,255,255,0.35)'; g.fillRect(0, mid, W, 1);
    g.font = '10px monospace';
    g.fillText(`+${fmt(max / 1000, 0)} kW`, 2, 10); g.fillText(`−${fmt(max / 1000, 0)} kW`, 2, H - 3);
  }
}
