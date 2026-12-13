// Site map: a hillshade of the heightfield drawn once, with the site, cargo, path, hazards and the rover drawn
// over it at the UI rate (5 Hz). Click to centre on a point; the view follows the rover with a 600 m window.
import type { StaticScene, TerrainData, UiState } from '../worker/protocol.ts';
import { F } from '../worker/frame.ts';

export class Minimap {
  readonly canvas: HTMLCanvasElement;
  private readonly shade: HTMLCanvasElement;
  private readonly d: TerrainData; private readonly sc: StaticScene;
  span = 700; // metres across

  constructor(d: TerrainData, sc: StaticScene) {
    this.d = d; this.sc = sc;
    this.canvas = document.createElement('canvas'); this.canvas.id = 'minimap'; this.canvas.width = this.canvas.height = 256;
    this.canvas.title = 'Site map (scroll to zoom)';
    this.canvas.addEventListener('wheel', (e) => { e.preventDefault(); this.span = Math.max(150, Math.min(2 * d.half, this.span * (e.deltaY > 0 ? 1.2 : 1 / 1.2))); }, { passive: false });
    // hillshade at 512^2 of the whole map, sun from the north-west
    const R = 512, c = document.createElement('canvas'); c.width = c.height = R;
    const g = c.getContext('2d')!, img = g.createImageData(R, R), n = d.n, h = d.h, step = (n - 1) / (R - 1);
    let lo = Infinity, hi = -Infinity;
    for (let i = 0; i < h.length; i += 7) { const v = h[i]!; if (v < lo) lo = v; if (v > hi) hi = v; }
    for (let j = 0; j < R; j++) for (let i = 0; i < R; i++) {
      const x = Math.min(n - 2, Math.round(i * step)), z = Math.min(n - 2, Math.round(j * step));
      const a = h[z * n + x]!, dx = h[z * n + x + 1]! - a, dz = h[(z + 1) * n + x]! - a;
      const s = Math.max(0, Math.min(1, 0.55 + (-dx - dz) * 0.9 / d.spacing));
      const e = (a - lo) / Math.max(1, hi - lo);
      const v = Math.round(40 + 150 * s * (0.7 + 0.3 * e));
      const o = 4 * (j * R + i);
      img.data[o] = v * 0.36 - 14; img.data[o + 1] = v * 0.72 - 12; img.data[o + 2] = v * 0.87 - 8; img.data[o + 3] = 255;
    }
    g.putImageData(img, 0, 0);
    this.shade = c;
  }

  draw(f: Float64Array | null, ui: UiState | null): void {
    const c = this.canvas.getContext('2d')!, W = this.canvas.width, d = this.d;
    const cx = f ? f[F.x]! : this.sc.site.start.x, cz = f ? f[F.z]! : this.sc.site.start.z;
    const k = W / this.span, x0 = cx - this.span / 2, z0 = cz - this.span / 2;
    const px = (x: number): number => (x - x0) * k, pz = (z: number): number => (z - z0) * k;
    c.fillStyle = '#111'; c.fillRect(0, 0, W, W);
    const R = this.shade.width, m = R / (2 * d.half);
    c.drawImage(this.shade, (x0 + d.half) * m, (z0 + d.half) * m, this.span * m, this.span * m, 0, 0, W, W);
    // World-anchored survey grid with a scale that follows zoom.
    const step = this.span > 1600 ? 500 : this.span > 400 ? 100 : 50;
    c.strokeStyle = 'rgba(115,224,255,0.17)';
    c.beginPath();
    for (let x = Math.ceil(x0 / step) * step; x <= x0 + this.span; x += step) { c.moveTo(px(x), 0); c.lineTo(px(x), W); }
    for (let z = Math.ceil(z0 / step) * step; z <= z0 + this.span; z += step) { c.moveTo(0, pz(z)); c.lineTo(W, pz(z)); }
    c.stroke();
    const s = this.sc.site;
    // pad, habitat ports, dock, relay
    c.strokeStyle = 'rgba(255,255,255,0.35)'; c.lineWidth = 1;
    c.beginPath(); c.arc(px(s.pad.x), pz(s.pad.z), 60 * k, 0, 7); c.stroke();
    c.fillStyle = '#e5e7eb'; c.fillRect(px(s.hab.x) - 4, pz(s.hab.z) - 4, 8, 8);
    c.fillStyle = '#facc15'; c.fillRect(px(s.dock.x) - 3, pz(s.dock.z) - 3, 6, 6);
    c.fillStyle = '#a78bfa'; c.beginPath(); c.arc(px(s.relay.x), pz(s.relay.z), 3, 0, 7); c.fill();
    if (f) {
      // cargo
      const nC = f[F.nCargo]!;
      for (let i = 0; i < nC; i++) {
        const o = F.cargo + 5 * i, ph = f[o + 4]!;
        c.fillStyle = ph === 2 ? '#22c55e' : ph === 1 ? '#46e0ff' : '#f59e0b';
        c.fillRect(px(f[o]!) - 2.5, pz(f[o + 2]!) - 2.5, 5, 5);
      }
    }
    if (ui) {
      if (ui.path && ui.path.length >= 4) {
        c.save(); c.lineJoin = 'round'; c.lineCap = 'round'; c.beginPath();
        for (let i = 0; i < ui.path.length; i += 2) { const X = px(ui.path[i]!), Z = pz(ui.path[i + 1]!); if (i) c.lineTo(X, Z); else c.moveTo(X, Z); }
        c.strokeStyle = '#0a222b'; c.lineWidth = 3.5; c.stroke();
        c.strokeStyle = '#36f5e1'; c.lineWidth = 1.8; c.stroke();
        const end = ui.path.length;
        c.beginPath(); c.arc(px(ui.path[end - 2]!), pz(ui.path[end - 1]!), 3.6, 0, Math.PI * 2);
        c.fillStyle = '#0a222b'; c.fill(); c.stroke(); c.restore();
      }
      c.fillStyle = 'rgba(248,113,113,0.85)';
      for (let i = 0; i < ui.nHaz; i++) c.fillRect(px(ui.hazards[3 * i]!) - 1.5, pz(ui.hazards[3 * i + 1]!) - 1.5, 3, 3);
    }
    if (f) {
      // rover: arrow along heading (yaw from the quaternion, about +Y)
      const qx = f[F.qx]!, qy = f[F.qy]!, qz = f[F.qz]!, qw = f[F.qw]!;
      const yaw = Math.atan2(2 * (qw * qy + qx * qz), 1 - 2 * (qy * qy + qz * qz));
      const X = px(cx), Z = pz(cz), fx = Math.cos(yaw), fz = -Math.sin(yaw);
      c.strokeStyle = '#69f6ff'; c.lineWidth = 1.5;
      c.beginPath(); c.arc(X, Z, 13, 0, Math.PI * 2); c.stroke();
      c.fillStyle = '#fff'; c.strokeStyle = '#000'; c.lineWidth = 1;
      c.beginPath(); c.moveTo(X + fx * 9, Z + fz * 9); c.lineTo(X - fx * 5 - fz * 5, Z - fz * 5 + fx * 5); c.lineTo(X - fx * 5 + fz * 5, Z - fz * 5 - fx * 5); c.closePath(); c.fill(); c.stroke();
    }
    c.fillStyle = '#c1f8ff'; c.font = 'bold 14px monospace'; c.fillText(`${Math.round(this.span)} m`, 6, W - 6);
  }
}
