// Page side of the sim worker. Frames come through a SharedArrayBuffer when the page is cross-origin isolated, or as
// posted copies otherwise (acked, so at most two are in flight). Every command returns the worker's {accepted, reason}.
import type { Command, Source } from '../exec/commands.ts';
import type { Result } from '../exec/executive.ts';
import { FrameInterp, FrameReader, sabBytes } from './worker/frame.ts';
import type { EventRec, FromWorker, StartOptions, StaticScene, TerrainData, ToWorker, UiState } from './worker/protocol.ts';

export interface Ready { terrain: TerrainData; scene: StaticScene; opts: StartOptions; paramsHash: string }

export class SimBridge {
  readonly worker: Worker;
  readonly shared: boolean;
  readonly interp = new FrameInterp();
  private readonly reader: FrameReader | null;
  private readonly sab: SharedArrayBuffer | null;
  private posted = false;
  private nextId = 1;
  private readonly waiting = new Map<number, (r: Result) => void>();
  private readonly hashWait = new Map<number, (h: { hash: string; tick: number; t: number; log: unknown[] }) => void>();
  onReady: (r: Ready) => void = () => {};
  onUi: (ui: UiState, events: EventRec[]) => void = () => {};
  onError: (msg: string) => void = () => {};
  onProgress: (text: string) => void = () => {};
  /** frames received in the last second (sim publish rate seen by the page) */
  frameRate = 0; private frames = 0; private frameT = 0;

  constructor() {
    this.worker = new Worker(new URL('./worker/sim.worker.ts', import.meta.url), { type: 'module' });
    this.shared = typeof SharedArrayBuffer !== 'undefined' && globalThis.crossOriginIsolated === true;
    this.sab = this.shared ? new SharedArrayBuffer(sabBytes()) : null;
    this.reader = this.sab ? new FrameReader(this.sab) : null;
    this.worker.onmessage = (e: MessageEvent<FromWorker>) => this.handle(e.data);
    this.worker.onerror = (e) => this.onError(e.message || 'worker failed to load');
  }

  private send(m: ToWorker): void { this.worker.postMessage(m); }

  private handle(m: FromWorker): void {
    switch (m.type) {
      case 'ready': this.onReady(m); break;
      case 'frame':
        this.interp.incoming.set(m.buf); this.posted = true;
        this.send({ type: 'frameAck' });
        break;
      case 'ui': this.onUi(m.ui, m.events); break;
      case 'result': { const f = this.waiting.get(m.id); this.waiting.delete(m.id); f?.(m.result); break; }
      case 'hash': { const f = this.hashWait.get(m.id); this.hashWait.delete(m.id); f?.(m); break; }
      case 'error': this.onError(m.message); break;
      case 'progress': this.onProgress(m.text); break;
    }
  }

  start(opts: StartOptions): void { this.send({ type: 'init', opts, sab: this.sab }); }
  restart(opts: StartOptions): void { this.send({ type: 'restart', opts }); }
  warp(w: number): void { this.send({ type: 'warp', warp: w }); }
  pause(p: boolean): void { this.send({ type: 'pause', paused: p }); }

  cmd(cmd: Command, source: Source = 'operator'): Promise<Result> {
    const id = this.nextId++;
    return new Promise((resolve) => { this.waiting.set(id, resolve); this.send({ type: 'cmd', id, cmd, source }); });
  }

  hash(): Promise<{ hash: string; tick: number; t: number; log: unknown[] }> {
    const id = this.nextId++;
    return new Promise((resolve) => { this.hashWait.set(id, resolve); this.send({ type: 'hash', id }); });
  }

  /** Pulls the newest frame (if any) and returns the blended frame for `now`, or null before the first frame. */
  poll(now: number): Float64Array | null {
    let got = false;
    if (this.reader) got = this.reader.read(this.interp.incoming);
    else if (this.posted) { got = true; this.posted = false; }
    if (got) { this.interp.push(now); this.frames++; }
    if (now - this.frameT >= 1000) { this.frameRate = (this.frames * 1000) / (now - this.frameT || 1); this.frames = 0; this.frameT = now; }
    return this.interp.ready ? this.interp.sample(now) : null;
  }
}
