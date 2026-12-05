// Background worker for the map-wide terrain shadow (horizon mask). Gets the heightfield once, then a sun direction
// whenever it has moved enough; answers with a fresh mask. Runs beside the sim worker so neither stalls the other.
/// <reference lib="webworker" />
import { type HeightGrid, horizonMask } from './horizon.ts';

const ctx = self as unknown as DedicatedWorkerGlobalScope;
let grid: HeightGrid | null = null;
let pending: { res: number; sun: [number, number, number]; id: number } | null = null;
let busy = false;

function run(): void {
  if (busy || !pending || !grid) return;
  const job = pending; pending = null; busy = true;
  const out = horizonMask(grid, job.res, job.sun[0], job.sun[1], job.sun[2]);
  ctx.postMessage({ type: 'mask', id: job.id, res: job.res, sun: job.sun, mask: out }, [out.buffer]);
  busy = false;
  if (pending) setTimeout(run, 0);
}

ctx.onmessage = (e: MessageEvent) => {
  const m = e.data as { type: 'grid'; grid: HeightGrid } | { type: 'sun'; res: number; sun: [number, number, number]; id: number };
  if (m.type === 'grid') grid = m.grid;
  else pending = m; // only the newest request matters
  setTimeout(run, 0);
};
