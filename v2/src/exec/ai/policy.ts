// Learned-driver forward pass: tanh MLP loaded from the JSON that ai/export.py writes. Pure maths, headless, allocation-free in act().
// Output is [speedFraction, curvatureFraction] in [-1, 1] (actionToCommand clamps speed to >= 0). Non-finite inputs read as 0.

export interface PolicyJson {
  obsDim: number;
  hidden: number[];
  layers: { w: number[][]; b: number[] }[];
}

export interface Policy {
  readonly obsDim: number;
  act(obs: ArrayLike<number>, out: Float32Array): void;
}

export function loadPolicy(j: PolicyJson): Policy {
  if (!j.layers.length || j.layers[0]!.w[0]!.length !== j.obsDim) throw new Error('policy: first layer does not match obsDim');
  const ws = j.layers.map((L) => Float64Array.from(L.w.flat()));
  const bs = j.layers.map((L) => Float64Array.from(L.b));
  const dims = j.layers.map((L) => [L.w.length, L.w[0]!.length] as const);
  const last = dims[dims.length - 1]![0];
  if (last !== 2) throw new Error('policy: output must have 2 units');
  const widest = Math.max(...dims.map((d) => d[0]));
  let a = new Float64Array(Math.max(widest, j.obsDim)), b = new Float64Array(a.length);
  return {
    obsDim: j.obsDim,
    act(obs, out) {
      for (let i = 0; i < j.obsDim; i++) { const v = obs[i]!; a[i] = Number.isFinite(v) ? v : 0; }
      for (let l = 0; l < ws.length; l++) {
        const [rows, cols] = dims[l]!, w = ws[l]!, bb = bs[l]!;
        for (let r = 0; r < rows; r++) {
          let s = bb[r]!;
          for (let c = 0; c < cols; c++) s += w[r * cols + c]! * a[c]!;
          b[r] = Math.tanh(s);
        }
        const t = a; a = b; b = t;
      }
      for (let i = 0; i < 2; i++) { const v = a[i]!; out[i] = v > 1 ? 1 : v < -1 ? -1 : Number.isFinite(v) ? v : 0; }
    },
  };
}
