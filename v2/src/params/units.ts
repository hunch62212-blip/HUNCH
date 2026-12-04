// Unit constants and display conversions. The sim is SI; only the UI and generated docs call `display`.

export const DEG = Math.PI / 180;
export const C2K = 273.15;
export const KWH = 3.6e6; // J
export const WH = 3600; // J
export const HOUR = 3600; // s
export const MIN = 60; // s
export const DAY = 86400; // s

export const degToRad = (d: number): number => d * DEG;
export const radToDeg = (r: number): number => r / DEG;
export const cToK = (c: number): number => c + C2K;
export const kToC = (k: number): number => k - C2K;

const sig = (v: number, n = 4): string => {
  if (v === 0 || !Number.isFinite(v)) return String(v);
  const a = Math.abs(v);
  if (a >= 1e6 || a < 1e-3) return v.toExponential(n - 1);
  return String(+v.toPrecision(n));
};

/** Human display of an SI value: the SI value plus a friendlier unit where one exists. */
export function display(value: unknown, unit: string): string {
  if (typeof value === 'number') {
    const base = `${sig(value)} ${unit}`.trim();
    switch (unit) {
      case 'K': return `${base} (${sig(kToC(value))} C)`;
      case 'rad': return `${base} (${sig(radToDeg(value))} deg)`;
      case 'rad/s': return `${base} (${sig(radToDeg(value))} deg/s)`;
      case 'J': return value >= KWH ? `${base} (${sig(value / KWH)} kWh)` : `${base} (${sig(value / WH)} Wh)`;
      case 's': return value >= 2 * HOUR ? `${base} (${sig(value / HOUR)} h)` : base;
      case 'm/s': return `${base} (${sig(value * 3.6)} km/h)`;
      default: return base;
    }
  }
  if (Array.isArray(value)) return `[${value.map((v) => (typeof v === 'number' ? sig(v) : Array.isArray(v) ? `(${v.map((x) => sig(Number(x))).join(', ')})` : String(v))).join(', ')}] ${unit}`.trim();
  if (typeof value === 'string' || typeof value === 'boolean') return `${String(value)} ${unit}`.trim();
  return JSON.stringify(value);
}

/** Format a live SI value for the HUD. */
export function fmt(value: number, unit: string, digits = 1): string {
  switch (unit) {
    case 'K': return `${kToC(value).toFixed(digits)} C`;
    case 'rad': return `${radToDeg(value).toFixed(digits)} deg`;
    case 'J': return `${(value / KWH).toFixed(digits)} kWh`;
    case 'W': return Math.abs(value) >= 1000 ? `${(value / 1000).toFixed(digits)} kW` : `${value.toFixed(0)} W`;
    default: return `${value.toFixed(digits)} ${unit}`;
  }
}
