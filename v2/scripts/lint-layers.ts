// npm run lint:layers: params -> core -> physics -> systems -> exec -> app. A module may import only its own
// layer or layers to its left. Sim layers (everything left of app) may not touch the DOM, Three.js, the wall
// clock or Math.random, so they stay headless and deterministic.
import { readdirSync, readFileSync, statSync } from 'node:fs';
import { dirname, join, relative, resolve, sep } from 'node:path';
import { fileURLToPath } from 'node:url';

export const LAYERS = ['params', 'core', 'physics', 'systems', 'exec', 'app'] as const;
const APP = LAYERS.indexOf('app');

const BANNED: [RegExp, string][] = [
  [/(?<![.\w$])document\b/, 'DOM (document)'],
  [/(?<![.\w$])window\b/, 'DOM (window)'],
  [/(?<![.\w$])navigator\b/, 'DOM (navigator)'],
  [/(?<![.\w$])localStorage\b|(?<![.\w$])sessionStorage\b/, 'browser storage'],
  [/(?<![.\w$])requestAnimationFrame\b/, 'requestAnimationFrame'],
  [/\bDate\s*\.\s*now\b|\bnew\s+Date\b/, 'wall clock (Date)'],
  [/\bperformance\s*\.\s*now\b/, 'wall clock (performance.now)'],
  [/\bMath\s*\.\s*random\b/, 'Math.random (use core/rng streams)'],
  [/(?<![.\w$])set(?:Timeout|Interval)\b/, 'timers'],
];

export function layerOf(rel: string): number {
  const parts = rel.split(/[\\/]/);
  const i = parts.indexOf('src');
  return LAYERS.indexOf((parts[i + 1] ?? '') as (typeof LAYERS)[number]);
}

/** Removes comments and string/template contents (keeping quotes) so banned-token checks see only code. */
export function stripCode(src: string, keepStrings = false): string {
  let out = '';
  for (let i = 0; i < src.length; i++) {
    const c = src[i]!, n = src[i + 1];
    if (c === '/' && n === '/') { while (i < src.length && src[i] !== '\n') i++; out += '\n'; continue; }
    if (c === '/' && n === '*') { const e = src.indexOf('*/', i + 2); const end = e < 0 ? src.length : e + 2; out += src.slice(i, end).replace(/[^\n]/g, ' '); i = end - 1; continue; }
    if (c === '"' || c === "'" || c === '`') {
      let j = i + 1;
      while (j < src.length && src[j] !== c) { if (src[j] === '\\') j++; j++; }
      out += keepStrings ? src.slice(i, j + 1) : c + src.slice(i + 1, j).replace(/[^\n]/g, ' ') + c;
      i = j;
      continue;
    }
    out += c;
  }
  return out;
}

export function importsOf(src: string): string[] {
  const code = stripCode(src, true);
  const out: string[] = [];
  const res = [/(?:^|[\s;])(?:import|export)\s[^'"`;]*?\sfrom\s*['"]([^'"]+)['"]/g, /(?:^|[\s;])import\s*['"]([^'"]+)['"]/g, /\bimport\s*\(\s*['"]([^'"]+)['"]\s*\)/g];
  for (const re of res) for (const m of code.matchAll(re)) out.push(m[1]!);
  return out;
}

/** Violations for one file. `rel` is the path relative to the v2 root (e.g. src/physics/rover.ts). */
export function lintFile(rel: string, src: string): string[] {
  const errs: string[] = [];
  const L = layerOf(rel);
  if (L < 0) return [`${rel}: not inside a known layer (${LAYERS.join(', ')})`];
  for (const spec of importsOf(src)) {
    if (spec.startsWith('.')) {
      const target = join(dirname(rel), spec).split(sep).join('/');
      const T = layerOf(target);
      if (T < 0 && target.startsWith('src/')) errs.push(`${rel}: imports ${spec} outside the layers`);
      else if (T > L) errs.push(`${rel}: ${LAYERS[L]} imports ${LAYERS[T]} (${spec})`);
    } else if (spec === 'three' || spec.startsWith('three/')) {
      if (L !== APP) errs.push(`${rel}: Three.js is app-only (${spec})`);
    } else if (spec.startsWith('@dimforge/')) {
      if (L !== LAYERS.indexOf('physics') && L !== APP) errs.push(`${rel}: Rapier is physics-only (${spec})`);
    }
  }
  if (L < APP) {
    const code = stripCode(src);
    for (const [re, what] of BANNED) if (re.test(code)) errs.push(`${rel}: sim layer uses ${what}`);
  }
  return errs;
}

function walk(dir: string, out: string[]): string[] {
  for (const f of readdirSync(dir)) {
    const p = join(dir, f);
    if (statSync(p).isDirectory()) walk(p, out);
    else if (/\.(ts|js|mjs)$/.test(f)) out.push(p);
  }
  return out;
}

export function lintAll(root = resolve(dirname(fileURLToPath(import.meta.url)), '..')): string[] {
  const errs: string[] = [];
  for (const p of walk(join(root, 'src'), [])) {
    const rel = relative(root, p).split(sep).join('/');
    errs.push(...lintFile(rel, readFileSync(p, 'utf8')));
  }
  return errs;
}

if (process.argv[1] && fileURLToPath(import.meta.url) === process.argv[1]) {
  const errs = lintAll();
  if (errs.length) { for (const e of errs) console.error(e); console.error(`${errs.length} layer violation(s)`); process.exit(1); }
  console.log('layers ok');
}
