// Runs typecheck, the layer lint and the fast tests (and the slow tests with --long), then writes
// public/test-status.json, which the judge panel and the run report read. Exit code is non-zero if anything failed.
import { spawnSync } from 'node:child_process';
import { readFileSync, writeFileSync } from 'node:fs';

const run = (cmd: string, args: string[]): { ok: boolean; out: string } => {
  const r = spawnSync(cmd, args, { encoding: 'utf8', shell: false, maxBuffer: 64 << 20 });
  return { ok: r.status === 0, out: `${r.stdout ?? ''}${r.stderr ?? ''}` };
};
const counts = (tap: string, ok: boolean): { pass: number; fail: number; ok: boolean } => {
  const n = (k: string): number => Number(new RegExp(`^# ${k} (\\d+)`, 'm').exec(tap)?.[1] ?? 0);
  return { pass: n('pass'), fail: n('fail'), ok: ok && n('fail') === 0 };
};
const tests = (glob: string): ReturnType<typeof counts> => {
  const r = run(process.execPath, ['--expose-gc', '--test', '--test-reporter=tap', glob]);
  return counts(r.out, r.ok);
};

const typecheck = run(process.execPath, ['node_modules/typescript/bin/tsc', '--noEmit', '-p', 'tsconfig.json']).ok;
const lint = run(process.execPath, ['scripts/lint-layers.ts']).ok;
const quick = tests('tests/fast/**/*.test.ts');
const status: Record<string, unknown> = { generated: new Date().toISOString(), typecheck, lint, quick };
if (process.argv.includes('--long')) status.long = tests('tests/slow/**/*.test.ts');
else {
  try { const prev = JSON.parse(readFileSync('public/test-status.json', 'utf8')) as Record<string, unknown>; if (prev.long) status.long = prev.long; } catch { /* first run */ }
}
writeFileSync('public/test-status.json', JSON.stringify(status, null, 2) + '\n');
console.log(JSON.stringify(status));
const long = status.long as { ok: boolean } | undefined;
process.exit(typecheck && lint && quick.ok && (!process.argv.includes('--long') || long?.ok) ? 0 : 1);
