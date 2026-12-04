// npm run docs        regenerate every generated document (and the README key-numbers block)
// npm run docs:check  exit 1 if any generated document is stale
import { existsSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { buildDocs, readmeBlock, README_END, README_START } from './docs-gen.ts';
import './docs-extra.ts';

const root = join(dirname(fileURLToPath(import.meta.url)), '..');

export function staleDocs(): string[] {
  const stale: string[] = [];
  for (const [rel, content] of buildDocs()) {
    const p = join(root, rel);
    if (!existsSync(p) || readFileSync(p, 'utf8') !== content) stale.push(rel);
  }
  const readme = join(root, 'README.md');
  if (existsSync(readme)) {
    const txt = readFileSync(readme, 'utf8');
    const a = txt.indexOf(README_START), b = txt.indexOf(README_END);
    if (a < 0 || b < 0 || txt.slice(a, b + README_END.length) !== readmeBlock()) stale.push('README.md');
  }
  return stale;
}

function write(): void {
  for (const [rel, content] of buildDocs()) writeFileSync(join(root, rel), content);
  const readme = join(root, 'README.md');
  if (existsSync(readme)) {
    const txt = readFileSync(readme, 'utf8');
    const a = txt.indexOf(README_START), b = txt.indexOf(README_END);
    if (a >= 0 && b >= 0) writeFileSync(readme, txt.slice(0, a) + readmeBlock() + txt.slice(b + README_END.length));
  }
}

if (process.argv[1] && fileURLToPath(import.meta.url) === process.argv[1]) {
  if (process.argv.includes('--check')) {
    const s = staleDocs();
    if (s.length) { console.error(`stale generated docs: ${s.join(', ')} (run npm run docs)`); process.exit(1); }
    console.log('generated docs up to date');
  } else {
    write();
    console.log(`wrote ${buildDocs().size} docs + README block`);
  }
}
