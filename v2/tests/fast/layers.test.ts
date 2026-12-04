import { test } from 'node:test';
import assert from 'node:assert/strict';
import { lintAll, lintFile } from '../../scripts/lint-layers.ts';

test('source tree obeys the layer order and the sim bans', () => {
  assert.deepEqual(lintAll(), []);
});

test('lint catches upward imports and banned globals, ignores comments and strings', () => {
  assert.equal(lintFile('src/core/a.ts', "import { x } from '../exec/b.ts';").length, 1);
  assert.equal(lintFile('src/physics/a.ts', "import type { X } from '../systems/b.ts';").length, 1);
  assert.equal(lintFile('src/exec/a.ts', "import { x } from '../physics/b.ts';").length, 0);
  assert.equal(lintFile('src/physics/a.ts', 'const t = Date.now();').length, 1);
  assert.equal(lintFile('src/systems/a.ts', 'const r = Math.random();').length, 1);
  assert.equal(lintFile('src/systems/a.ts', '// Math.random() is banned\nconst s = "window";').length, 0);
  assert.equal(lintFile('src/exec/a.ts', 'const w = captureWindow + obj.window;').length, 0);
  assert.equal(lintFile('src/exec/a.ts', 'document.body.append(x);').length, 1);
  assert.equal(lintFile('src/systems/a.ts', "import * as T from 'three';").length, 1);
  assert.equal(lintFile('src/systems/a.ts', "import R from '@dimforge/rapier3d-compat';").length, 1);
  assert.equal(lintFile('src/physics/a.ts', "import R from '@dimforge/rapier3d-compat';").length, 0);
  assert.equal(lintFile('src/app/a.ts', "import * as T from 'three'; document.title = String(Date.now());").length, 0);
  assert.equal(lintFile('src/misc/a.ts', '').length, 1);
});
