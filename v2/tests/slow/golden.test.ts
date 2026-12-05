// Golden replays (long scenarios): M3-M10 and the real-night park replay to the recorded hashes.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { goldenPath, SCENARIOS, verify, type Golden } from '../../scripts/gen-golden.ts';

for (const sc of SCENARIOS.filter((s) => !s.fast)) {
  test(`golden ${sc.id}: replay matches every recorded hash`, async () => {
    const g = JSON.parse(readFileSync(goldenPath(sc.id), 'utf8')) as Golden;
    assert.equal(await verify(g), null);
  });
}
