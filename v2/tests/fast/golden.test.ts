// Golden replays (short scenarios): replaying the recorded command log must reproduce every recorded state hash.
// The long scenarios are checked by tests/slow/golden.test.ts. Regenerate with `npm run golden` after an intended
// behaviour change and record why in CHANGES.md.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { existsSync, readFileSync } from 'node:fs';
import { goldenPath, SCENARIOS, verify, type Golden } from '../../scripts/gen-golden.ts';

test('golden: every scenario has a replay file that ended in success', () => {
  for (const sc of SCENARIOS) {
    assert.ok(existsSync(goldenPath(sc.id)), `replays/${sc.id}.json missing: run npm run golden`);
    const g = JSON.parse(readFileSync(goldenPath(sc.id), 'utf8')) as Golden;
    assert.deepEqual(g.missions, sc.missions, `${sc.id}: scenario changed since recording`);
    assert.ok(g.final.ok, `${sc.id} did not finish when recorded: ${JSON.stringify(g.final.report)}`);
    assert.ok(g.checkpoints.length > 0 || g.final.t < 30);
  }
});

for (const sc of SCENARIOS.filter((s) => s.fast)) {
  test(`golden ${sc.id}: replay matches every recorded hash`, async () => {
    const g = JSON.parse(readFileSync(goldenPath(sc.id), 'utf8')) as Golden;
    assert.equal(await verify(g), null);
  });
}
