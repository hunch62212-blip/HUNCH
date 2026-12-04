---
name: sim-verify
description: Verify AEGIS-V1 simulator changes before marking work complete - runs the quick test suite, reports only failures, and reminds about CHANGES.md, [ASSUMED] tags and graph refresh. Use after any edit under src/ or tests/.
---

# sim-verify

1. Run `npm run test:quick 2>&1 | tail -n 60`. Do not paste full output; report only failing test names and the first relevant error lines.
2. Only if the change touches nav, power dock, faults or cycle logic, also run `npm run test:long` in the background and report the result when it exits.
3. If tests pass, check the change is recorded:
   - Behaviour change -> append an entry to `CHANGES.md` (append only; never read the whole file, it is ~130 KB. Use `tail -n 40` to match the format). Longer write-ups go in `docs/changes/`.
   - New constant in `src/sim/config.js` without a source -> tag it `[ASSUMED]`.
4. Run `graphify update .` to refresh the knowledge graph (AST only, no API cost).
5. Report in 2-3 lines: pass/fail counts, what was logged, anything not verified.
