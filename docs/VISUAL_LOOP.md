# Visual polish loop (V2, max tier)

50 runs. Each run: an Opus agent (medium effort) looks at the max tier, fixes the highest-priority thing that hurts its appeal, and logs it here. FPS is checked every 5 runs and must stay above 35 without losing quality.

Bench: `cd v2 && node scripts/fps-bench.mjs <shotDir> [--drive]` (dev server on :5174; headless Chrome, real GPU, 1920x1080 dpr 1, five cameras).

## FPS checks

| After run | chase | nose | hero | free | top | Min idle / driving | Note |
|---|---|---|---|---|---|---|---|
| 0 (baseline) | 16.9 | 18 | 17.5 | 17.9 | 23 | 16.9 / 17 | Mac mini M4. Below 35, so run 1 is performance. |

## Backlog (priority order)

(filled by run 1)

## Run log

One entry per run: number, problem, change, files, check.
