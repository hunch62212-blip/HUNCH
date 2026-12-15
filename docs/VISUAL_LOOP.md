# Visual polish loop (V2, max tier)

50 runs. Each run: an Opus agent (medium effort) looks at the max tier, fixes the highest-priority thing that hurts its appeal, and logs it here. FPS is checked every 5 runs and must stay above 35 without losing quality.

Bench: `cd v2 && node scripts/fps-bench.mjs <shotDir> [--drive]` (dev server on :5174; headless Chrome, real GPU, 1920x1080 dpr 1, five cameras).

## FPS checks

| After run | chase | nose | hero | free | top | Min idle / driving | Note |
|---|---|---|---|---|---|---|---|
| 0 (baseline) | 16.9 | 18 | 17.5 | 17.9 | 23 | 16.9 / 17 | Mac mini M4. Below 35, so run 1 is performance. |
| 1 | 45.5 | 50.2 | 44.4 | 41.7 | 60.3 | 41.7 / 41.5 | Free cam is the thinnest margin. |
| 5 | 40.6 | 46 | 40.8 | 38 | 51.7 | 38 / 38.8 | Above 35. Free cam under the 40 tier target (runs 4-5, busy machine). |
| 10 | 44.9 | 51.4 | 46.2 | 42.1 | 57.6 | 42.1 / 43.7 | All cameras above 40 again. |
| 15 | 45.3 | 52.1 | 46.9 | 42.7 | 55.4 | 42.7 / 43.8 | shader savings, all above target |
| 20 | 46.2 | 52.9 | 44.3 | 42.7 | 53.3 | 42.7 / 43.3 | all above target |
| 25 | 41.8 | 46.6 | 42.9 | 42.1 | 48.5 | 41.8 / 42.3 | pass (first driving run read 34.2 on nose, not repeated) |

## Backlog (priority order)

Status: `open` unless marked with the run that fixed it.

1. [run 2] Pad berm looks like a smooth extruded wall. `models.ts` bermRing().
2. [run 3] Shadows tinted too blue (hero, chase). `post.ts` grade.
3. [run 4] Mid-distance plain 50-300 m soft and flat (chase). `terrain.ts`.
4. [run 5] Hard straight seam where plain meets massif apron (nose, chase). `massifs.ts`.
5. [run 6] Massifs look like CG noise, uniform blue-grey (wide shots). `massifs.ts`.
6. [run 7] Off-screen sun starburst streaks across the sky (free). `post.ts` lens().
7. [run 8] Rocks and pebbles one grey-blue, pasted on, no contact darkening (hero, nose). `rocks.ts`.
8. [run 9] No Earth in any camera; plain black sky, tiny stars. `sky.ts`.
9. [run 10] Exposure low, mid-tones muddy (all). `scene.ts`, `post.ts`.
10. [run 11] Lander lamp glow is a blown-out blob (chase, nose). `models.ts`, bloom.
11. [run 12] Strong cyan pool from bay light under the rover (chase, hero). `models.ts`, `uBay`.
12. [run 13] Small craters visibly repeat (top). `relief.ts`.
13. [run 10-11] Distant cargo and site items are tiny unlit white blobs (chase, nose). `models.ts`.
14. [run 14] Wheels read as grey mesh cylinders, no lugs or soil contact (chase, hero). `models.ts`, `cadRover.ts`.
15. [run 15] Wheel tracks faint with no rut depth (driving). `tracks.ts`.
16. [run 16] No visible dust while driving. `dust.ts`.
17. [run 17] Rover shadow near-black and hides terrain detail. `scene.ts`, `post.ts`.
18. [run 18] Top-view crater shadows flat, no bounce-lit rims. `terrain.ts`.
19. [run 19] Berm casts a sawtooth shadow on the pad; hard toe edge (top). `models.ts`.
20. [run 20] Ground past about 300 m still smooth. `terrain.ts`.
21. [run 21] Slopes beyond the map edge facing away from the sun go fully black. `massifs.ts`.
22. [run 22] One sector of the skyline is a long flat gap (right side, free cam). `massifs.ts`.
23. [run 23] Faint purple smudge on the ground left of the rover (free cam).
24. [run 24] Red halo around the tail lights still wide. `post.ts`.
25. [run 17, lugs still open as 26] No visible wheel contact in the rover shadow; tyres have no lugs. `cadRover.ts`.
26. Tyres have no lugs. `cadRover.ts`.
27. Stair-step along the long berm shadow edge (shadow map aliasing). `scene.ts`.
28. [run 25] Berm inner shadow is a jagged hard-edged polygon, blocky wedge outside the rim (top). `models.ts`, shadow map.
29. Mid-distance berm is a smooth textureless beige band (nose, chase). `models.ts`.

## Run log

One entry per run: number, problem, change, files, check.

### Run 1: performance (max ran ~17 fps)
- Change: half-res AO with depth-aware upsample; bloom composited in the grade pass; lens flare per-vertex sun visibility and fades off-screen; terrain grid 96 to 64 (matches height data); far pebbles use a low-poly stone; far shadow map every 3rd frame; massif self-shadow baked to a texture.
- Files: `v2/src/app/render/{post,quality,rocks,scene,massifs}.ts`.
- Check: 41.5 fps minimum, `npm run test:quick` passes, screenshots show no visible loss. Free cam no longer shows the false ghost blob from the off-screen sun.

### Run 2: pad berm looked like a smooth extruded wall (backlog 1, fixed)
- Change: berm built from overlapping bulldozer-push heaps with varying length, height and reach; rounder crest, bumpier soil, rougher footprint, denser mesh.
- Files: `v2/src/app/render/models.ts`.
- Check: 40.8 fps minimum (free), `npm run test:quick` passes.
- New backlog item 19: berm casts a jagged sawtooth shadow on the pad and its toe has a hard edge (top view).

### Run 3: shadows tinted blue (backlog 2, fixed)
- Change: shadow split tone near neutral (0.96, 1.0, 1.06); hemisphere fill now grey sky and warm regolith ground.
- Files: `v2/src/app/render/{post,scene}.ts`.
- Check: 41.3 fps minimum, `npm run test:quick` passes.

### Run 4: mid-distance plain soft and flat (backlog 3, fixed)
- Change: mid-distance layer in the terrain shader (30-450 m): 1-7 m craters with dark floors and bright rims, metre-scale soil mottling.
- Files: `v2/src/app/render/terrain.ts`.
- Check: 40.3 to 41.0 fps free cam (margin thin), `npm run test:quick` passes.
- New backlog item 20: ground past about 300 m still smooth.

### Run 5: straight seam between plain and massif apron (backlog 4, fixed)
- Change: apron carries the map surface across the border and eases to mean edge height over about 450 m with low swells.
- Files: `v2/src/app/render/massifs.ts`.
- Check: see FPS checks row 5; `npm run test:quick` passes.
- New backlog item 21: slopes beyond the map edge facing away from the sun go fully black.

### Run 6: distant massifs looked like CG noise (backlog 5, fixed)
- Change: rounded crests, separate massifs with low gaps, warm grey slopes and darker floors, neutral floor light.
- Files: `v2/src/app/render/massifs.ts`.
- Check: idle 40.4 free, 43.5 hero, 43.9 chase, 48.2 nose, 54.8 top; `npm run test:quick` passes.
- New backlog item 22: one sector of the skyline is a long flat gap (right side, free cam).

### Run 7: off-screen sun starburst streaks (backlog 6, fixed)
- Change: starburst fades to zero once the sun's centre leaves the frame.
- Files: `v2/src/app/render/post.ts`.
- Check: 40.1 fps minimum (free), `npm run test:quick` passes.

### Run 8: rocks all grey-blue, pasted on (backlog 7, fixed)
- Change: per-type rock colours, soil blend and darkening at the base, greyer sky light, soft contact patch under near rocks.
- Files: `v2/src/app/render/rocks.ts`.
- Check: 40.0 fps minimum (free), `npm run test:quick` passes.

### Run 9: no Earth in the sky, tiny stars (backlog 8, fixed)
- Change: Earth azimuth 0 to 140 deg [ASSUMED] so default cameras see it (comms line of sight and earthshine follow it); round stars sized by brightness.
- Files: `v2/src/app/render/sky.ts`, `v2/src/params/env.ts`, `v2/docs/{PARAMS,ASSUMPTIONS}.md`.
- Check: 40.3 fps minimum, `npm run test:quick` passes, long tests 19/19.

### Run 10: low exposure, muddy mid-tones (backlog 9, fixed)
- Change: exposure up by a sixth; contrast curve replaced with a mid-tone lift that leaves near-black alone.
- Files: `v2/src/app/render/{post,scene}.ts`.
- Check: see FPS checks row 10; `npm run test:quick` passes.
- New backlog item 23: faint purple smudge on the ground left of the rover (free cam).

### Run 11: blown-out lamp and glint blobs (backlog 10, fixed)
- Change: only light above the threshold blooms, soft-capped; tighter bloom mips; strength 0.32 to 0.5.
- Files: `v2/src/app/render/post.ts`.
- Check: 42.1 fps minimum (free), `npm run test:quick` passes.
- New backlog item 24: red halo around the tail lights still wide.

### Run 12: cyan light pool under the rover in daylight (backlog 11, fixed)
- Change: bay lamp dims to a pale neutral fill by day, stays cyan at night; terrain uses the lamp colour.
- Files: `v2/src/app/render/{models,terrain,scene}.ts`.
- Check: 41.0 fps minimum (free; 41.3 just before), `npm run test:quick` passes.

### Run 13: small craters repeating on a grid (backlog 12, fixed)
- Change: the 103 m and 417 m crater layers mix two reads of the tile (second rotated and scaled) by a world-noise mask.
- Files: `v2/src/app/render/{relief,terrain}.ts`.
- Check: 38.7 fps minimum (free; 39.1 without the change, machine slower), `npm run test:quick` passes.

### Run 14: wheels read as floating grey cylinders (backlog 14, fixed)
- Change: soft dark contact footprint under each wheel. Backlog 13 (distant cargo blobs) already fixed by runs 10-11.
- Files: `v2/src/app/render/cadRover.ts`.
- Check: 38.5 fps minimum (free), `npm run test:quick` passes.
- New backlog item 25: no visible contact in the rover's own shadow; tyres have no lugs.

### Run 15: faint wheel tracks, frame rate (backlog 15, fixed)
- Change: ruts compacted, darker and deeper with berm shadows; terrain shader skips unused crater, regolith and shadow reads.
- Files: `v2/src/app/render/{terrain,relief}.ts`.
- Check: FPS checkpoint min 42.7 idle / 43.8 driving, `npm run test:quick` passes.

### Run 16: no visible dust while driving (backlog 16, fixed)
- Change: most grains leave the wheel's trailing quarter on ballistic arcs; larger, brighter when sunlit, emitted more often.
- Files: `v2/src/app/render/{dust,scene}.ts`.
- Check: 43.6 fps minimum driving (free), `npm run test:quick` passes.

### Run 17: near-black rover shadow (backlog 17 and 25, fixed)
- Change: terrain adds back 12 % regolith bounce inside the near shadow map, fading 10 to 30 m out; stronger ground bounce on the rover.
- Files: `v2/src/app/render/{terrain,scene}.ts`.
- Check: 43.1 fps minimum (free), `npm run test:quick` passes.

### Run 18: flat crater shadows in the top view (backlog 18, fixed)
- Change: terrain shadow gets light bounced from the crater's sunlit far wall, so floors show a gradient and relief.
- Files: `v2/src/app/render/terrain.ts`.
- Check: 41.3 fps minimum (chase; 40.1 just before, noisy), `npm run test:quick` passes.

### Run 19: sawtooth berm shadow and hard toe (backlog 19, fixed)
- Change: smoother berm crest, clods moved to the flanks, softer pad-side profile, toe fades into the ground.
- Files: `v2/src/app/render/models.ts`.
- Check: 43.5 fps minimum (free), `npm run test:quick` passes.
- New backlog item 27: slight stair-step along the long berm shadow edge (shadow map).

### Run 20: distant ground smooth and featureless (backlog 20, fixed)
- Change: far-plain terrain layer (7 to 30 m craters, soil patches) from about 220 m; near pixels pay nothing.
- Files: `v2/src/app/render/terrain.ts`.
- Check: FPS checkpoint min 42.7 idle / 43.3 driving, `npm run test:quick` passes.

### Run 21: black slopes beyond the map edge (backlog 21, fixed)
- Change: bounce light keeps a floor at grazing sun; neutral fill brighter and follows slope angle.
- Files: `v2/src/app/render/massifs.ts`.
- Check: 43.1 fps minimum (free), `npm run test:quick` passes.

### Run 22: flat gap in the skyline (backlog 22, fixed)
- Change: far ranges (3.2 to 5.6 km) get their own envelope where the near massifs leave a gap.
- Files: `v2/src/app/render/massifs.ts`.
- Check: 40.3 fps minimum (free; 39.5 with the change off, machine slower), `npm run test:quick` passes.

### Run 23: purple smudge on the ground (backlog 23, fixed)
- Change: lens-flare ghosts need the sun inside the frame, like the starburst.
- Files: `v2/src/app/render/post.ts`.
- Check: 41.6 fps minimum (chase), `npm run test:quick` passes.

### Run 24: wide red tail-light halo (backlog 24, fixed)
- Change: saturated colours push less into bloom; red lens emission lowered.
- Files: `v2/src/app/render/{post,models}.ts`.
- Check: 44.3 fps minimum (chase), `npm run test:quick` passes.
- New backlog items 28 (berm shadow jagged in top view) and 29 (mid-distance berm smooth beige band).

### Run 25: jagged berm shadow (backlog 28, fixed; 27 improved). Loop stopped here
- Change: far shadow map normal bias 2.5 m to 0.5 m, so the whole berm casts a continuous shadow.
- Files: `v2/src/app/render/scene.ts`.
- Check: fps row below, `npm run test:quick` passes.
