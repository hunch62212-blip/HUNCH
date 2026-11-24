# LiDAR agent: Ouster OS1-32 model

Datasheet and model: `docs/LIDAR_OS1.md`.

## New
- `src/sim/lidarParams.js`: OS1-32 datasheet constants (`OS1`), return-model constants (`RET`), materials, and the
  functions for beam table, range cap, detection probability, noise, glare, thermal derate, power and ray budget.
- `tests/unit_lidar.mjs` (registered in `tests/run-all.mjs` as `lidar`): 41 deterministic checks against the datasheet.
- `public/team/js/lidar_mount.js`: `FLIGHT` (the OS1 spec at full scale) and `flightClearance()`. The prototype X2L
  geometry is unchanged.

## Behaviour changes
- **Beams.** The scanner now has 32 beams over +21.2..-21.2 deg (was -30..+15), still pitched -10 deg. With the pitch, the
  forward view is -31.2..+11.2 deg.
- **Modes.** Scans now follow the datasheet modes (2048x10 / 1024x10 / 512x20) instead of the old hRes/rate tiers. Every
  tier costs 20,480 rays/s at 1x (was about 19,200).
  - At idle (< 0.05 m/s) the sim processes one 2048x10 sweep in four, which is a 2.5 Hz map update.
  - When stopped but not idle, it processes one 1024x10 sweep in two.
  - When cruising, it uses 1024x10, every sweep.
  - When fast, it uses 512x20, one sweep in two.
- **Range.** There is no hard range cap any more. Detection is stochastic and depends on reflectance, incidence, sun
  background, glare, dust, lens dust and head temperature.
  - Terrain returns thin out with range because of grazing incidence. In a parked start scan the counts per 10 m bin were
    1831 / 1232 / 448 / 253 / 195 / 74 / 31 / 35 / 8, with none beyond 90 m.
  - A rock or structure face seen near normal incidence returns to 100+ m.
- **Noise.** The old flat 2 cm noise is replaced by the range- and reflectance-dependent datasheet precision, plus the
  grazing footprint and a per-beam bias.
- **Minimum range.** No returns closer than 0.5 m.
- **Rolling shutter.** Each column has its own firing time, and points are de-skewed to the end-of-sweep pose (the old
  scan used one pose per tick).
- **Scan event.** The format is unchanged. New optional fields: `t0`, `intensity` (Uint8), `ring` (Uint8), `tp` (Float32,
  s from t0), `ret` (Uint8, 1/2), `mode`, `stats`. Kind 4 is a dust phantom or false return.
- **`lidarW`** is now 16 W (datasheet nominal), was 22.
- **Off by default:** `dualReturn` and `falsePos`. The SLAM height map has no outlier rejection, so a false point would
  become a hazard.
- **Render.** `LidarCloud` (src/render/effects.js) shades points by intensity and draws kind 4 grey.

## Not wired (files owned by others)
- `src/sim/thermal.js:45`: the lidar node still has `Pint: 22` and `op: [-20, 50]`. The datasheet values are 16 W and
  [-40, 60].
- `src/sim/rover.js`, `health.js`: the hotel load uses the static `ROVER.lidarW`. `sensors.lidarPowerW()` gives the
  dynamic draw.
- `src/main.js` quality ladder: it should call `sim.sensors.setLidarQuality(rung >= 4 ? 'low' : 'ouster')`.
