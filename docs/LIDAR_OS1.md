# LiDAR: Ouster OS1-32 (rev7) model

The full-scale rover's scanner is modelled on the Ouster OS1-32 rev7. Constants live in `src/sim/lidarParams.js`, the
scan in `src/sim/sensors.js`, and the mount geometry in `public/team/js/lidar_mount.js` (`FLIGHT`). The test is
`tests/unit_lidar.mjs`. The prototype (1:8.16) keeps its YDLIDAR X2L.

Sources:
- **[DS]** OS1 datasheet rev7 v3.1 (REV 02/2025): https://data.ouster.io/downloads/datasheets/datasheet-rev7-v3p1-os1.pdf
- **[HW]** OS1 hardware user manual rev7: https://data.ouster.io/downloads/hardware-user-manual/hardware-user-manual-rev7-os1.pdf
- **[PP]** Product page: https://ouster.com/products/hardware/os1-lidar-sensor

Values with no source are marked **[ASSUMED]**. Values worked out from other numbers are marked **DERIVED**.

## Datasheet numbers

| Item | Value | Source |
|---|---|---|
| Channels | 32 | DS |
| Vertical FOV | 42.4 deg (+21.2 to -21.2) | DS |
| Beam spacing | Uniform, 42.4/31 = 1.368 deg **[ASSUMED]**. The manual also offers gradient, above-horizon and below-horizon options, and each unit reports its own calibrated table. | HW |
| Horizontal resolution / rate | 512 or 1024 columns at 10 or 20 Hz; 2048 columns at 10 Hz only | DS |
| Range, 10 % Lambertian | 90 m at >90 % detection probability, 100 klx sunlight, 1024 @ 10 Hz | DS, PP |
| Range, 80 % Lambertian | 170 m (same conditions) | DS |
| Max range | 250 m. The sim casts to 200 m **[ASSUMED]**, which is enough: an 80 % target at night reaches about 200 m. | PP |
| Minimum range | 0.5 m by default (0.3 m and 0 m are optional) | DS |
| Range precision | 0.5-3 cm. From the chart, a 10 % target gives 0.55 cm at 10 m, 1.0 at 40 m, 2.0 at 71 m and 3.0 at 90 m; a 90 % target gives 0.82 cm at 90 m. | DS |
| Range accuracy | +-2.5 cm Lambertian, +-5 cm retroreflector | DS |
| Range resolution | 0.1 cm | DS |
| Angular sampling accuracy | 0.01 deg | DS |
| Beam divergence | 0.18 deg FWHM | DS |
| Exit beam | 9.5 mm | DS |
| Wavelength | 865 nm | DS |
| False positive rate | 1 / 10,000 | DS |
| Returns | Up to 2 (dual return) | DS |
| Points per second | 1,310,720 (2 returns) | DS |
| Power | 14-20 W, 16 W nominal; 28 W peak on a -40 C start | DS |
| Operating temperature | -40 to +60 C. Range derates automatically by up to 20 % between 53 and 60 C. | DS |
| Storage temperature | -40 to +85 C | DS |
| IMU | 100 Hz | DS |
| Diameter | 87 mm | DS |
| Height | 58.35 mm bare; 74.2 mm with the radial or halo cap | DS |
| Mass | 430 g bare; 502 g with the radial cap; 522 g with the halo cap | DS |
| Mounting | Bottom: 4x M3 and two 2 mm locating pins | DS |

## Return model (sensors.js `_scanSector`, lidarParams.js)

- **Detection range.** The model fits R90(rho) = 90 (rho/0.1)^GAMMA through the two datasheet points (GAMMA =
  ln(170/90)/ln 8 = 0.306, DERIVED). Detection probability is logistic in ln(R90/R) with a slope of 20 **[ASSUMED]**, so Pd
  is 0.9 at R90 and about 0.1 at 0.8 R90. There is no hard range cap.
- **Effective reflectance.**
  - The base is rho x cos(incidence) (Lambertian) x (1 + opposition surge).
  - The surge follows Hapke with B0 0.8 and h 0.06 **[ASSUMED]**; the LiDAR is monostatic, so the phase angle is 0.
  - Materials by hit kind **[ASSUMED]**:
    - Regolith 7-12 %, varying per 2 m cell.
    - Rock 10-16 %.
    - Structure 45 %.
    - Cargo 60 %.
- **Sun background.**
  - The datasheet range is quoted at 100 klx. Lunar sun is 133 klx (DERIVED from 1361 W/m2 x 98 lm/W).
  - The background scales with the target's rho x cos(sun incidence), including the surge at the beam-to-sun phase angle.
  - A dark term of 0.05 **[ASSUMED]** gives about 18 % more range in darkness.
  - Shadows are not ray-traced **[ASSUMED]**: a shadowed point is treated as sunlit.
  - There is no atmospheric attenuation.
- **Sun glare.** A beam within 1.5 deg of the sun gets no return (the detector saturates). Out to 12 deg, extra background
  falls off as (1 - a/12)^2 **[ASSUMED]**.
- **Noise.**
  - sigma = 0.5 cm + 2.5 cm (R/90)^2 (0.1/rho)^0.94, capped at 12 cm. This fits the precision chart (see above).
  - Grazing incidence adds a footprint term: 0.10 x footprint / tan(grazing), capped at 15 cm **[ASSUMED]**.
  - Each beam has a fixed bias with sigma 0.8 cm, clipped to +-2.5 cm.
  - Ranges are quantised to 1 mm.
- **Minimum range.** Returns under 0.5 m are dropped.
- **Edge mixing.** A range jump of more than 0.3 m to the previous column in the same ring smears into a mixed return. The
  probability is the 0.18 deg divergence divided by the column step. Two surfaces less than 0.6 m apart merge into one
  return; further apart, they give a second return in dual mode **[ASSUMED]**.
- **Dust.**
  - Each wheel in contact and rolling at 0.08 m/s or more makes a spray blob of radius 0.9 m, with emission of
    v x (2 + 25|slip|).
  - The chord through a blob gives an optical depth tau = 0.0025 x emission x chord **[ASSUMED]**.
  - The return is attenuated by exp(-2 tau).
  - A phantom (kind 4) appears with probability 1 - exp(-0.3 tau). It is reported only if it beats the ground return, or as
    the second return in dual mode.
- **Lens dust.** FDIR's `ldust` derate scales `lidarCfg.range`. The model uses range / 90 as a range factor, and the
  intensity is scaled by it too.
- **Thermal.** The range factor from `thermalRangeK(T)` is 1 below 53 C, falls linearly to 0.8 at 60 C, and is 0 (no
  returns) outside -40 to 60 C. T is `sim.thermal.n.lidar.T`. `lidarPowerW()` returns 16 W nominal, plus a cold-start
  surge up to 28 W.
- **Rolling scan.** Each column carries its own firing time: the ray origin and direction are extrapolated back along the
  body velocity. Points are de-skewed to the pose at the end of the sweep. The scan carries `tp` (seconds from `t0`) for
  each point.
- **Intensity.** Each point has a reflectivity byte, about 100 x rhoEff x lens factor (0-255), Ouster style.

## Sim cost and modes

The real OS1 fires all 32 beams in every column. To save cost, the sim casts even and odd beams on alternate processed
sweeps, and casts every Mth native column. The tiers, from `config.js` `lidar.tiers` and `_lidarPolicy`:

| Speed | Mode | Sweeps processed | Columns cast | Rays/s |
|---|---|---|---|---|
| < 0.05 m/s (idle) | 2048x10 | 1 in 4 | 512 | 20,480 |
| < 0.5 m/s | 1024x10 | 1 in 2 | 256 | 20,480 |
| < 2.5 m/s | 1024x10 | every | 128 | 20,480 |
| faster | 512x20 | 1 in 2 | 128 | 20,480 |

At time scales above 1x, sweeps are skipped in proportion. Quality `low` (`setLidarQuality('low')`) halves the columns.

## Flight mount (full scale, K = 8.16)

There are two units, front port and front starboard, at (2.04, 2.14, +-1.22) m in the rover frame (optical centre). The
sim uses one at `mountLocal` (2.04, 2.17, -1.22), pitched 10 deg nose-down **[ASSUMED]**.

| Quantity | Value |
|---|---|
| Top of a capped head | 2.175 m |
| Seated module underside | 2.595 m |
| Clearance | 0.42 m |
| Two heads with halo caps | 1.04 kg, 32 W nominal |
| Print envelope at 1:8.16 | 10.7 mm diameter |

The print envelope is too small for any real part, so the prototype keeps the X2L.
