# AEGIS-V1 prototype rocker-bogie: build and setup manual

Status of this package (read first): the code is unit-tested on a Mac (VEX avoidance logic, packet codec, Pi bridge core, lab planner, command parser). **Nothing has been run on a real V5 Brain, Pi, LiDAR or motor.** Everything that depends on hardware is tagged `[VERIFY]` with a bench test below. Values without a source are `[ASSUMED]`.

Contents: 1 Safety · 2 What you are building · 3 BOM and tools · 4 Printing · 5 Assembly · 6 Wiring and power · 7 VEX setup · 8 Pi 4 setup · 9 Link test · 10 Map the lab and drive to waypoints · 11 Calibration · 12 Pre-run checklist · 13 Battery care · 14 Maintenance and spares · 15 (removed) · 16 Test log · 17 Risk register · 18 Troubleshooting · 19 FAQ · 20 Glossary

---

## 1. Safety

1. First power-up with the wheels **off the ground** (rover on a block).
2. Keep a hand on the controller **B button (E-stop)** or the big E-STOP in the web UI for every run.
3. Never connect the VEX battery to the LiFePO4 pack or share a ground rail between them without reading section 6.
4. Do not charge LiPo/LiFePO4 unattended; use a fire-safe bag.
5. Motors and clamps get warm: PLA softens near 55 to 60 C. Motor-adjacent parts are PETG/ASA in the manifest.
6. Pinch points: pivots and wheels. Tie hair and sleeves back.
7. The software slows and stops for obstacles, but sensors miss thin, dark, glass or angled objects. Never rely on it near people's feet or stairs.

## 2. What you are building

A 6-wheel rocker-bogie skid-steer rover at print scale (K = 8.3 vs the full-size AEGIS-V1). **4 outer wheels are driven** by VEX V5 11W motors; the 2 middle wheels roll free. Layers:

| Layer | Hardware | Job |
|---|---|---|
| Reflex | V5 Brain + 4 Distance sensors (front, left, right, down) + IMU | Drives wheels, governs speed near obstacles, 250 ms watchdog, E-stop. Works alone with the controller. |
| Navigation | Raspberry Pi 4 + LiDAR | SLAM map of the lab, planning, waypoint driving. Sends velocity to the Brain. |
| Interface | Web page on the Pi | Click a waypoint or a saved place. |

Priority on the Brain (highest first): E-stop, controller sticks, Pi commands (only while the link is alive), auto-roam, idle. The Pi can never override a stop: its velocity goes through the same obstacle governor.

3D model: run `npm run dev` and open `http://localhost:5173/prototype.html` (toggles, exploded view, section cut, measure, 14 numbered features).

## 3. BOM and tools

| Qty | Item | Note |
|---|---|---|
| 4 | VEX V5 11W Smart Motor + red 100 rpm cartridge | Green (200 rpm) only if torque is fine; see `docs/VEX_HARDWARE_PLAN.md` |
| 1 | V5 Brain, 1 V5 Controller (+ Radio or cable), V5 Battery | |
| 4 | V5 Distance Sensor | front, left, right, down (cliff) |
| 1 | V5 Inertial Sensor | gyro heading |
| 6 | 127.8 mm wheels with cleats | CAD radius 63.9 mm; the firmware assumes 65 mm: calibrate (section 11) |
| 1 | Raspberry Pi 4, 4 GB+ | 8 GB nicer; 32 GB+ A1 microSD, active cooling |
| 1 | 2D LiDAR | model `[VERIFY]` (docs say YDLIDAR; set `ydlidar.yaml`) |
| 1 | 15 Ah LiFePO4 + buck converter (5 V, 3 A+) for the Pi | separate from the VEX battery |
| - | Smart cables, USB-A to micro-USB for Brain, M3/M4 hardware, pivot pins | |
| - | Calipers, hex keys, soldering iron, multimeter, tape measure, a few kg of PETG/PLA | |

## 4. Printing

Files: `cad/fusion/out/stl/` (parts) and `cad/fusion/out/print/PRINT_MANIFEST.md` (per part: material, infill, orientation, mass, time).
Regenerate the manifest: `python3 cad/fusion/tools/print_check.py` (`--bed X Y Z` for your bed, `--bigbed` for 350+ mm).

Result for a 250 x 250 x 250 mm bed (also fits 220): **77 parts, about 2.5 kg, about 207 h**, nothing over-size. Your printer is unknown: if the bed is smaller than 220 mm, re-run the script with your size; it lists what to split.

Order:
1. **Fit coupon** (`PRT_FIT_COUPON_*`). Check the pegs fit the holes. Too tight or loose: change `clr_slip` in `cad/fusion/params.csv`, re-export, reprint.
2. V5 motor mounts, then bushings (print 2x spares).
3. Rocker-bogie links, spacers, corner brackets.
4. Chassis tub and electronics trays.
5. Sensor nose, LiDAR mast.
6. Optional: arm and cargo (parts rack in the 3D viewer).

Settings: 0.2 mm layer, 3 to 4 walls. PLA is fine for brackets and the tub indoors. **Use PETG or ASA for motor mounts, bushings, pins and anything near motors or battery** (the manifest marks them). Orientation is in the manifest.

V5 clamp: the exact V5 motor outline is not in the CAD (VEX CAD download was blocked). `cad/fusion/v5/v5_clamp.scad` is parametric with `[MEASURE]` placeholders. Caliper the motor (body width, height, mounting hole spacing, output shaft position), enter the numbers at the top of the file, print the `fit_test` first, then the clamp and hub. `20_drive_pods.py` still builds the old 37D-motor clamp; replace it once the V5 clamp fits.

## 5. Assembly (order)

1. Tub and electronics trays. 2. Rocker pivots on the tub sides (bushings pressed in, pins retained). 3. Bogie on each rocker end through the differential. 4. Motor mounts on the 4 outer wheel positions; motors, then wheels. 5. Free middle wheels. 6. Sensor nose (front Distance sensor, cliff sensor facing down), side sensors on the TOF mounts. 7. LiDAR mast at the rear, clear 360 degree view. 8. Brain, Pi, batteries in the tub; strain-relief all cables.

Check: lift the rover by the tub; all 6 wheels should hang, the rocker should swing freely end to end, nothing binds.

## 6. Wiring and power

```
LiFePO4 15Ah -> buck 5V -> Pi 4 (USB-C) ... Pi USB -> LiDAR
VEX Battery -> Brain -> smart ports 1..9
Brain USB (micro-USB) --------> Pi USB (data link, no power sharing)
```
- Two power systems on purpose: the Brain and motors run only from the VEX battery. Do not wire the LiFePO4 to the Brain.
- The USB cable carries data only. The Brain stays powered by its own battery.
- Smart ports (edit `firmware/v5_drive/include/v5_config.h` if yours differ): 1 front-left, 2 front-right, 3 rear-left, 4 rear-right, 5 IMU, 6 front Distance, 7 left Distance, 8 right Distance, 9 down Distance.
- Motor direction: right-side motors are reversed in config (`REV_FR`, `REV_RR`). If one side drives backwards on the bench, flip that flag.
- Label every cable at both ends.

## 7. VEX setup

### 7.1 Install tools (Mac)
```bash
pip install pros-cli          # PROS 4 tooling; also needs the ARM GCC toolchain, pros will offer to install it
pros --version
```
Update the Brain and controller firmware with VEXcode or VEX's Brain updater before first use.

### 7.2 Create the project and flash
The firmware source is in `firmware/v5_drive/` and is host-tested. To build for the Brain:
```bash
bash firmware/v5_drive/make_pros_project.sh   # creates a PROS project and copies in the sources
cd <printed project folder>
pros make
pros upload                                   # Brain plugged into the Mac by USB
```
`[VERIFY]` This has never been compiled for a Brain. If `pros make` errors, the fix is usually in `src/main.cpp` includes or `v5_config.h` port numbers; send me the compiler output.

### 7.3 Host tests (no hardware)
```bash
bash firmware/v5_drive/run_tests.sh
```

### 7.4 Bench tests (wheels OFF the ground)
| # | Test | Pass |
|---|---|---|
| 1 | Power on, Brain screen shows status | Screen shows flags and cmd |
| 2 | Left stick up | All 4 wheels forward |
| 3 | Right stick right | Left side forward, right side back |
| 4 | Hand 20 cm in front of the front sensor, stick forward | Wheels slow to a stop. Remove the hand: it moves again |
| 5 | Side sensor: hand 15 cm from the left | Steers away / slows |
| 6 | Cover the down sensor | Cliff flag, motion stops |
| 7 | Unplug the front sensor | Sensor fault flag, creeping speed only |
| 8 | Press B | E-stop; Y clears |
| 9 | Press X | Auto-roam on: it drives and turns away from obstacles; X again stops it |

Fault flag bits on the Brain: 8 obstacle, 16 sensor lost, 32 cliff (`docs/VEX_PACKET_SPEC.md`).
Controller: left stick forward/back, right stick turn, **X** roam toggle, **B** E-stop, **Y** clear.

First floor test: rover in an empty 3 m x 3 m area, slow, E-stop in hand.

## 8. Pi 4 setup

1. Flash **Ubuntu Server 24.04 (64-bit)** to the microSD with Raspberry Pi Imager; set Wi-Fi, hostname `aegis`, an SSH user.
2. Copy this repo's `pi/` and `firmware/pi_link/` to the Pi (`scp -r`).
3. Run:
```bash
cd pi && sudo bash setup.sh      # adds swap, ROS 2 Jazzy, Nav2, slam_toolbox, YDLIDAR driver, udev rule
```
`[VERIFY]` Never run on a Pi. It takes a while; use 4 GB+ RAM. Run RViz on the Mac, not the Pi.
4. Plug the Brain in by USB and run `bash pi/find_vex_port.sh`. The Brain shows two serial ports; the **user** port carries our frames. Put its interface number in `pi/udev/99-vex.rules` (default 03 is a guess), then reload udev and replug. You should get `/dev/vex_drive`.
5. Add yourself to `dialout`, log out and in.
6. LiDAR: edit `pi/aegis_bringup/config/ydlidar.yaml` for your model and baud (`[VERIFY]`).
7. Build the package (`colcon build` as in `pi/README.md`).

## 9. Link test (Pi to Brain)

Wheels off the ground.
```bash
python3 -m serial.tools.miniterm /dev/vex_drive 115200   # you should see binary frames from the Brain
ros2 launch aegis_bringup bringup.launch.py              # bridge + LiDAR
ros2 topic echo /odom
ros2 topic pub -r 10 /cmd_vel geometry_msgs/Twist "{linear: {x: 0.2}}"
```
Pass: wheels turn slowly forward; stop publishing and they stop within about half a second (0.3 s Pi timeout plus the 250 ms Brain watchdog). `[VERIFY]` PROS may wrap USB serial in COBS framing; if the Pi sees garbage, disable COBS on the Brain side as described in the PROS serial docs, or use a smart-port serial adapter.

## 10. Map the lab and drive to waypoints

### 10.1 Try the UI on the Mac first (no robot)
```bash
pip install aiohttp pillow numpy pyyaml
python3 pi/webui/server.py --backend sim        # open http://localhost:8080
```
The sim has a demo lab with places `whiteboard`, `doorway`, `storage`. Click the map for a waypoint, press Go. Points inside walls or inside the no-go margin (robot radius about 0.52 m inflation) are refused. Draw keep-out zones, add hidden obstacles, queue several waypoints, save named places.

### 10.2 Map the real lab (drive and scan)
```bash
ros2 launch aegis_bringup mapping.launch.py     # bridge, LiDAR, slam_toolbox
```
Drive slowly with the controller (or sticks over the Brain) around the lab, closing loops (return to where you started) and pausing at corners. Save:
```bash
ros2 run nav2_map_server map_saver_cli -f ~/lab_map
```
This writes `lab_map.pgm` and `lab_map.yaml`. A hand-drawn floor plan can also be imported in the web UI as a starting map.

### 10.3 Drive to waypoints
```bash
ros2 launch aegis_bringup navigation.launch.py map:=$HOME/lab_map.yaml
python3 pi/webui/server.py --backend ros --map $HOME/lab_map.yaml
```
Open `http://aegis.local:8080`. Pose the rover where it is on the map once (start position), then click a waypoint. The page shows the planned path and the no-go margin before you press Go. Use the E-STOP button at any time. `[VERIFY]` the ROS backend and Nav2 config are syntax-checked only; expect tuning (speeds, inflation, localisation).

Safety layering: the web UI refuses unsafe waypoints, Nav2 plans around inflated obstacles, and the Brain governor slows and stops from its own sensors regardless.

## 11. Calibration

1. **Wheel diameter**: drive 2.00 m by tape measure at a known commanded speed; if the odometry (`/odom`) differs, scale `WHEEL_R_M` in `drive_core.h`. CAD says 63.9 mm radius, firmware says 65 mm.
2. **Track width**: firmware `TRACK_M` is 0.554 m, from the VEX CAD (`tr_z` 277 mm). Spin the rover 10 full turns commanded at a known rate and compare; if the measured value differs by more than 3 %, set `TRACK_M` to it and note it in `CHANGES.md`.
3. **Distance sensor offsets**: measure from sensor face to nose/side, enter in `v5_config.h`.
4. **Cliff nominal height**: over flat floor read the down sensor, put the value in `FLOOR_NOMINAL_M`.
5. **IMU**: let it calibrate while the rover is still after power-up.

## 12. Pre-run checklist
- [ ] Batteries charged, secured; VEX and LiFePO4 not connected to each other
- [ ] Wheels spin freely, pivots free, screws tight
- [ ] Sensors clean, unblocked; LiDAR window clear
- [ ] B (E-stop) tested this session
- [ ] Area clear, people told, no stairs or drops
- [ ] Map matches the room today (furniture moved? re-scan)

## 13. Battery care
VEX battery: charge on its charger, store at partial charge. LiFePO4: use its own charger, never over-discharge (stop at about 20 percent). Check swelling, warmth, and cable wear every session.

## 14. Maintenance and spares
Print spare bushings (round and slotted), corner brackets, feet, sensor mounts, pins. Check clamps for creep weekly, re-tighten M3. Spare smart cables, a spare Distance sensor, spare USB cable. Re-calibrate after any wheel change.

## 15. (removed)
The optional AI command box was dropped. Waypoints are chosen by clicking the map or a saved place.

## 16. Test log sheet
| Date | Test (section) | Result | Notes / fix |
|---|---|---|---|
| | Fit coupon | | |
| | Bench 1 to 9 | | |
| | Link test | | |
| | Calibration | | |
| | First map | | |
| | First waypoint | | |

## 17. Risk register
| Risk | Likelihood | Effect | Mitigation |
|---|---|---|---|
| PLA softens at motors | Med | Clamp creep | PETG/ASA at motors |
| V5 clamp does not fit | High (unmeasured) | Rework | Print fit_test first |
| PROS build or COBS issue | Med | No link | Smart-port serial fallback |
| Pi 4 too slow for Nav2 | Med | Laggy nav | Light config, lower speeds, Pi 5 |
| LiDAR driver mismatch | Med | No map | Check model and Jazzy branch |
| Sensor misses object | Med | Collision | Slow speed, E-stop in hand |
| Track width wrong | Med | Turns off | Spin calibration |

## 18. Troubleshooting
| Symptom | Check |
|---|---|
| One side backwards | Flip `REV_*` in `v5_config.h` |
| No `/dev/vex_drive` | `find_vex_port.sh`; fix interface number in udev rule; replug |
| Garbage from Brain | COBS framing; see section 9 |
| Rover creeps only | Sensor fault flag (16): check Distance sensor cables/ports |
| Rover stops for no reason | Down sensor reading wrong (flag 32): set `FLOOR_NOMINAL_M` |
| Pi commands ignored | Link not RUN, E-stop latched (press Y, re-arm), or controller sticks active |
| UI refuses a waypoint | It is inside the no-go margin or a wall; pick a point further from obstacles |
| Map drifts | Drive slower, close loops, add features, check LiDAR mount is rigid |

## 19. FAQ
**Can it run without the Pi?** Yes: controller drive with avoidance, plus X auto-roam.
**Why is the printed size 8.3x smaller?** It is the scale model of the full AEGIS-V1.
**Can the model drive the rover?** No. It only chooses place names.
**Is this tested?** Logic yes (Mac); hardware no.

## 20. Glossary
**PROS**: open-source VEX V5 C++ environment. **Brain**: V5 controller board. **Smart port**: V5 device port. **SLAM**: building a map while locating in it. **Nav2**: ROS 2 navigation stack. **Costmap / inflation**: map where obstacles are grown by robot radius for safety. **E-stop**: latched emergency stop. **Watchdog**: stops the motors if heartbeats stop. **COBS**: byte framing that PROS can apply to USB serial. **`[VERIFY]` / `[ASSUMED]`**: needs a real check / unsourced value.
