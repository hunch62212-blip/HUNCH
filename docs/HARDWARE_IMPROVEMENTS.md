# Hardware improvements (AEGIS full scale and the 1:8.16 prototype)

Written 2026-12-06 with the sim changes for the speed cap, traction control and counterbalance. Each item says what
it fixes and how the prototype can show it.

## Stability (tip margin)
1. **Sliding battery counterweight** (now in the sim): mount the two packs on a cross-slide (two fore-aft ball screws
   on a lateral linear rail). 900 kg moved 0.9 m shifts the CoM about 0.1 m. Prototype: the V5 battery on a printed
   sled driven by one V5 motor and a lead screw, IMU from the V5 Brain.
2. **Lower the carried load**: the belly carry already keeps the module low; a longer lift stroke that sets the
   module on its cradle legs before the rover drives off would cut the loaded CoM further.
3. **Wider stance option**: telescoping rocker pivots (+0.3 m a side) for side slopes; widens the support polygon
   more than any counterweight can.
4. **Active rocker lock**: a brake on the differential so the rocker-bogie stiffens on side slopes and during lift.

## Traction (slip and slide)
1. **Slip limiter on the idler reference** (now in the sim, `D.slipTarget`): each driven rim may turn at most 30 %
   faster than the free-rolling middle wheel on its side (plus 6 cm/s to break away from rest). It works down to a
   standstill, where the torque-cut traction control cannot. Measured on a 15 deg climb: 4.4 m in 30 s before
   (wheels spun to 85 % slip and dug in), 17.6 m after; 12 deg in soft soil 3.9 m -> 19.2 m. Hardware: an encoder on
   each middle (idler) hub is the only addition. Prototype: read the idler's V5 rotation sensor.
2. **Per-wheel traction control** (in the sim): torque-limit cut above 40 % slip at speed, on top of the limiter.
3. **Crab compensation** (in the sim): visual odometry measures the ground-track angle, so on a side slope the rover
   steers its track, not its nose, at the path (and dead-reckons along the track). No extra hardware.
4. **Grousers**: chevron grousers 15-20 mm tall at full scale (2 mm on the prototype tyres) roughly double the
   thrust in loose regolith.
5. **Drive all six wheels**: the two idlers carry a third of the load but give no thrust; hub motors on them raise
   usable traction by about 50 % on slopes.
6. **Wider tyres** than the current 0.61 m: lower ground pressure means less slip sinkage, the main cause of slip.

## Pickup mechanism
1. **Spreader with saddle clamps** (drawn in the sim): two box beams under the lift plate carry four rigid clamp arms
   on hinges, each swung by an outboard ball-screw actuator. Curved, rubber-lined saddle pads close on the cylinder
   shoulders at 50 deg (flat pads on a box's side rails); steel strike plates on the cargo take the wear. Pin lock
   flags (red/green), light bars (blue idle, amber lowering, green carrying), a down-looking alignment camera that
   reads two fiducial tags on the spine pad, chamfered socket lead-ins, and a drag chain for the cables. Prototype:
   two V5 motors with printed cam arms, a Pi camera looking down through the plate.
2. **Universal cradle interface**: every cargo, cylinder or box, sits on the same cradle (skid beams, end legs) with
   the spine pad at one height, so one lift and one clamp set fit every payload.
3. **Load cells in the pins**: lets the controller know the carried mass and CoM before it moves, so the
   counterweight starts in the right place.

## Obstacles and routes (software, in the sim)
1. **Obstacle guard**: a reactive layer under the planner stops the rover 1 m short of any mapped rock in the corridor
   it is actually driving (curved with the turn), backs off and replans. Rocks are drawn as red rings, the camera
   range as a dashed ring.
2. **Clearance-aware planner**: cost rises within 8 m of the hard inflation, so routes keep a margin and go around
   rock fields; corners are rounded with arcs the rover can drive (6 m empty, 18 m loaded), shrunk where needed.
3. **Stuck marks**: where the rover gets stuck, a 3 m keep-out is marked so the replan goes around it.
4. **Lined-up port approach**: the route to a port reaches a point 30 m back on the port axis from outside a 24 m
   lane, then drives the last 30 m straight, so the loaded rover (18 m turn radius) arrives on the axis, not across it.
   A rock on that run makes it plan direct. Stopping at the end of the axis without capture backs off and retries.
5. Hardware that would help most: a forward range sensor (stereo pair or a solid-state LiDAR) so the guard works in
   the dark and on dust-covered rocks the camera misses.

## Sensing and electronics
1. **IMU at the CoM** (accel + gyro) for the counterweight and the tip margin; the Pi 4 camera alone cannot do it.
2. **Current sensing per hub** to back up the slip estimate and catch a stall early.
3. **Watchdog**: keep the 250 ms heartbeat kill on the drive (already in `firmware/v5_drive`).

## Speed and acceleration caps
The 1 m/s and 0.3 m/s^2 caps are enforced in the drive layer. On hardware, put the same caps in the motor controller
firmware (not only the planner) so a bad command can never exceed them.
