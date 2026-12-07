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
1. **Per-wheel traction control** (now in the sim): needs a wheel speed sensor per hub plus a ground-speed source
   (visual odometry or the idler wheels, which do not slip). Prototype: V5 motor encoders plus the free-rolling
   middle wheels as the reference.
2. **Grousers**: chevron grousers 15-20 mm tall at full scale (2 mm on the prototype tyres) roughly double the
   thrust in loose regolith.
3. **Drive all six wheels**: the two idlers carry a third of the load but give no thrust; hub motors on them raise
   usable traction by about 50 % on slopes.
4. **Wider tyres** than the current 0.61 m: lower ground pressure means less slip sinkage, the main cause of slip.

## Pickup mechanism
1. **Saddle clamps** (drawn in the sim): four hinged clamps beside the spine pins so the module cannot swing or walk
   on rough ground. One linear actuator per pair. Prototype: two V5 motors with printed cam arms.
2. **Universal cradle interface**: every cargo, cylinder or box, sits on the same cradle (skid beams, end legs) with
   the spine pad at one height, so one lift and one clamp set fit every payload.
3. **Load cells in the pins**: lets the controller know the carried mass and CoM before it moves, so the
   counterweight starts in the right place.

## Sensing and electronics
1. **IMU at the CoM** (accel + gyro) for the counterweight and the tip margin; the Pi 4 camera alone cannot do it.
2. **Current sensing per hub** to back up the slip estimate and catch a stall early.
3. **Watchdog**: keep the 250 ms heartbeat kill on the drive (already in `firmware/v5_drive`).

## Speed and acceleration caps
The 1 m/s and 0.3 m/s^2 caps are enforced in the drive layer. On hardware, put the same caps in the motor controller
firmware (not only the planner) so a bad command can never exceed them.
