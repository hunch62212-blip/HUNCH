# NASA design features in AEGIS-V2

This is what a NASA review would look for on a surface cargo rover that must work for years, and where each item
now lives in the V2 sim (`v2/`).

- **sim** means the feature changes the physics, power or thermal numbers, or the fault and mission logic.
- **render** means it is drawn on the rover.
- **HUD** means there is a readout or a button for it.

Values without a source are tagged `[ASSUMED]` in `v2/src/params`. See `docs/NASA_REVIEW.md` for the things NASA
would *not* accept (VEX parts, consumer avionics) and `docs/HARDWARE_IMPROVEMENTS.md` for hardware upgrades.

## Thermal control (radiators)

1. **Louvered radiators.**
   - The vault has two side panels with 12 m² of silvered OSR in total. The battery has a 3 m² top panel.
   - Louver blades open from 15 to 30 °C (battery: 25 to 35 °C), so heat rejection follows the load.
   - Sim: `systems/thermal.ts`. Render: mirror panels behind louver blades that turn edge-on as they open. HUD: louver %.
2. **Hinged MLI dust covers on the radiators.** This is Apollo LRV practice: covers shut while driving, opened at stops, dust brushed off.
   - Auto policy:
     - shut while driving;
     - open at a stop (after 20 s) if a node is warm, or while driving if a node runs hot;
     - shut again once the nodes are cool, which also cuts the night heat leak.
   - The operator can force the covers open or shut.
   - Sim: `Thermal.covers()`. Render: gold MLI covers that swing up into sun shades, and a lid on the battery canopy. HUD: Covers auto / open / shut.
   - Measured: on a parked rover at night with 150 W in the vault, shut covers need 24 W of heater power on average. Open covers need 367 W. Over a 354 h night that is about 8.5 kWh instead of 130 kWh.
3. **Phase-change heat sink.** The vault holds 12 kg of n-octadecane wax (melts at 28.2 °C, 244 kJ/kg, 2.9 MJ). While the covers are shut it melts and holds the vault at 28 °C. At the next stop it refreezes.
   - Measured on one full round (mission CY):
     - vault peak 28.2 °C;
     - covers open 16 % of the time;
     - wax 12 % melted at the end.
   - Sim: wax enthalpy in `Thermal.step()`. HUD: wax % melted.
4. **Survival heaters and thermal switches.** These already existed:
   - vault and battery heaters with survival set points;
   - hub-motor freeze heaters;
   - variable-emittance hub coatings.

## Dust

5. **Dust on the radiators.**
   - Wheel-thrown dust builds up per metre driven. Most of it is kept off by shut covers (3 % gets past the seals).
   - The top battery panel gets half as much as the side panels.
   - Dust raises solar absorptance from 0.15 toward 0.75.
   - Sim: `Thermal.dust`. Render: the panels grey out with dust. HUD: dust % side and top.
6. **Electrodynamic dust shield (EDS).** NASA flew an EDS demonstration on Blue Ghost Mission 1 in 2025.
   - One 60 s, 60 W cycle lifts 80 % of the loose dust. It runs only with the covers open, and adhered fines (4 %) stay.
   - It runs automatically at a stop once a panel is 25 % covered, or on the operator's command.
   - Sim: `Thermal.startEds()`. HUD: Dust clean button and cycle count.
   - The camera window dust faults (`ldust`, `cdust`) use the same idea; fixing them is a cleaning, not a swap.

## Repairability (maintainability)

7. **Line-replaceable units (LRUs).** There are 21 LRUs with repair time, field or dock repair, mass and MTBF (`params/faults.ts`).
   - Render: front-access drawers in the deck faces for FC, PDU, IMU, radio and heater controllers (A side and B side) and the four motor controllers. They have:
     - yellow EVA handles;
     - captive fastener heads;
     - placards;
     - a status light per unit.
8. **Swaps take time and need the right place.** A swap needs:
   - a detected fault;
   - the rover standing still, with no running mission (or the mission on hold);
   - field units can be swapped anywhere, while dock units (wheel end, battery string, lift actuator, pin drive, coupler) need the rover coupled to the dock.

   During the swap:
   - the rover is held for the unit's repair time (10-90 min);
   - moving abandons the swap and keeps the spare;
   - one swap clears every fault of that unit (a wheel-end swap fixes a seize and a cooling fault together).

   Sim: `Health.startSwap()`. Render: the drawer being swapped blinks amber and slides out, and failed units light red. HUD: Maintenance list with a Swap button per failed unit (Clean for a dusty sensor window), the reason when it is not possible, a progress bar and Cancel. The copilot can propose a swap, a cover mode or a dust shield cycle.
9. **Spares logistics.** There is a field kit on the rover (56 kg of light units) and a depot at the power dock.
   - Docking tops the kit up from the depot.
   - Sim: `SPARES`, `Health.kit` / `depot`. HUD: spares per unit in each fault row, and the kit mass left. The judge report lists the spares, swaps and radiator state.
10. **Fail-safe mechanisms.**
    - The new dust cover drive fault (`cover`) acts at once: the covers stay shut, which risks overheating.
    - On detection a spring release latches them open (fail-safe: dust over heat).
    - While the drive is failed, cover commands are refused with the reason. The dust shield is refused while the covers are stuck shut.
    - Swap the drive in the field (20 min).
    - This is in `docs/FAULT_PROCEDURES.md`.

## Already in the sim (kept)

11. **Redundancy:**
    - A/B flight computers, PDUs, IMUs, radios and heater controllers;
    - losing one side degrades, and losing both applies the severe response.
12. **FDIR:** every fault mode has detection time, automatic response and operator steps, and is injectable from the judge console.
13. **Safing:**
    - E-stop on a dedicated radio and a 250 ms heartbeat watchdog;
    - safe mode;
    - hold-stop responses.
14. **Margins:**
    - tip margin with auto counterbalance;
    - speed and acceleration caps;
    - pack reserve and a night plan (continue, return to the dock or strand in survival).
15. **Radiation:** single-event upsets are modelled (FC hold and reset). Rad-tolerant parts are a hardware item, not simulated.

## Not simulated (hardware only)

Real flight hardware would also need:
- vacuum-rated lubricants and labyrinth seals on the wheel ends;
- keyed blind-mate connectors with dust caps;
- the standard EVA tool interface on the fasteners;
- tether points rated for crew loads;
- outgassing-screened materials.

The render shows handles, fasteners, tether rings and placards, but their strength and fit are not checked.
