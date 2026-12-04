// v5_clamp.scad - parametric clamp for a VEX V5 11W smart motor + wheel hub, for the prototype pods.
// Open in OpenSCAD (free), set `part`, press F6, export STL, then run cad/fusion/tools/print_check.py.
//
// Why a separate file: the Fusion MCP was offline and VEX's own CAD was not reachable (store page 403),
// so NO motor dimension below is known from a source. Every value tagged [MEASURE] must be taken from YOUR
// motor with calipers. Print part="fit_test" first (about 10 minutes): if the motor body slides in with a
// light press and does not rock, the numbers are right. Then print part="clamp".
//
// Print: PETG or ASA (the motor runs warm; PLA softens near 55-60 C). 5 walls, 60% infill, no supports
// if printed with the flange face down.

part = "fit_test";        // "fit_test" | "clamp" | "hub"

// ---- [MEASURE] motor body (the rectangular housing, not the shaft end) ----
mot_w   = 44.0;   // [MEASURE] housing width  (mm)
mot_h   = 44.0;   // [MEASURE] housing height (mm)
mot_len = 80.0;   // [MEASURE] housing length (mm), used for the full clamp pocket depth
slip    = 0.25;   // clearance per side; tune with fit_test (use clr_slip from params.csv)

// ---- clamp design ----
wall      = 5.0;      // wall around the pocket
pocket_d  = 45.0;     // how much of the motor body the clamp grips (mm)
flange_t  = 12.0;     // flange thickness that takes the 2 x M4 inserts into the link bar
ear_off   = 30.0;     // first M4 hole distance from the motor axis, along the link (params: mot_ear_off)
ear_pitch = 32.0;     // M4 hole pitch (params: mot_ear_pitch)
m4_insert_d = 5.6;    // heat-set insert hole for M4 (check your insert datasheet)
m3_clear = 3.4;  m3_insert_d = 4.2;
slit = 1.5;           // pinch slit so an M3 bolt can squeeze the pocket
shaft_x = 0.0; shaft_y = 0.0;   // [MEASURE] motor output shaft offset from the housing centre (mm)

// ---- hub (wheel to motor shaft) ----
shaft_sq = 8.0;       // [MEASURE] V5 output is a square socket on the motor; hub peg size to fit it
hub_d = 30.0;  hub_len = 22.0;
disc_bc = 22.0;       // M3 bolt circle onto the printed wheel disc (matches idl_bc style)

$fn = 64;

module pocket(w, h, d) { translate([-(w + 2*slip)/2, -(h + 2*slip)/2, -0.01]) cube([w + 2*slip, h + 2*slip, d + 0.02]); }

module clamp() {
  ow = mot_w + 2*slip + 2*wall; oh = mot_h + 2*slip + 2*wall;
  difference() {
    union() {
      translate([-ow/2, -oh/2, 0]) cube([ow, oh, pocket_d]);                      // pocket body
      translate([0, -oh/2, 0]) cube([ear_off + ear_pitch + 10, oh, flange_t]);   // flange toward the link
      translate([-10, oh/2 - 1, 8]) cube([20, 9, 16]);                             // pinch ear (top)
    }
    translate([0, 0, 0]) pocket(mot_w, mot_h, pocket_d);
    translate([-slit/2, 0, -1]) cube([slit, oh/2 + 12, pocket_d + 2]);              // pinch slit
    translate([-15, oh/2 + 3.5, 16]) rotate([0, 90, 0]) cylinder(d = m3_clear, h = 15);     // M3 clearance
    translate([slit/2, oh/2 + 3.5, 16]) rotate([0, 90, 0]) cylinder(d = m3_insert_d, h = 12); // M3 insert side
    for (k = [0:1]) translate([ear_off + k*ear_pitch, 0, -1]) cylinder(d = m4_insert_d, h = flange_t - 3 + 1); // M4 inserts
    translate([-ow/2 + 3, -4, -1]) cube([10, 8, 6]);                                // wire notch
  }
}

module fit_test() {   // 10 mm slice of the pocket: checks slip and the real housing size
  ow = mot_w + 2*slip + 2*wall; oh = mot_h + 2*slip + 2*wall;
  difference() { translate([-ow/2, -oh/2, 0]) cube([ow, oh, 10]); pocket(mot_w, mot_h, 10); }
}

module hub() {
  difference() {
    union() { cylinder(d = hub_d, h = hub_len); translate([0, 0, hub_len]) cylinder(d = hub_d + 10, h = 5); }
    translate([-shaft_sq/2 - slip, -shaft_sq/2 - slip, -1]) cube([shaft_sq + 2*slip, shaft_sq + 2*slip, 14]); // peg socket, [MEASURE]
    for (k = [0:3]) rotate([0, 0, 45 + 90*k]) translate([disc_bc/2, 0, hub_len + 6]) cylinder(d = m3_clear, h = 6, center = true);
    translate([0, 0, 6]) rotate([0, 90, 0]) cylinder(d = m3_insert_d, h = hub_d);   // set-screw hole for the shaft
  }
}

if (part == "fit_test") fit_test();
else if (part == "clamp") clamp();
else hub();
