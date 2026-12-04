// Doso Grinder Adapter Neck Customizer (MakerWorld Parametric Model)
// Generates a print-ready adapter neck that screws directly into Doso's
// grinder_adapter_seat (3x M3 on 54 mm BCD) and fits your grinder or hopper.

/* [1. Quick Start] */

// Grinder preset (select Custom to use Tab 2 dimensions)
grinder_preset = "baratza_encore_sd"; // [baratza_encore_sd:Baratza Encore Single-Dose Hopper (71.0 / 68.2 mm), sample_55_tilted:Doso Sample 55 mm Inlet (10 deg tilt), custom:Custom Grinder (use Tab 2)]

// How the 3x M3 screws fasten into the neck
fastener_style = "boss_tapping"; // [boss_tapping:Thin Floor + M3 Self-Tapping Bosses (Recommended), boss_insert:Thin Floor + M3 Heat-Set Insert Bosses, nut_trap:Thin Floor + Captive M3 Hex Nuts, solid_plate:Full Solid Plate]

// Engagement depth onto or into the hopper/grinder (mm)
engagement_depth = 25; // [8:1:40]

/* [2. Custom Grinder] */

// How the neck grips the hopper or grinder throat
fit_mode = "dual_channel"; // [dual_channel:Dual-Wall Groove (thin-wall hopper rim), inner_spigot:Inner Spigot Only (grinder inlet ID), outer_skirt:Outer Skirt Only (fits over hopper OD)]

// Measured outer diameter of hopper rim in mm (Dual-Wall & Outer Skirt)
hopper_outer_diameter = 71.0; // [35:0.1:120]

// Measured inner diameter of hopper/grinder opening in mm (Dual-Wall & Inner Spigot)
hopper_inner_diameter = 68.2; // [30:0.1:115]

// Grinder throat tilt in degrees (0 for vertical hoppers like Encore)
tilt_angle = 0; // [0:0.5:25]

// Radial clearance per side for 3D-printer tolerance (mm)
fit_clearance = 0.30; // [0.05:0.05:0.80]

/* [3. Advanced (0 = Auto)] */

// Radial wall thickness of inner spigot and outer skirt (mm)
wall_thickness = 3.0; // [1.6:0.2:6.0]

// Mounting floor thickness in mm (0 = Auto: 4.0 mm bosses, 4.8 mm nut trap, 10.0 mm solid)
floor_thickness = 0; // [0:0.2:14]

// Blind M3 screw hole depth in mm (8 mm fits M3x10 or M3x12 CSK through 4 mm seat)
screw_hole_depth = 8.0; // [5.0:0.5:12.0]

// Self-centering lead-in bevel at hopper entry in mm (0 = square entry)
lead_in_chamfer = 1.5; // [0:0.25:3.0]

// Outer edge bevel in mm (0 = sharp 90 deg)
outer_edge_chamfer = 0.5; // [0:0.1:2.0]

// Center bean drop hole diameter in mm (33.0 mm matches grinder_adapter_seat)
chute_diameter = 33.0; // [27.0:0.5:45.0]

// Curve resolution ($fn)
smoothness = 120; // [48:12:180]

/* [Hidden] */

$fn = smoothness;
eps = 0.05;

// Doso grinder_adapter_seat M3 bolt pattern (print orientation: Z=0 mates to seat underside)
SEAT_BOLT_R      = 27.0;
NECK_HOLE_ANGLES = [90, -30, -150];

// Active grinder parameters
eff_fit_mode =
    (grinder_preset == "baratza_encore_sd") ? "dual_channel" :
    (grinder_preset == "sample_55_tilted")  ? "inner_spigot" :
    fit_mode;

eff_hopper_od =
    (grinder_preset == "baratza_encore_sd") ? 71.0 :
    (grinder_preset == "sample_55_tilted")  ? 62.0 :
    hopper_outer_diameter;

eff_hopper_id =
    (grinder_preset == "baratza_encore_sd") ? 68.2 :
    (grinder_preset == "sample_55_tilted")  ? 55.0 :
    hopper_inner_diameter;

eff_tilt =
    (grinder_preset == "baratza_encore_sd") ? 0.0 :
    (grinder_preset == "sample_55_tilted")  ? 10.0 :
    tilt_angle;

eff_engage =
    (grinder_preset == "sample_55_tilted")  ? min(engagement_depth, 20) :
    engagement_depth;

// Derived collar radii
has_spigot  = (eff_fit_mode == "dual_channel" || eff_fit_mode == "inner_spigot");
has_skirt   = (eff_fit_mode == "dual_channel" || eff_fit_mode == "outer_skirt");
has_channel = (eff_fit_mode == "dual_channel");

safe_hopper_id = has_channel ? min(eff_hopper_id, eff_hopper_od - 0.8) : eff_hopper_id;

r_chute      = chute_diameter / 2;
r_spigot_out = max(r_chute + wall_thickness + 1.0, safe_hopper_id / 2 - fit_clearance);
r_spigot_in  = max(r_chute, r_spigot_out - wall_thickness);
r_skirt_in   = max(r_spigot_out + 0.8, eff_hopper_od / 2 + fit_clearance);
r_skirt_out  = r_skirt_in + wall_thickness;

r_collar_out = has_skirt ? r_skirt_out : r_spigot_out;
r_collar_in  = has_spigot ? r_spigot_in : r_skirt_in;

// Derived fastener & boss sizing
boss_r =
    (fastener_style == "boss_insert") ? 5.0 :
    (fastener_style == "nut_trap")    ? 4.8 :
    4.5;

hole_pilot_d =
    (fastener_style == "boss_insert") ? 4.0 :
    (fastener_style == "nut_trap")    ? 3.4 :
    2.6;

hole_eff_depth =
    (fastener_style == "boss_insert") ? max(6.5, min(screw_hole_depth, 8.0)) :
    screw_hole_depth;

boss_needed_h =
    (fastener_style == "nut_trap") ? 4.8 :
    hole_eff_depth + 2.0;

boss_clears_hopper =
    has_spigot ? (SEAT_BOLT_R + boss_r <= r_spigot_out - 0.5)
               : (SEAT_BOLT_R + boss_r <= safe_hopper_id / 2 - 0.5);

auto_floor_h =
    (fastener_style == "solid_plate") ? boss_needed_h :
    (fastener_style == "nut_trap")    ? 4.8 :
    (eff_tilt > 0.01)                 ? boss_needed_h :
    (!boss_clears_hopper)             ? boss_needed_h :
    4.0;

eff_floor_h =
    (floor_thickness > 0) ? max(floor_thickness, (fastener_style == "nut_trap" ? 4.8 : 3.2)) :
    auto_floor_h;

// Mounting flange radius always covers the M3 bolt circle and hopper rim
min_flange_for_bolts  = SEAT_BOLT_R + boss_r + 2.0;
min_flange_for_hopper = (has_spigot && !has_skirt) ? (eff_hopper_id / 2 + 4.0) : r_collar_out;
r_flange_out = max(r_collar_out, min_flange_for_bolts, min_flange_for_hopper);

z_neck_top = eff_floor_h + eff_engage;

// Clamped chamfers
spigot_chamf_w = min(lead_in_chamfer * 0.8, wall_thickness * 0.45);
spigot_chamf_h = min(lead_in_chamfer * 1.35, eff_engage * 0.35);
skirt_chamf_w  = min(lead_in_chamfer * 0.67, wall_thickness * 0.40);
skirt_chamf_h  = min(lead_in_chamfer * 1.0, eff_engage * 0.35);
ext_chamf      = min(outer_edge_chamfer, wall_thickness * 0.35, eff_floor_h * 0.3);

module neck_fastener_cutout(plate_h) {
    if (fastener_style == "nut_trap") {
        nut_r = (5.65 / 2) / cos(30);
        nut_h = 2.6;
        translate([0, 0, -eps])
            cylinder(h = plate_h + 2 * eps, d = hole_pilot_d, $fn = 36);
        translate([0, 0, plate_h - nut_h])
            cylinder(h = nut_h + 20, r = nut_r, $fn = 6);
    } else {
        ch = (fastener_style == "boss_insert") ? 0.45 : 0.30;
        translate([0, 0, -eps])
            cylinder(h = ch + eps, r1 = hole_pilot_d / 2 + ch + eps, r2 = hole_pilot_d / 2, $fn = 36);
        translate([0, 0, ch - eps])
            cylinder(h = hole_eff_depth - ch + eps, d = hole_pilot_d, $fn = 36);
    }
}

module neck_screw_boss(angle_deg) {
    if (boss_needed_h > eff_floor_h + 0.05) {
        max_boss_clip_r = has_spigot ? (r_spigot_out - 0.3) : (r_skirt_in - 0.3);
        intersection() {
            cylinder(h = boss_needed_h + 1, r = max(max_boss_clip_r, 1.0));
            rotate([0, 0, angle_deg]) {
                can_tie_to_wall = has_spigot && (r_spigot_in > SEAT_BOLT_R - 1.0);
                anchor_r = min(boss_r * 0.6, wall_thickness * 0.45);
                tie_r    = min(r_spigot_in + wall_thickness * 0.5, r_spigot_out - anchor_r - 0.4);

                if (can_tie_to_wall && (tie_r > SEAT_BOLT_R + 0.5)) {
                    hull() {
                        translate([SEAT_BOLT_R, 0, 0])
                            cylinder(h = boss_needed_h, r = boss_r, $fn = 48);
                        translate([tie_r, 0, 0])
                            cylinder(h = boss_needed_h, r = anchor_r, $fn = 24);
                    }
                } else {
                    translate([SEAT_BOLT_R, 0, 0])
                        cylinder(h = boss_needed_h, r = boss_r, $fn = 48);
                }
            }
        }
    }
}

module vertical_collar_ring(r_in, r_out, z0, z1, lead_in_side="none") {
    rotate_extrude(angle = 360, convexity = 4) {
        if (lead_in_side == "outer" && spigot_chamf_w > 0.01 && spigot_chamf_h > 0.01) {
            polygon(points = [
                [r_in, z0],
                [r_out, z0],
                [r_out, z1 - spigot_chamf_h],
                [r_out - spigot_chamf_w, z1],
                [r_in + min(ext_chamf, 0.5), z1],
                [r_in, z1 - min(ext_chamf, 0.5)]
            ]);
        } else if (lead_in_side == "inner" && skirt_chamf_w > 0.01 && skirt_chamf_h > 0.01) {
            polygon(points = [
                [r_in, z0],
                [r_out, z0],
                [r_out, z1 - ext_chamf],
                [r_out - ext_chamf, z1],
                [r_in + skirt_chamf_w, z1],
                [r_in, z1 - skirt_chamf_h]
            ]);
        } else {
            polygon(points = [
                [r_in, z0],
                [r_out, z0],
                [r_out, z1 - ext_chamf],
                [r_out - ext_chamf, z1],
                [r_in, z1]
            ]);
        }
    }
}

module adapter_neck_vertical() {
    difference() {
        union() {
            rotate_extrude(angle = 360, convexity = 4) {
                if (ext_chamf > 0.01) {
                    polygon(points = [
                        [r_chute, 0],
                        [r_flange_out - min(ext_chamf, 0.35), 0],
                        [r_flange_out, min(ext_chamf, 0.35)],
                        [r_flange_out, eff_floor_h],
                        [r_chute, eff_floor_h]
                    ]);
                } else {
                    polygon(points = [
                        [r_chute, 0],
                        [r_flange_out, 0],
                        [r_flange_out, eff_floor_h],
                        [r_chute, eff_floor_h]
                    ]);
                }
            }

            if (has_skirt) {
                vertical_collar_ring(r_skirt_in, r_skirt_out, eff_floor_h - eps, z_neck_top, "inner");
            }
            if (has_spigot) {
                vertical_collar_ring(r_spigot_in, r_spigot_out, eff_floor_h - eps, z_neck_top, "outer");
            }
            if (fastener_style != "solid_plate" && fastener_style != "nut_trap") {
                for (a = NECK_HOLE_ANGLES) {
                    neck_screw_boss(a);
                }
            }
        }

        translate([0, 0, -eps])
            cylinder(h = eff_floor_h + boss_needed_h + 2 * eps, r = r_chute);

        for (a = NECK_HOLE_ANGLES) {
            rotate([0, 0, a])
                translate([SEAT_BOLT_R, 0, 0])
                    neck_fastener_cutout(eff_floor_h);
        }
    }
}

module adapter_neck_tilted() {
    z_base_min = max(eff_floor_h, boss_needed_h);
    z_pivot    = z_base_min + r_flange_out * sin(eff_tilt) + 1.0;

    difference() {
        union() {
            intersection() {
                hull() {
                    cylinder(h = 1.0, r = r_flange_out);
                    translate([0, 0, z_pivot])
                        rotate([0, eff_tilt, 0])
                            cylinder(h = 1.0, r = r_flange_out);
                }
                translate([-200, -200, 0]) cube([400, 400, 400]);
            }

            translate([0, 0, z_pivot])
                rotate([0, eff_tilt, 0]) {
                    if (has_skirt) {
                        vertical_collar_ring(r_skirt_in, r_skirt_out, -eps, eff_engage, "inner");
                    }
                    if (has_spigot) {
                        vertical_collar_ring(r_spigot_in, r_spigot_out, -eps, eff_engage, "outer");
                    }
                }
        }

        hull() {
            translate([0, 0, -eps])
                cylinder(h = 0.5, r = r_chute);
            translate([0, 0, z_pivot])
                rotate([0, eff_tilt, 0])
                    cylinder(h = 0.5, r = r_collar_in);
        }
        translate([0, 0, z_pivot])
            rotate([0, eff_tilt, 0])
                translate([0, 0, -eps])
                    cylinder(h = eff_engage + 10, r = r_collar_in);

        for (a = NECK_HOLE_ANGLES) {
            rotate([0, 0, a])
                translate([SEAT_BOLT_R, 0, 0])
                    neck_fastener_cutout(z_base_min);
        }
    }
}

if (eff_tilt <= 0.01) {
    adapter_neck_vertical();
} else {
    adapter_neck_tilted();
}
