// =============================================================================
// AriaKeyboard — Ultra-Slim Open-Top FDM Tray Enclosure (6.80 mm assembled)
// =============================================================================
// Exact PCB coordinates extracted from:
//   hardware/ProPrj_触摸数字小键盘_2026-12-06.epro2
//
// Features:
// - Open-top flush tray (no overhanging plastic bezel covering PCB artwork/touch)
// - Outer dimensions: 74.10 x 104.10 x 6.60 mm (6.80 mm assembled with 1.6 mm PCB)
// - Desktop FDM tolerances (+0.25 mm/side PCB clearance, Ø2.75 mm M3 self-tap)
// - 4x M3x6 screws inserted from PCB top (4.40 mm protrusion below PCB)
// - Tape-free 3-axis compliant retention for Taobao 304050 LiPo (3.0 x 40 x 50 mm):
//   * 4 rounded lateral cantilever spring fingers (39.1 mm rest -> ~41.8 mm flex)
//   * 2 top-shoulder spring arms (50.75 mm rest -> ~54.8 mm flex) + 16 mm wire gap
//   * 1 support-free doubly-clamped floor flexure bridge (3.05 mm rest -> 3.45 mm flex)
// - Right-edge support-free USB-C & MSK12C02 slide switch cutouts
// - Bottom EN1 (RESET) & IO1 (BOOT) pinhole access
// - Assumes U4 (ZX-XH2.54-4PWT debug socket on left edge) is not populated.
// =============================================================================

$fn = 64;

// PCB geometry (mm)
pcb_w = 70.00;
pcb_h = 100.00;
pcb_r = 5.00;
pcb_t = 1.60;

// Exact M3 mounting hole coordinates (mm, origin = PCB bottom-left)
hole_tl = [2.540,  96.063];
hole_tr = [66.548, 96.571];
hole_bl = [3.399,  3.353];
hole_br = [66.167, 3.480];

// Bottom tactile switch coordinates (mm)
en1_pos = [29.337, 89.967]; // RESET
io1_pos = [29.337, 84.887]; // BOOT

// FDM tolerances & enclosure dimensions (mm)
pcb_clearance  = 0.25;  // per side
wall_t         = 1.80;  // 4 perimeters with 0.4 mm nozzle
floor_t        = 1.40;
cavity_h       = 3.80;
pcb_seat_z     = floor_t + cavity_h;          // 5.20 mm
rim_top_z      = pcb_seat_z + pcb_t - 0.20;   // 6.60 mm (0.20 mm below PCB top)

// Screw boss parameters (M3x6 self-tapping into PLA/PETG, tighter grip)
screw_pilot_d  = 2.55;
screw_leadin_d = 2.95;
screw_bot_z    = 0.60;
boss_r         = 3.10;
pinhole_d      = 3.20;

// Tape-free 304050 battery bay & compliant springs (detached from floor via relief moats)
rail_xl_in    = 13.00;
rail_xr_in    = 57.00;
rail_w        = 1.60;
rail_y0       = 8.00;
rail_y1       = 59.00;
bat_y0        = 3.60;
spring_top_z  = 4.40;
spring_t      = 0.85;
spring_tip_r  = 0.65;

// Z-axis floor flexure bridge
zflex_x0      = 32.00;
zflex_x1      = 38.00;
zflex_slot_w  = 1.20;
zflex_y0      = 19.00;
zflex_y1      = 41.00;
zflex_rec_z   = 0.40;
zflex_beam_z  = 1.00;
zflex_pad_z   = 2.15;

module rrect(x0, y0, x1, y1, r) {
    translate([x0 + r, y0 + r])
        offset(r = r)
            square([x1 - x0 - 2*r, y1 - y0 - 2*r]);
}

module spring_arm_2d(p0, p1, t, tip_r) {
    hull() {
        translate(p0) circle(d = t);
        translate(p1) circle(d = t);
    }
    translate(p1) circle(r = tip_r);
}

module outer_body() {
    x0 = -pcb_clearance - wall_t;
    y0 = -pcb_clearance - wall_t;
    x1 = pcb_w + pcb_clearance + wall_t;
    y1 = pcb_h + pcb_clearance + wall_t;
    r  = pcb_r + pcb_clearance + wall_t;

    hull() {
        linear_extrude(0.01) offset(delta = -0.80) rrect(x0, y0, x1, y1, r);
        translate([0, 0, 0.80]) linear_extrude(0.01) rrect(x0, y0, x1, y1, r);
    }
    translate([0, 0, 0.80])
        linear_extrude(rim_top_z - 1.20)
            rrect(x0, y0, x1, y1, r);
    hull() {
        translate([0, 0, rim_top_z - 0.40]) linear_extrude(0.01) rrect(x0, y0, x1, y1, r);
        translate([0, 0, rim_top_z - 0.01]) linear_extrude(0.01) offset(delta = -0.40) rrect(x0, y0, x1, y1, r);
    }
}

module rails_2d() {
    rrect(rail_xl_in - rail_w, rail_y0, rail_xl_in, rail_y1, 0.6);
    rrect(rail_xr_in, rail_y0, rail_xr_in + rail_w, rail_y1, 0.6);
    rrect(18.0, 1.2, 52.0, bat_y0, 0.6);
}

module springs_2d() {
    spring_arm_2d([rail_xl_in - 0.5, 11.5], [14.80, 24.5], spring_t, spring_tip_r);
    spring_arm_2d([rail_xl_in - 0.5, 48.5], [14.80, 35.5], spring_t, spring_tip_r);
    spring_arm_2d([rail_xr_in + 0.5, 11.5], [55.20, 24.5], spring_t, spring_tip_r);
    spring_arm_2d([rail_xr_in + 0.5, 48.5], [55.20, 35.5], spring_t, spring_tip_r);
    spring_arm_2d([rail_xl_in - 0.5, 58.0], [26.20, 55.0], spring_t, spring_tip_r);
    spring_arm_2d([rail_xr_in + 0.5, 58.0], [43.80, 55.0], spring_t, spring_tip_r);
}

module spring_moats_2d() {
    difference() {
        intersection() {
            translate([rail_xl_in, 0]) square([rail_xr_in - rail_xl_in, 62.0]);
            offset(r = 0.95) union() {
                hull() { spring_arm_2d([rail_xl_in - 0.5, 11.5], [14.80, 24.5], spring_t, spring_tip_r); spring_arm_2d([rail_xl_in - 0.5, 11.5], [13.60, 24.5], spring_t, spring_tip_r); }
                hull() { spring_arm_2d([rail_xl_in - 0.5, 48.5], [14.80, 35.5], spring_t, spring_tip_r); spring_arm_2d([rail_xl_in - 0.5, 48.5], [13.60, 35.5], spring_t, spring_tip_r); }
                hull() { spring_arm_2d([rail_xr_in + 0.5, 11.5], [55.20, 24.5], spring_t, spring_tip_r); spring_arm_2d([rail_xr_in + 0.5, 11.5], [56.40, 24.5], spring_t, spring_tip_r); }
                hull() { spring_arm_2d([rail_xr_in + 0.5, 48.5], [55.20, 35.5], spring_t, spring_tip_r); spring_arm_2d([rail_xr_in + 0.5, 48.5], [56.40, 35.5], spring_t, spring_tip_r); }
                hull() { spring_arm_2d([rail_xl_in - 0.5, 58.0], [26.20, 55.0], spring_t, spring_tip_r); spring_arm_2d([rail_xl_in - 0.5, 58.0], [26.20, 58.2], spring_t, spring_tip_r); }
                hull() { spring_arm_2d([rail_xr_in + 0.5, 58.0], [43.80, 55.0], spring_t, spring_tip_r); spring_arm_2d([rail_xr_in + 0.5, 58.0], [43.80, 58.2], spring_t, spring_tip_r); }
            }
        }
        springs_2d();
        rails_2d();
    }
}

module internal_supports() {
    // Component-free perimeter PCB support ledges & twin PCB support rails
    linear_extrude(pcb_seat_z) {
        translate([-1, -1])              square([pcb_w + 2, 2.40]);
        translate([-1, -1])              square([2.40, 61.50]);
        translate([-1, 75.50])           square([2.20, pcb_h - 74.50]);
        translate([pcb_w - 1.40, -1])    square([2.40, 74.50]);
        rails_2d();
    }

    // Compliant X & Y battery retention spring fingers (z = 0.00 .. 4.40 mm, free from floor!)
    linear_extrude(spring_top_z)
        springs_2d();

    // Central Z-axis flexure cushion pad (rises to z = 2.15 mm)
    translate([0, 0, zflex_beam_z - 0.01])
        linear_extrude(zflex_pad_z - zflex_beam_z + 0.01)
            rrect(zflex_x0, 27.0, zflex_x1, 33.0, 1.5);

    // 4 Corner M3 bosses with upper-Z reliefs for U9 ESP32 antenna, D4 TVS, and USB2
    difference() {
        linear_extrude(pcb_seat_z) {
            translate(hole_bl) circle(r = boss_r);
            translate(hole_br) circle(r = boss_r);
            translate(hole_tl) circle(r = boss_r);
            translate(hole_tr) circle(r = boss_r);
        }
        translate([2.80, 76.00, 4.00]) cube([21.20, 19.10, 2.00]);
        translate([61.00, 95.30, 3.80]) cube([3.95, 3.30, 2.00]);
        translate([62.80, 84.00, floor_t]) cube([12.00, 10.30, 4.50]);
    }
}

module aria_ultraslim_case() {
    difference() {
        outer_body();

        // Open-top PCB pocket (z >= pcb_seat_z) — zero top bezel
        translate([0, 0, pcb_seat_z])
            linear_extrude(pcb_t + 2.0)
                rrect(-pcb_clearance, -pcb_clearance, pcb_w + pcb_clearance, pcb_h + pcb_clearance, pcb_r + pcb_clearance);

        // Main cavity (floor_t .. pcb_seat_z) minus ledges, rails, springs, and bosses
        difference() {
            translate([0, 0, floor_t])
                linear_extrude(cavity_h + 0.01)
                    rrect(-pcb_clearance, -pcb_clearance, pcb_w + pcb_clearance, pcb_h + pcb_clearance, pcb_r + pcb_clearance);
            internal_supports();
        }

        // Through-floor relief moats so all 6 X/Y spring fingers detach cleanly from floor
        translate([0, 0, -0.05])
            linear_extrude(floor_t + 0.1)
                spring_moats_2d();

        // Z-axis floor flexure bridge cuts (0.4 mm bottom recess + 1.2 mm side slots + beam thinning)
        translate([zflex_x0 - zflex_slot_w, zflex_y0, -0.05])
            cube([(zflex_x1 - zflex_x0) + 2*zflex_slot_w, zflex_y1 - zflex_y0, zflex_rec_z + 0.05]);
        translate([zflex_x0 - zflex_slot_w, zflex_y0, -0.05])
            cube([zflex_slot_w, zflex_y1 - zflex_y0, floor_t + 0.1]);
        translate([zflex_x1, zflex_y0, -0.05])
            cube([zflex_slot_w, zflex_y1 - zflex_y0, floor_t + 0.1]);
        difference() {
            translate([zflex_x0, zflex_y0, zflex_beam_z])
                cube([zflex_x1 - zflex_x0, zflex_y1 - zflex_y0, floor_t - zflex_beam_z + 0.05]);
            translate([0, 0, zflex_beam_z - 0.05])
                linear_extrude(floor_t)
                    rrect(zflex_x0, 27.0, zflex_x1, 33.0, 1.5);
        }

        // 4 M3 self-tapping blind pilot holes + top lead-in chamfer
        for (h = [hole_tl, hole_tr, hole_bl, hole_br]) {
            translate([h[0], h[1], screw_bot_z])
                cylinder(d = screw_pilot_d, h = pcb_seat_z - screw_bot_z + 0.1);
            translate([h[0], h[1], pcb_seat_z - 0.40])
                cylinder(d1 = screw_pilot_d, d2 = screw_leadin_d, h = 0.45);
        }

        // EN1 (RESET) & IO1 (BOOT) bottom access pinholes with 0.5 mm chamfer
        for (p = [en1_pos, io1_pos]) {
            translate([p[0], p[1], -0.1])
                cylinder(d = pinhole_d, h = floor_t + 0.2);
            translate([p[0], p[1], -0.01])
                cylinder(d1 = pinhole_d + 1.0, d2 = pinhole_d, h = 0.52);
        }

        // Right-edge USB-C cutout
        translate([pcb_w, 83.40, floor_t])
            cube([6.0, 11.60, rim_top_z]);
        translate([pcb_w + pcb_clearance, 83.40, -0.1])
            cube([6.0, 11.60, floor_t + 0.2]);

        // Right-edge SW2 MSK12C02 slide switch finger access slot
        translate([pcb_w - 0.25, 74.80, 3.00])
            cube([6.25, 8.80, rim_top_z]);
    }
}

aria_ultraslim_case();
