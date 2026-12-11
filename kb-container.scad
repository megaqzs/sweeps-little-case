
//
// SVG Pocket Enclosure with Sliding, Detented Lid
//
// SVG coordinate assumptions:
//   X: 0 to pocket_length
//   Y: lid_offset to lid_offset + lid_width across the open end
//   Negative X: lid opening
//   Z: extrusion / pocket depth
//
// The lid closes the -X end. A tongue on its top and bottom edges
// runs in a groove cut into the top and bottom plates, so the lid can
// only slide along Y: forces along X (in or out) are taken by the
// groove walls. A sprung arm at each lower corner of the lid carries a
// bump that clicks into a notch in the body, holding the lid shut
// until it is pushed sideways.
//
// Export body and lid separately by changing PART.
//

// ==========================================
// 1. USER PARAMETERS
// ==========================================

SVG_FILE = "swept.svg";
SVG_DPI = 96;
SVG_LAYER = "swept_area";

// Choose: "body", "lid" (laid flat, ready to print), "assembly",
// or "section" (assembly cut through a detent, to check the fit)
PART = "assembly";

// SVG dimensions (mm)
pocket_length = 100;
pocket_outset = 0.6;

// Enclosure dimensions
pocket_depth = 40.5 ;
wall_thickness = 2.5;
bottom_thickness = 2.5;
top_thickness = 2.5;

// Lid dimensions
lid_thickness = 2.5;
lid_clearance = 0.25;
lid_width  = 80.602;
lid_offset = 14.29375;

// Rail: a tongue on the inner half of the lid's top and bottom edges
// slides in a groove in the top and bottom plates (lid moves along Y only)
rail_width = 1.25;   // tongue thickness in X
rail_depth = 1.5;    // how far the tongue reaches into each plate

// Detents: a sprung arm at each lower corner of the lid, with a bump
// that drops into a notch in the body's bottom lip when closed
detent_depth      = 0.5;  // how far the bump drops into its notch (= spring travel)
detent_radius     = 1.5;  // bump radius: larger gives a gentler click
detent_inset      = 3;    // bump centre distance from the end of the lid
detent_arm_length = 18;   // bump to root of the arm: longer is softer
detent_arm_height = 1.0;  // arm height above the tongue: taller is stiffer
detent_slot       = 1.0;  // gap above the arm that lets it flex

// Rendering resolution
$fn = 64;


// ==========================================
// 2. DERIVED GEOMETRY
// ==========================================

c   = lid_clearance;
eps = 0.01;
big = 10 * (pocket_length + lid_offset + lid_width + 100);  // "through everything"

end_wall = pocket_outset + wall_thickness;   // material outside the SVG edge
end_x    = -end_wall;                        // outer face of the open end
total_h  = bottom_thickness + pocket_depth + top_thickness;

slot_z0 = bottom_thickness;                  // floor of the lid slot
slot_z1 = bottom_thickness + pocket_depth;   // ceiling of the lid slot

// Lid footprint: ends flush with the outside of the side walls
lid_y0    = lid_offset - end_wall;
lid_y1    = lid_offset + lid_width + end_wall;
lid_x0    = -lid_thickness;                  // outer face (inner face is X = 0)
tongue_x0 = -rail_width;                     // tongue occupies X = tongue_x0 .. 0

// Detents
lid_bottom  = slot_z0 + c;                   // underside of the lid's outer half
bump_h      = detent_depth + 2 * c;          // lid floats +/- c in Z, so add that back
bump_cz     = lid_bottom - bump_h + detent_radius;
detent_ys   = [lid_y0 + detent_inset, lid_y1 - detent_inset];
arm_top     = lid_bottom + detent_arm_height;
notch_clear = 0.1;

assert(rail_width < lid_thickness,
       "rail_width must be smaller than lid_thickness");
assert(rail_depth <= min(bottom_thickness, top_thickness) - 0.6,
       "rail_depth leaves less than 0.6 mm of plate behind the groove");
assert(end_wall - rail_width - c >= 0.8,
       "outer rail lip is under 0.8 mm: reduce rail_width or thicken the wall");
assert(bump_h <= rail_depth,
       "detent bump is taller than the tongue: reduce detent_depth or raise rail_depth");
assert(detent_radius >= bump_h,
       "detent_radius must be at least detent_depth + 2 * lid_clearance");
assert(sqrt(pow(detent_radius, 2) - pow(detent_radius - bump_h, 2)) < detent_inset,
       "detent bump overhangs the end of the lid: raise detent_inset");
assert(detent_slot >= detent_depth + 0.3,
       "detent_slot must be bigger than detent_depth so the arm can flex");
assert(2 * (detent_inset + detent_arm_length) < lid_y1 - lid_y0 - 10,
       "detent arms are too long for this lid");


// ==========================================
// 3. SVG POCKET PROFILE
// ==========================================

module pocket_profile() {
    offset(delta=pocket_outset) import(SVG_FILE, dpi=SVG_DPI, layer=SVG_LAYER, center = false);
}


// ==========================================
// 4. OUTER ENCLOSURE PROFILE
// ==========================================

module outer_profile() {
    offset(delta = (wall_thickness))
        pocket_profile();
}


// ==========================================
// 5. POCKET CUTOUT
// ==========================================
//
// Extends the pocket profile beyond X=0. This removes the negative-X
// end wall between the top and bottom plates, making the slot the lid
// sits in. The slot runs the full width in Y so the lid can slide out
// of either side, and stops at X = lid_clearance so the lid's inner
// face clears the ends of the side walls.
//

module pocket_cutout() {
    union() {
        pocket_profile();

        translate([end_x - 1, -big / 2])
            square([c - (end_x - 1), big]);
    }
}


// ==========================================
// 6. RAIL GROOVES AND DETENT NOTCHES
// ==========================================

// Grooves in the bottom and top plates, running the full width in Y
module rail_grooves() {
    translate([tongue_x0 - c, -big / 2, slot_z0 - rail_depth])
        cube([rail_width + 2 * c, big, rail_depth + eps]);

    translate([tongue_x0 - c, -big / 2, slot_z1 - eps])
        cube([rail_width + 2 * c, big, rail_depth + eps]);
}

// Round notches in the bottom lip where the lid's bumps rest when closed
module detent_notches() {
    for (y = detent_ys)
        translate([end_x - 1, y, bump_cz])
            rotate([0, 90, 0])
                cylinder(r = detent_radius + notch_clear, h = tongue_x0 - end_x + 1);
}


// ==========================================
// 7. ENCLOSURE BODY
// ==========================================

module enclosure_body() {

    difference() {

        // Outer solid
        linear_extrude(height = total_h)
            outer_profile();

        // Internal pocket and lid slot
        translate([0, 0, bottom_thickness])
            linear_extrude(height = pocket_depth)
                pocket_cutout();

        rail_grooves();
        detent_notches();
    }
}


// ==========================================
// 8. LID
// ==========================================
//
// A vertical plate in the YZ plane. Its inner half (X = -rail_width..0)
// is taller than its outer half: the extra height top and bottom forms
// the tongues that run in the grooves.
//
// Near each lower corner a slot frees a cantilever arm along the bottom
// edge. The arm carries a bump under the lid's outer half that rides on
// the body's bottom lip and drops into a notch when the lid is closed.
//
// The lid is drawn in 2D as (2D x, 2D y) = (Y, Z) and extruded along X.
//

module yz_slab(x_from, x_to) {
    translate([x_from, 0, 0])
        rotate([90, 0, 90])
            linear_extrude(height = x_to - x_from)
                children();
}

// Slot that frees one detent arm; dir = +1 at the -Y end, -1 at the +Y end
module flex_slot_2d(y_end, dir) {
    zc = arm_top + detent_slot / 2;
    hull() {
        translate([y_end - dir, zc])
            square([eps, detent_slot], center = true);
        translate([y_end + dir * (detent_inset + detent_arm_length), zc])
            circle(d = detent_slot);
    }
}

module flex_slots_2d() {
    flex_slot_2d(lid_y0,  1);
    flex_slot_2d(lid_y1, -1);
}

module detent_bumps_2d() {
    for (y = detent_ys)
        intersection() {
            translate([y, bump_cz])
                circle(r = detent_radius);
            translate([y - detent_radius, lid_bottom - bump_h - 1])
                square([2 * detent_radius, bump_h + 1 + eps]);
        }
}

// Outer half: full width, clears the slot floor and ceiling by c
module lid_outer_2d() {
    difference() {
        union() {
            translate([lid_y0, slot_z0 + c])
                square([lid_y1 - lid_y0, pocket_depth - 2 * c]);
            detent_bumps_2d();
        }
        flex_slots_2d();
    }
}

// Inner half: reaches into the grooves top and bottom (the tongues)
module lid_inner_2d() {
    difference() {
        translate([lid_y0, slot_z0 - rail_depth + c])
            square([lid_y1 - lid_y0, pocket_depth + 2 * rail_depth - 2 * c]);
        flex_slots_2d();
    }
}

module sliding_lid() {
    union() {
        yz_slab(lid_x0, tongue_x0 + eps) lid_outer_2d();
        yz_slab(tongue_x0, 0)            lid_inner_2d();
    }
}

// Laid flat with the inner face on the bed: the tongues print on the
// bed and the bumps and arms are in-plane, so nothing overhangs
module lid_print() {
    translate([-(slot_z0 - rail_depth + c), -lid_y0, 0])
        rotate([0, 90, 0])
            sliding_lid();
}


// ==========================================
// 9. ASSEMBLY
// ==========================================

module assembly() {

    color("Gainsboro") enclosure_body();

    // Lid shown in its closed position
    color("DarkOrange") sliding_lid();
}

module keep_y_from(y) {
    translate([-big / 2, y, -big / 2])
        cube(big);
}

// Cut through the first detent: shows both tongues, the arm and the bump
module section_view() {
    color("Gainsboro")
        intersection() { enclosure_body(); keep_y_from(detent_ys[0]); }
    color("DarkOrange")
        intersection() { sliding_lid(); keep_y_from(detent_ys[0]); }
}


// ==========================================
// 10. OUTPUT
// ==========================================

if (PART == "body") {
    enclosure_body();
}
else if (PART == "lid") {
    lid_print();
}
else if (PART == "section") {
    section_view();
}
else {
    assembly();
}
