
//
// SVG Pocket Enclosure with Sliding Locking Lid
//
// SVG coordinate assumptions:
//   X: 0 to pocket_length
//   Y: 0 to lid_width
//   Negative X: lid opening
//   Z: extrusion / pocket depth
//
// Export body and lid separately by changing PART.
//

// ==========================================
// 1. USER PARAMETERS
// ==========================================

SVG_FILE = "swept.svg";
SVG_DPI = 96;
SVG_LAYER = "swept_area";

// Choose: "body", "lid", or "assembly"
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

// Rendering resolution
$fn = 64;


// ==========================================
// 2. SVG POCKET PROFILE
// ==========================================

module pocket_profile() {
    offset(delta=pocket_outset) import(SVG_FILE, dpi=SVG_DPI, layer=SVG_LAYER, center = false);
}


// ==========================================
// 3. OUTER ENCLOSURE PROFILE
// ==========================================

module outer_profile() {
    offset(delta = (wall_thickness))
        pocket_profile();
}


// ==========================================
// 4. POCKET CUTOUT
// ==========================================
//
// Extends the pocket profile beyond X=0.
// This removes the negative-X end wall and
// creates an opening for the sliding lid.
//

module pocket_cutout() {
    union() {
        pocket_profile();

        // Extend pocket through the negative-X end
        translate([
            - wall_thickness * 2,
            lid_offset-lid_width*50
        ])
            square([
                wall_thickness * 2,
                lid_width*100
            ]);
    }
}


// ==========================================
// 5. ENCLOSURE BODY
// ==========================================

module enclosure_body() {

    difference() {

        // Outer solid
        linear_extrude(height = pocket_depth+bottom_thickness+top_thickness)
            outer_profile();

        // Internal pocket
        translate([0, 0, bottom_thickness])
            linear_extrude(height = pocket_depth)
                pocket_cutout();

    }
}


// ==========================================
// 6. LID
// ==========================================
//
// The lid is a vertical plate in the YZ plane.
// Two horizontal tabs extend along positive X.
//
// The tabs slide into the grooves in the body.
//

module sliding_lid() {

    union() {

        // Main lid plate
        translate([
            -lid_thickness,
            -wall_thickness - pocket_outset - lid_clearance + lid_offset,
            bottom_thickness
        ])
            cube([
                lid_thickness,
                lid_width
                    + 2 * (wall_thickness+pocket_outset)
                    + 2 * lid_clearance,
                pocket_depth
            ]);
    }
}


// ==========================================
// 7. ASSEMBLY
// ==========================================

module assembly() {

    enclosure_body();

    // Lid shown in its closed position
    sliding_lid();
}


// ==========================================
// 8. OUTPUT
// ==========================================

if (PART == "body") {
    enclosure_body();
}
else if (PART == "lid") {
    sliding_lid();
}
else {
    assembly();
}
