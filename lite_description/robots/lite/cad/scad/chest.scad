% scale(1000) import("chest.stl");

// Torso. Four capsules across the torso, from the waist to the shoulders. They
// cover the front and the back of the chest shell. Each capsule ends 82 mm from
// the midline. An upper arm that hangs straight down is 85 mm from the midline,
// thus it does not touch the torso. The neck has no capsule. The head is two
// joints from the chest, so a neck capsule would always touch the head collider.

translate([0, 29.82, 127.83]) rotate([0, 90, 0])
    cylinder(r=67.94, h=28.12, center=true);
translate([0, 28.51, 239.01]) rotate([0, 90, 0])
    cylinder(r=74.87, h=14.26, center=true);
translate([0, 9.32, 302.34]) rotate([0, 90, 0])
    cylinder(r=69.94, h=24.11, center=true);
translate([0, -7.82, 348.70]) rotate([0, 90, 0])
    cylinder(r=48.24, h=67.52, center=true);
