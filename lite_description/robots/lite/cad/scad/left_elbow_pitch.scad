% scale(1000) import("left_elbow_pitch.stl");

// Forearm. One capsule from the elbow to the wrist. It also covers the wrist-yaw
// and wrist-roll links.

translate([-419.82, 0, 360.00]) rotate([0, 90, 180])
    cylinder(r=32, h=159.64, center=true);
