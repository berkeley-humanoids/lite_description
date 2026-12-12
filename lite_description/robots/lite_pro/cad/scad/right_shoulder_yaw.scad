% scale(1000) import("right_shoulder_yaw.stl");

// Upper arm. One capsule from the shoulder outline to the elbow.

translate([235.81, 0, 360.00]) rotate([0, 90, -180])
    cylinder(r=35, h=208.37, center=true);
