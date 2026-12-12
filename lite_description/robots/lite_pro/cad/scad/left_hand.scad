% scale(1000) import("left_hand.stl");

// Hand. Three capsules.

// The palm and the straight fingers: two capsules side by side.
translate([-618.30, -17.28, 362.08]) rotate([0, 89.48, 3.19])
    cylinder(r=17.58, h=127.82, center=true);
translate([-619.38, 11.20, 361.35]) rotate([0, 89.48, 3.19])
    cylinder(r=17.58, h=128.82, center=true);

// The thumb: one thin capsule.
translate([-611.50, 56.51, 360.09]) rotate([0, 90.34, -45.04])
    cylinder(r=5, h=64.96, center=true);
