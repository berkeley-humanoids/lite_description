# Frames

The CAD export makes each link frame the mate connector of the joint that moves the link. In SolidCraft, the mate connector is the connector of the joint. Thus the link frames of an export point in different directions. For `lite` and `lite_pro`, the `urdf` stage checks each mate connector against the rules below. Then it turns each link frame parallel to the root frame in the A pose.

![Mate connectors in the A pose and in the T pose of the export, and link frames after the conversion](images/frames_overview.png)

## Link frames

- The origin of each link frame is on its joint axis, at the mate connector.
- In the A pose, each link frame is parallel to the root frame: x forward, y left and z up.
- Joint zero is the T pose of the export. Thus the joint angles, limits and directions are the same as in the CAD and on the hardware.
- Each joint axis is a unit vector in its link frame. Most axes are on x, y or z. A tilted axis keeps its tilt, for example the hip roll at 20 deg.
- A link from a `frame_*` mate connector, for example `left_hand_mount`, keeps its CAD orientation.

## A pose

The A pose is the reference pose. The arms hang at the sides, with the palms toward the thighs. The angles from the T pose are:

| Joint | Left | Right |
|---|---|---|
| `shoulder_roll` | -89.72 deg | +89.72 deg |
| `shoulder_yaw` | -10.00 deg | +10.00 deg |
| Each other joint | 0 | 0 |

The `urdf` stage solves the shoulder angles to put the shoulder yaw axis on +z and the elbow axis on +y. Thus each arm axis from the shoulder yaw to the wrist is on x, y or z, as in the legs.

## Mate connectors in the CAD

Export the CAD in the T pose, with each mate at 0. In the A pose, the mate connector of each joint must follow these rules:

1. z is on the joint axis. z points in the direction that makes its largest world component positive. If two components are equal, x wins, then y.
2. x points as near to forward (+x) as z allows.
3. If z is nearest to x, as on a roll joint, y points along the limb toward its end, as near as z allows. This rule replaces rule 2. The limb is the chain of joints without branches, rounded to a world axis: down for the legs and the arms, and up for the neck.
4. On the shoulder pitch, x points along the shoulder roll axis, in its positive direction. This rule replaces rules 2 and 3.

The rules use world directions, not joint names. For example, `wrist_pitch` turns about x in the A pose, so rule 3 applies to it.

A mate connector is fixed in its link. Thus in the T pose, each arm mate connector turns with the arm. The middle panel of the first image shows the mate connectors as they are in the CAD.

![The mate connector of each pelvis, torso, head and arm link in the A pose](images/frames_torso_arms.png)

![The mate connector of each leg link in the A pose](images/frames_legs.png)

The conversion leaves out the placeholder hand of the CAD. Thus the `urdf` stage does not check its finger mate connectors.

## Check

The `urdf` stage checks each joint whose axis is the z axis of its link frame. In a new export, this is each joint. If a mate connector is more than 0.5 deg from the rules, the stage stops and shows the change to make in the CAD:

```
2 mate connectors of lite do not follow docs/frames.md. Fix them in the CAD, then export again:
  left_shoulder_pitch: turn the mate connector +30.0 deg about its z axis.
  neck_pitch: reverse the z axis of the mate connector. This also reverses the joint.
```

Each turn is right-handed about the z axis of the mate connector. If you reverse a z axis, check the direction of that joint on the hardware.

## Conversion

The `urdf` stage calculates the pose of each link in the A pose. Then it turns each link frame about its origin, parallel to the root frame. It writes the joint origins, joint axes, visuals, collisions and inertias in the new frames, so the model does not move. The export has 6 significant digits, so the stage sets each axis component below 1e-4 to 0. If the link frames are already parallel, the stage changes nothing. Thus you can run the stage again.

The inputs are in `robots/<variant>/cad/frames.json`. A variant without this file keeps the link frames of its export.

- `reference_pose`: the start angles of the A pose in degrees, from the T pose. A joint that is not in the list is at 0.
- `reference_axes`: the world direction of some joint axes in the A pose. The stage changes the `reference_pose` angles until these axes are exactly on these directions.
- `x_along_next`: the regular expressions of the joints of rule 4.

The code is in `lite_description/workflow/frames.py`.

## Render the images

After a change to the CAD, run this command to render the images again:

```bash
MUJOCO_GL=egl uv run --group docs python -m lite_description.workflow.render_frames
```
