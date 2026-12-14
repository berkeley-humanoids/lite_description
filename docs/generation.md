# Generation

A generator makes the URDF, the MJCF, the xacro and the meshes of each variant from the Onshape CAD. Each variant is an assembly and a configuration of the Onshape document `e9ee61a2e2678af2088d9f31`. `cad/config.json` sets them. The CAD has no assembly with the 3-DoF waist of `lite_pro`. Thus `lite_pro` is the `lite` export with two more joints, `waist_roll` and `waist_pitch`. Their axes cross 80 mm above `waist_yaw`, 160 mm above the hip center. The links between the three waist joints have no parts. The `cad/config.json` of `lite_pro` still names the old Pro assembly, thus an Onshape export of `lite_pro` gives the old model.

## Run the generator

Run the generator from a checkout. The installed package does not have the `cad/` inputs.

```bash
uv sync --extra cad
uv run lite-description-generate lite_dummy                    # All stages
uv run lite-description-generate lite_dummy --only mjcf,xacro  # After an edit of physics.json or ros2_control.json
uv run lite-description-generate lite_dummy --force            # Export from Onshape again
```

| Stage | Reads | Writes |
|---|---|---|
| `onshape` | `cad/config.json`, `cad/scad/` | `urdf/<variant>.urdf`, `meshes/visual/` |
| `urdf` | `urdf/<variant>.urdf`, `cad/joint_properties.json` | `urdf/<variant>.urdf`, in place |
| `mjcf` | `urdf/<variant>.urdf`, `cad/joint_properties.json`, `cad/physics.json` | `mjcf/<variant>.xml` |
| `xacro` | `urdf/<variant>.urdf`, `cad/ros2_control.json` | `xacro/<variant>.*.xacro` |

A hand has its own stages: `fetch`, `urdf`, `mjcf` and `xacro`. The stages run when you first load the hand, not with `lite-description-generate`. See [Hands](hands.md#add-a-hand).

The `onshape` stage costs about 1000 Onshape API requests. Thus it runs only if the URDF is missing, with `--force`, or with `--only onshape`.

The `onshape` stage needs OpenSCAD to make the colliders. Install it with `sudo apt install openscad`. Without OpenSCAD, the export continues with mesh colliders.

The optional sole hull has its own command. The command reads the shoe mesh from the MJCF and writes `meshes/collision/`:

```bash
uv run lite-description-foot-hull lite_biped
```

## Inputs

The inputs of each variant are in `robots/<variant>/cad/`:

- `config.json`: the Onshape document and the export options.
- `joint_properties.json`: the armature, friction loss, effort limit and velocity limit of each joint. The velocity limit is the no-load speed of the joint's motor, from the tables in `lite_description/actuators/`.
- `physics.json`: the MuJoCo `<option>`, and the opt-in free joint, base IMU, foot contact model and contact excludes.
- `ros2_control.json`: the hardware map. A variant without this file gets a model-only xacro.
- `scad/`: the collider sources.

## Edit colliders

1. Export the Onshape assets to `cad/assets/`:

   ```bash
   uv run lite-description-onshape-to-urdf lite_dummy --keep-assets
   ```

2. Edit a shape. The editor writes `chest.scad` in `cad/assets/`:

   ```bash
   cd lite_description/robots/lite_dummy/cad/assets/
   uv run onshape-to-robot-edit-shape ./chest.stl
   ```

3. Copy the scad file to `cad/scad/`. Git ignores `cad/assets/`, and the next export overwrites it:

   ```bash
   cp chest.scad ../scad/
   ```

4. Make the URDF again from the saved export, without the Onshape API. This command also deletes `cad/assets/`:

   ```bash
   uv run lite-description-onshape-to-urdf lite_dummy --convert
   ```

5. Run the other stages:

   ```bash
   uv run lite-description-generate lite_dummy
   ```

6. [Render the images](#render-the-images) again.

## Render the images

After a change to the meshes or the colliders, render the images of the README again:

```bash
MUJOCO_GL=egl uv run --group docs python -m lite_description.workflow.render_images
```

## Run the tests

```bash
uv run --group test pytest
```

The tests check these properties of each variant, and of each variant that takes a hand with each hand:

- the left/right symmetry
- the URDF/MJCF parity
- the mass properties
- the match of the committed xacro with the generator
- the match of the visual mesh files with the URDF

For each hand, the tests also check the contacts at rest. For each hand with joints, the tests check the joint equality of each mimic joint, the actuators and the finger couplings in motion.

The first test run downloads each hand to `<cache>/vendor/`, as described in [Hands](hands.md#download-and-cache). Each test session then generates the hands again, in a new cache directory.

The xacro expansion tests need ROS. Thus `uv run --group test pytest` skips them, and the ROS job of the CI runs them.

## Design notes

- The committed URDF is the kinematic hub. The `mjcf` and `xacro` stages derive from it, so the formats cannot drift apart.
- The URDF has no `base_link`. Only the description xacro adds it, for ROS and KDL.
- The MJCF has sensors only if `physics.json` asks for the base IMU. `mujoco_ros2_control` aborts on a sensor that is not on a `<site>`.
- The `mjcf/<variant>_scene.xml` files of the bipeds are hand-written. The generator does not make them.
- The URDF of `lite_biped` is the URDF of `lite_biped_alpha` with the foot links of the `lite_biped` export, and `meshes/visual/` takes every mesh of `lite_biped_alpha` except the feet. The Onshape workspace of `lite_biped` has the shoe but not the battery chest, and the workspace of `lite_biped_alpha` has the chest but not the shoe. Thus the two variants differ only in the feet. An export of `lite_biped` from Onshape overwrites this URDF.
- The CAD mate connectors `frame_left_hand_mount` and `frame_right_hand_mount` of `lite` and `lite_pro` do not follow the [mount convention](hands.md#mount-frames). They have z into the forearm and x along the wrist pitch axis. The URDF has the frames turned onto the convention about their origins. An export from Onshape gives the CAD orientations again.
- The CAD of `lite` and `lite_pro` has a 5-finger placeholder hand at each wrist: a 26 g palm part on the hand link, and 20 finger links of 26 g in total with a joint each. The URDF has no placeholder hand, because a hand attaches at load time. The hand link keeps the wrist bracket and the mount frame. An export from Onshape gives the placeholder hands again.
- The `pelvis` inertial of `lite_biped` and `lite_biped_alpha` is set by hand in the URDF, because the CAD chest is a solid placeholder. The pelvis and chest weigh 3.85 kg with the Jetson, and the two batteries 1.247 kg. The waist keeps its CAD 2.1 kg. The other 2.997 kg sits at the centroid of the chest, with the chest inertia scaled to that mass. An export from Onshape overwrites the inertial.
- Each variant has its own `meshes/` directory, because each variant is a separate Onshape export. Thus the variants hold duplicate copies of shared parts: 82 of the 211 visual meshes are duplicates.
- The ament package installs each `robots/<variant>/` except `cad/`. The wheel also leaves out `cad/`. The ament build also downloads each hand and installs the hand files to `hands/<hand>/`. The wheel holds only the input files of each hand.
