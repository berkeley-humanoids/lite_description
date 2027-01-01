# Generation

A generator makes the URDF, the MJCF, the xacro and the meshes of each variant from its CAD. `lite` comes from [SolidCraft](#variants-from-solidcraft). Each other variant is an assembly and a configuration of the Onshape document `e9ee61a2e2678af2088d9f31`. `cad/config.json` sets them. The CAD has no assembly with the 3-DoF waist of `lite_pro`. Thus `lite_pro` is the last Onshape export of `lite` with two more joints, `waist_roll` and `waist_pitch`. Their axes cross 80 mm above `waist_yaw`, 160 mm above the hip center. The links between the three waist joints have no parts. The `cad/config.json` of `lite_pro` still names the old Pro assembly, thus an Onshape export of `lite_pro` gives the old model.

## Run the generator

Run the generator from a checkout. The installed package does not have the `cad/` inputs.

```bash
uv sync --extra cad
uv run lite-description-generate lite_bimanual                    # All stages
uv run lite-description-generate lite_bimanual --only mjcf,xacro  # After an edit of physics.json or ros2_control.json
uv run lite-description-generate lite_bimanual --force            # Export from Onshape again
```

| Stage | Module | Reads | Writes |
|---|---|---|---|
| `onshape` | `onshape_to_urdf` | `cad/config.json`, `cad/scad/` | `urdf/<variant>.urdf`, `meshes/visual/` |
| `urdf` | `finalize_urdf` | `urdf/<variant>.urdf`, `cad/joint_properties.json`, `cad/frames.json` | `urdf/<variant>.urdf`, in place |
| `mjcf` | `urdf_to_mjcf` | `urdf/<variant>.urdf`, `cad/joint_properties.json`, `cad/physics.json` | `mjcf/<variant>.xml` |
| `xacro` | `urdf_to_xacro` | `urdf/<variant>.urdf`, `cad/ros2_control.json` | `xacro/<variant>.*.xacro` |

Each module of `lite_description.workflow` is a pipeline or a stage that runs alone, for example `uv run python -m lite_description.workflow.urdf_to_mjcf lite_bimanual`. The hand pipeline runs when you first load a hand. See [Hands](hands.md#add-a-hand).

The `onshape` stage costs about 1000 Onshape API requests. Thus it runs only if the URDF is missing, with `--force`, or with `--only onshape`.

The `onshape` stage needs OpenSCAD to make the colliders. Install it with `sudo apt install openscad`. Without OpenSCAD, the export continues with mesh colliders.

The optional sole hull has its own command. The command reads the shoe mesh from the MJCF and writes `meshes/collision/`:

```bash
uv run lite-description-foot-hull lite_biped
```

## Variants from SolidCraft

`cad/config.json` of `lite` has `"cad": "SolidCraft"`. Its design and the exporter are in the CAD project, which is not public. The exporter, `export.py <checkout>`, takes the place of onshape-to-robot, and has the same output:

1. It writes `urdf/lite.urdf`, `meshes/visual/`, `cad/joint_properties.json` and `cad/config.json` into a checkout of this repository.
2. It runs the `urdf`, `mjcf` and `xacro` stages.
3. It prints the differences from the files that it replaces.

The checkout changes only if each stage passes. The shapes, masses and colliders are the same as in the last Onshape export of `lite`, apart from small differences: up to 8 g in a mass and up to 5 mm in the visual mesh of the chest.

The colliders, the motor values, the masses and the mount frames are in the design. Thus `lite` has no `cad/scad/`, and an export needs no correction by hand. Do not edit the files of step 1: the next export overwrites them. `frames.json` and `physics.json` stay inputs of this repository.

After an edit of `physics.json`, run `uv run lite-description-generate lite`. It runs only the stages of step 2.

## Inputs

The inputs of each variant are in `robots/<variant>/cad/`:

- `config.json`: the CAD tool, the Onshape document or the SolidCraft design, and the export options.
- `joint_properties.json`: the armature, friction loss, effort limit and velocity limit of each joint. The velocity limit is the no-load speed of the joint's motor, from the tables in `lite_description/actuators/`.
- `physics.json`: the MuJoCo `<option>`, and the opt-in free joint, base IMU, foot contact model and contact excludes.
- `ros2_control.json`: the hardware map. A variant without this file gets a model-only xacro.
- `scad/`: the collider sources of a variant from Onshape.
- `frames.json`: the A pose and the joints of rule 4. If a variant has this file, the `urdf` stage checks its mate connectors and turns its link frames. See [Frames](frames.md).

## Edit colliders

1. Export the Onshape assets to `cad/assets/`:

   ```bash
   uv run lite-description-onshape-to-urdf lite_bimanual --keep-assets
   ```

2. Edit a shape. The editor writes `chest.scad` in `cad/assets/`:

   ```bash
   cd lite_description/robots/lite_bimanual/cad/assets/
   uv run onshape-to-robot-edit-shape ./chest.stl
   ```

3. Copy the scad file to `cad/scad/`. Git ignores `cad/assets/`, and the next export overwrites it:

   ```bash
   cp chest.scad ../scad/
   ```

4. Make the URDF again from the saved export, without the Onshape API. This command also deletes `cad/assets/`:

   ```bash
   uv run lite-description-onshape-to-urdf lite_bimanual --convert
   ```

5. Run the other stages:

   ```bash
   uv run lite-description-generate lite_bimanual
   ```

6. [Render the images](#render-the-images) again.

## Render the images

After a change to the meshes or the colliders, render the images of the README again:

```bash
MUJOCO_GL=egl uv run --group docs python -m lite_description.workflow.render_images
```

To render the images of [Frames](frames.md), run this command:

```bash
MUJOCO_GL=egl uv run --group docs python -m lite_description.workflow.render_frames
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

For each variant with `cad/frames.json`, the tests also check the link frames. Each link frame must be parallel to the root frame in the A pose, in the URDF and the MJCF. The conversion must not move the model, and the check must find each wrong mate connector.

The hand tests also check the contacts at rest. For a hand with joints, they check the mimic equalities, the actuators and the finger couplings in motion. The first test run downloads each stock hand, as described in [Hands](hands.md#download-and-cache).

The xacro expansion tests need ROS. Thus `uv run --group test pytest` skips them, and the ROS job of the CI runs them.

## Design notes

- The committed URDF is the kinematic hub. The `mjcf` and `xacro` stages derive from it, so the formats cannot drift apart.
- The URDF has no `base_link`. Only the description xacro adds it, for ROS and KDL.
- The MJCF has sensors only if `physics.json` asks for the base IMU. `mujoco_ros2_control` aborts on a sensor that is not on a `<site>`.
- The `mjcf/<variant>_scene.xml` files of the bipeds are hand-written. The generator does not make them.
- The URDF of `lite_biped` is the URDF of `lite_biped_alpha` with the foot links of the `lite_biped` export, and `meshes/visual/` takes every mesh of `lite_biped_alpha` except the feet. The Onshape workspace of `lite_biped` has the shoe but not the battery chest, and the workspace of `lite_biped_alpha` has the chest but not the shoe. Thus the two variants differ only in the feet. An export of `lite_biped` from Onshape overwrites this URDF.
- The Onshape mate connectors `frame_<side>_hand_mount` of `lite_pro` have z into the forearm. The URDF has them turned onto the [mount convention](hands.md#mount-frames). An export from Onshape gives the CAD orientations again.
- The CAD of `lite` and `lite_pro` has a 52 g placeholder hand with 20 finger joints at each wrist. The URDF leaves it out, because a hand attaches at load time. The SolidCraft export leaves it out too, but an export from Onshape gives the placeholder hands again.
- The `pelvis` inertial of `lite_biped` and `lite_biped_alpha` is set by hand in the URDF, because the CAD chest is a solid placeholder. The pelvis and chest weigh 3.85 kg with the Jetson, and the two batteries 1.247 kg. The waist keeps its CAD 2.1 kg. The other 2.997 kg sits at the centroid of the chest, with the chest inertia scaled to that mass. An export from Onshape overwrites the inertial.
- Each variant has its own `meshes/` directory, because each variant is a separate export. Thus the variants hold duplicate copies of shared parts.
- The ament package installs each `robots/<variant>/` except `cad/`. The wheel also leaves out `cad/`. The ament build installs the generated files of each hand to `robots/hands/<hand>/`. The wheel holds only the hand inputs.
