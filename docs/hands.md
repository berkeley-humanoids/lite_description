# Hands

A hand is not part of a robot variant. You attach a hand when you load a variant, so a new hand needs no new variant. The inputs of each hand are in `lite_description/robots/hands/<hand>/`. The first use of a hand generates its files in the cache directory.

| Hand | Joints per side | Actuated per side | Mass per side | Source |
|---|---|---|---|---|
| `pointing` | 0 | 0 | 0.052 kg | Onshape export, 2026-12-14 |
| `relaxed` | 0 | 0 | 0.052 kg | Onshape export, 2026-12-14 |
| `revo2` | 11 | 6 | 0.39 kg | BrainCo [revo2_description](https://github.com/BrainCoTech/revo2_description) 1.1.1, downloaded |

## Mount frames

A variant takes a hand if its URDF has the links `left_hand_mount` and `right_hand_mount`. The links come from the CAD mate connectors `frame_<side>_hand_mount`. Each mount frame follows this convention:

- The origin is on the mounting face of the wrist adapter.
- +z points toward the fingertips.
- +x points out of the palm.
- +y is z × x. It points toward the thumb of a right hand, and toward the little finger of a left hand.

`lite` and `lite_pro` take a hand. Their mount frames are on the forearm axis, 40 mm out from the wrist center. At that distance, the Revo 2 clears the wrist links by at least 3.8 mm in each wrist pose. Without a hand, the wrists are bare.

## Attachment

The root link of each side of a hand has the name of the mount frame. The attachment joins the two trees at that frame, with the hand base link at the mount pose of `config.json`:

- URDF: `compose_urdf` adds the links and joints of the hand. The `<mimic>` tags stay.
- MJCF: `compose_mjcf` puts the hand bodies into the mount body, and merges the meshes, contact excludes, equalities and actuators. It excludes the contacts between the hand and the link that carries the mount.
- xacro: the `hand` arg includes `robots/hands/<hand>/xacro/<hand>.xacro` and calls the macro of each side.

The URDF import of MuJoCo drops `<mimic>`. Thus the mjcf stage writes a joint equality for each mimic joint, and gives the joint no actuator.

## Use

```python
import mujoco
from lite_description import HANDS, get_hand_dir, get_mjcf_path, get_spec, get_urdf_path

model = mujoco.MjModel.from_xml_path(str(get_mjcf_path("lite", hand="revo2")))  # MuJoCo
spec = get_spec("lite", hand="revo2")                                          # mjlab: EntityCfg(spec_fn=...)
urdf_path = get_urdf_path("lite", hand="revo2")                                # Isaac Lab
hand_dir = get_hand_dir("revo2")                                               # The files of the hand alone
```

`get_urdf_path` and `get_mjcf_path` write the robot with the hand to `<cache>/<variant>_<hand>.urdf` or `.xml` at each call. `<cache>` is `$XDG_CACHE_HOME/lite_description` or `~/.cache/lite_description`. The written file has absolute mesh paths. `HANDS` lists the hand names. An unknown hand, or a variant without mount frames, raises `ValueError`. `get_spec`, and `get_mjcf_path` with a hand, need `mujoco`.

In ROS, expand the xacro with the `hand` arg:

```bash
xacro $(ros2 pkg prefix --share lite_description)/robots/lite/xacro/lite.urdf.xacro hand:=revo2
```

The ament build installs the URDF, the xacro and the meshes of each hand to `share/lite_description/robots/hands/<hand>/`. The hand joints have no `ros2_control` interfaces.

## Download and cache

Git holds no vendor files. The first use of a stock hand downloads the vendor URDFs, visual meshes and license from `raw.githubusercontent.com`, at the commit in `config.json`. The files go to `<cache>/vendor/<repository>/<commit>/`. Later uses work offline. To use a stock hand without network access, copy `<cache>/vendor/` from a computer that has the download.

The hand files go to `<cache>/hands/<hand>/<stamp>/`. The stamp is a digest of the hand inputs and the generator source, so an edit or an upgrade gives a new directory.

`colcon build` downloads each stock hand too. To build without hands, pass `--cmake-args -DLITE_DESCRIPTION_HANDS=OFF`.

## Add a hand

1. Make the directory `lite_description/robots/hands/<hand>/` with these files:
   - `config.json`: the URDF of each side, and the pose of the hand base link in each mount frame. For a stock hand, also the vendor repository, the commit and the license file.
   - `joint_properties.json`: the armature, friction loss, effort limit and velocity limit of each joint.
   - `colliders.json`: the primitive colliders of each link.
   - `physics.json`: the contact excludes.
2. For a hand without a vendor, put the URDF and the meshes of each side in the same directory.
3. Load a variant with the hand, for example `get_mjcf_path("lite", "<hand>")`.
4. Render the images again. See [Generation](generation.md#render-the-images).
5. Run the tests.

Each mesh of a source URDF has a path of the form `package://<package>/<path>`. For a stock hand, `<path>` is relative to the root of the vendor repository. For a hand without a vendor, `<path>` is relative to the hand directory.

The pipeline `lite_description.workflow.hand` runs these stages:

| Stage | Reads | Writes |
|---|---|---|
| `fetch` | `config.json`, the vendor repository or the hand directory | `urdf/<hand>_<side>.urdf`, `meshes/visual/`, the vendor `LICENSE` |
| `urdf` | `urdf/<hand>_<side>.urdf`, `config.json`, `joint_properties.json`, `colliders.json` | `urdf/<hand>_<side>.urdf`, in place |
| `mjcf` | `urdf/<hand>_<side>.urdf`, `joint_properties.json`, `physics.json` | `mjcf/<hand>_<side>.xml` |
| `xacro` | `urdf/<hand>_<side>.urdf` | `xacro/<hand>.xacro` |

The fetch stage keeps only the visual meshes, and the urdf stage replaces the vendor collision meshes with the primitives of `colliders.json`. The mjcf stage runs only if MuJoCo is installed.

## Relaxed and pointing

<img src="images/relaxed.png" height="240" alt="The right relaxed hand: the visual mesh on the left, and the capsule colliders on the right."> <img src="images/pointing.png" height="240" alt="The right pointing hand: the visual mesh on the left, and the capsule colliders on the right.">

`relaxed` is a hand in a relaxed pose, and `pointing` is a fist with the index finger out. Each side is one rigid Onshape part. The images show the right side: the visual mesh (left) and the colliders (right).

- Mount pose: identity. The mesh origin is at the center of the wrist face.
- Inertia: Onshape has no material for the parts. The URDF has the inertia of the mesh at uniform density, scaled to 52 g, the mass of the placeholder hand of the CAD.
- Colliders: 6 capsules. Two run along the palm, and one covers the thumb mound. `relaxed` has two across the curled fingers and one on the thumb. `pointing` has one across the fist, one on the thumb and one on the index finger. A random search placed the capsules, to keep the mesh surface inside them and the empty volume small. 2.4% of the `relaxed` surface and 1.5% of the `pointing` surface lie more than 3 mm outside. In the elbow and wrist ranges of `lite` and `lite_pro`, no hand collider touches the robot.

## Revo 2

<img src="images/revo2.png" height="240" alt="The right Revo 2 hand: the visual meshes on the left, and the capsule colliders on the right.">

The image shows the right side: the visual meshes (left) and the colliders (right).

- Joints: each finger has a proximal joint and a distal joint. The thumb also has a metacarpal joint for abduction. Each distal joint is a mimic of its proximal joint, and the 6 other joints have actuators. The joints and links keep the vendor names, for example `right_index_proximal_joint`, to match the vendor driver.
- Mount pose: identity. The vendor base frame follows the mount convention.
- Joint properties: the effort and velocity limits are the vendor's. The vendor gives no rotor inertia or friction. An armature of 0.001 kg m² keeps the 9 g phalanges stable at a 2 ms timestep. The friction loss is 0.01 N m.
- Colliders: 4 capsules for the palm, and one for each phalanx. As in the shoe, 3 parallel capsules of 14.5 mm radius run along the 26 mm palm slab, and 1 covers the thumb mound. A random search placed them, and 2% of the palm surface lies more than 3 mm outside. Each finger capsule holds 95% of the vertices of its link. The two lower thumb capsules have an 11 mm radius, sized to the thumb shaft and not to its joint housing. Adjacent fingers overlap by 0.14 mm or less in the full range. The little finger touches the palm first, at 93% of its closing range, and at 97% on the visual meshes.
- Contact excludes: the palm with the first link of each digit, and with the proximal thumb link. These pairs overlap at rest. MuJoCo welds a hand that is loaded alone to the world, and then keeps the contacts of a body with its parent.
- Inertia: the vendor gives the 0.238 kg palm a principal inertia of 2.1e-5, 1.4e-5 and 8.0e-6 kg m². A solid block of the same mass and size has 11 to 17 times that inertia. The URDF keeps the vendor value.
- License: the meshes are under the Apache License 2.0. The download includes the vendor `LICENSE`, and `get_hand_dir` puts it next to the meshes.
