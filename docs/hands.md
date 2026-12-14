# Hands

A hand is not part of a robot variant. The inputs of each hand are in `lite_description/hands/<hand>/`. A stock hand comes from its vendor. Git holds only its inputs, and the first use of the hand downloads the vendor URDF and meshes. Thus the repository holds no copy of the vendor files. A hand without a vendor, such as `relaxed` or `pointing`, has its URDFs and meshes in `hands/<hand>/` too. The first use of each hand generates the hand files in the cache directory. You attach a hand to a variant when you load the variant. Thus a new hand needs no new variant.

| Hand | Joints per side | Actuated per side | Mass per side | Source |
|---|---|---|---|---|
| `pointing` | 0 | 0 | 0.052 kg | Onshape export of a rigid hand that points with the index finger, 2026-12-14 |
| `relaxed` | 0 | 0 | 0.052 kg | Onshape export of a rigid hand in a relaxed pose, 2026-12-14 |
| `revo2` | 11 | 6 | 0.39 kg | BrainCo [revo2_description](https://github.com/BrainCoTech/revo2_description) 1.1.1 |

## Mount frames

A variant takes a hand if its URDF has the links `left_hand_mount` and `right_hand_mount`. Each link is a frame on the mounting face of a wrist adapter. In the Onshape CAD, each frame is a mate connector named `frame_left_hand_mount` or `frame_right_hand_mount`. The export makes each mate connector a massless link on a fixed joint.

Each mount frame follows this convention:

- The origin is on the mounting face.
- +z points out of the wrist, toward the fingertips.
- +x points out of the palm, in the direction that the fingers close.
- +y is z × x. Thus +y points toward the thumb of a right hand, and toward the little finger of a left hand.

`lite` and `lite_pro` take a hand. Their CAD has the two mate connectors on the forearm axis, 40 mm out from the wrist center. At that distance, the Revo 2 base clears the wrist links by at least 3.8 mm in each wrist pose. The CAD also has 5-finger placeholder hands, which the URDF leaves out. Thus the wrists of `lite` and `lite_pro` are bare, and the hand link holds only the wrist bracket. For a rigid hand without joints, attach `relaxed` or `pointing`.

## How the attachment works

The root link of each side of a hand is the mount frame of the robot, with the same name. The base link of the hand hangs from that frame, at the mount pose in `config.json`. Thus the attachment joins the two trees at the frame that both trees have:

- URDF: `lite_description.compose.compose_urdf` adds the links and joints of each side, except the root link. The `<mimic>` tags stay.
- MJCF: `lite_description.compose.compose_mjcf` puts the bodies of each side into the mount body of the robot. It adds the meshes, contact excludes, joint equalities and actuators of the hand to the sections of the robot. The hand takes the compiler settings and the options of the robot.
- xacro: the assembly xacro has the `hand` arg. A hand other than `none` includes `hands/<hand>/xacro/<hand>.xacro` and calls its macros `<hand>_left` and `<hand>_right`.

The hand is bolted to the robot link that carries the mount. Thus the composed MJCF has a contact exclude between that link and each body of the hand.

The URDF import of MuJoCo drops each `<mimic>`. Thus the mjcf stage writes a joint equality for each mimic joint, `joint = offset + multiplier * leader`. A mimic joint has no actuator.

## Use

```python
import mujoco
from lite_description import HANDS, get_hand_dir, get_mjcf_path, get_spec, get_urdf_path

model = mujoco.MjModel.from_xml_path(str(get_mjcf_path("lite", hand="revo2")))  # MuJoCo
spec = get_spec("lite", hand="revo2")                                          # mjlab: EntityCfg(spec_fn=...)
urdf_path = get_urdf_path("lite", hand="revo2")                                # Isaac Lab
hand_dir = get_hand_dir("revo2")                                               # The files of the hand alone
```

`get_urdf_path` and `get_mjcf_path` write the robot with the hand to `<cache>/<variant>_<hand>.urdf` or `<cache>/<variant>_<hand>.xml` at each call, and return the path. `<cache>` is `$XDG_CACHE_HOME/lite_description`, or `~/.cache/lite_description`. The written file has absolute mesh paths, so it loads where it is.

`get_hand_dir` returns the directory of the hand files: `urdf/<hand>_<side>.urdf`, `mjcf/<hand>_<side>.xml`, `xacro/<hand>.xacro`, `meshes/visual/` and, for a stock hand, the vendor `LICENSE`. The root link of each side is the mount frame.

`HANDS` lists the hand names. An unknown hand raises `ValueError`, and so does a variant without mount frames. `get_spec`, and `get_mjcf_path` with a hand, need `mujoco`. `get_urdf_path` and `get_hand_dir` need no dependency.

In ROS, expand the xacro with the `hand` arg:

```bash
xacro $(ros2 pkg prefix --share lite_description)/robots/lite/xacro/lite.urdf.xacro hand:=revo2
```

The ament build fetches each hand and installs the URDF, the xacro and the meshes of the hand to `share/lite_description/hands/<hand>/`. The mesh paths of a hand use `package://lite_description/hands/<hand>/meshes/visual/`. The hand joints have no `ros2_control` interfaces.

## Download and cache

The first use of a stock hand downloads three kinds of vendor files from `raw.githubusercontent.com`, at the commit in `config.json`:

- the URDF of each side
- the visual meshes of the URDFs
- the license file

The download goes to `<cache>/vendor/<repository>/<commit>/`, once for each commit. Then the stages generate the hand files in `<cache>/hands/<hand>/<stamp>/`. The stamp is a digest of the files in `hands/<hand>/` and of the generator source. Thus an edit of an input file, or an upgrade of `lite-description`, gives a new directory, and the hand files in the cache are never stale.

The first use of a stock hand needs network access. Later uses read the cache and work offline. To use a hand on a computer without network access, copy `<cache>/vendor/` from a computer that has the download.

The ament build downloads the vendor files of each stock hand too, so `colcon build` needs network access. To build without hands, pass `--cmake-args -DLITE_DESCRIPTION_HANDS=OFF`. Then the package has no hand files, and the xacro fails with `hand:=<hand>`.

## Joint names

A stock hand keeps the joint and link names of the vendor URDF, for example `right_index_proximal_joint` and `right_base_link`. Thus the names match the vendor driver. These names do not follow the `<side>_<part>_<axis>` rule of the robot joints.

## Add a hand

1. Make the directory `lite_description/hands/<hand>/` with these files:
   - `config.json`: for a stock hand, the vendor repository, the commit and the license file. For each hand, the URDF path of each side, and the pose of the base link of the hand in each mount frame.
   - `joint_properties.json`: the armature, friction loss, effort limit and velocity limit of each joint.
   - `colliders.json`: the primitive colliders of each link.
   - `physics.json`: the contact excludes of each side.
2. For a hand without a vendor, put the URDF and the meshes of each side in `hands/<hand>/`.
3. Load a variant with the hand, for example `get_mjcf_path("lite", "<hand>")`. The first load fetches the hand and generates the hand files.
4. Render the images again. See [Generation](generation.md#render-the-images).
5. Run the tests. The tests compose each variant that takes a hand with each hand.

Each mesh of a source URDF must have a path of the form `package://<package>/<path>`. For a stock hand, the fetch stage downloads the mesh at `<path>` from the root of the vendor repository. For a hand without a vendor, `<path>` is relative to `hands/<hand>/`.

| Stage | Reads | Writes |
|---|---|---|
| `fetch` | `config.json`, the vendor repository or `hands/<hand>/` | `urdf/<hand>_<side>.urdf`, `meshes/visual/`, the vendor `LICENSE` |
| `urdf` | `urdf/<hand>_<side>.urdf`, `config.json`, `joint_properties.json`, `colliders.json` | `urdf/<hand>_<side>.urdf`, in place |
| `mjcf` | `urdf/<hand>_<side>.urdf`, `joint_properties.json`, `physics.json` | `mjcf/<hand>_<side>.xml` |
| `xacro` | `urdf/<hand>_<side>.urdf` | `xacro/<hand>.xacro` |

The fetch stage keeps only the visual meshes, because the urdf stage replaces the collision meshes of the vendor with the primitives of `colliders.json`. The mjcf stage runs only if MuJoCo is installed. After you edit an input file, the next load generates the hand again.

## Relaxed and pointing

<img src="images/relaxed.png" height="240" alt="The right relaxed hand: the visual mesh on the left, and the capsule colliders on the right."> <img src="images/pointing.png" height="240" alt="The right pointing hand: the visual mesh on the left, and the capsule colliders on the right.">

The images show the right side of each hand: the visual mesh (left) and the colliders (right). `relaxed` is a hand in a relaxed pose. `pointing` is a fist with the index finger out.

- Source: one rigid Onshape part for each side, from the exports `<side>_hand_relaxed.zip` and `<side>_hand_pointing.zip` of 2026-12-14. `hands/<hand>/` holds the two meshes and a URDF for each side. The hands have no joints.
- Mount pose: identity on both sides. The origin of each mesh is at the center of the wrist face, within 2 mm. In the mesh, the fingers point along −x (left) or +x (right), and the palm faces +z. The URDF of each side turns the mesh onto the mount convention.
- Inertia: Onshape has no material for the part. It gives the part the mass of its volume at 1 kg/m³: 0.12 g for the 115 cm³ of `relaxed`, and 0.09 g for the 93 cm³ of `pointing`. The URDF keeps the inertia of the mesh at uniform density, scaled to 52 g. 52 g is the mass of the placeholder palm and fingers of the CAD, so the attached hand does not change the mass of the robot.
- Colliders: 6 capsules for each hand. Two capsules run along the palm, and one covers the mound at the base of the thumb. On `relaxed`, two capsules lie across the curled fingers, and one covers the thumb. On `pointing`, one capsule lies across the fist, one covers the thumb, and one covers the index finger. A random search placed the capsules, as for the palm of the Revo 2, to keep the surface of the mesh inside them and the empty volume small. The capsule of the index finger then ends at the fingertip of the mesh. 2.4% of the surface of `relaxed` and 1.5% of the surface of `pointing` lie more than 3 mm outside the capsules. Through the elbow and wrist ranges of `lite` and `lite_pro`, no hand collider touches a robot collider.
- Contact excludes: none. The hand is one body, and the attachment excludes the contacts between the hand and the robot link that carries the mount.

## Revo 2

<img src="images/revo2.png" height="240" alt="The right Revo 2 hand: the visual meshes on the left, and the capsule colliders on the right.">

The image shows the right side: the visual meshes (left) and the colliders (right).

- Joints: each finger has a proximal joint and a distal joint. The thumb has a metacarpal joint for abduction, a proximal joint and a distal joint. Each distal joint follows its proximal joint by the mimic multiplier of the vendor URDF. The 6 other joints have actuators.
- Mount pose: identity on both sides. The base frame of the vendor follows the mount convention, with the origin on the wrist face of the hand.
- Joint properties: the effort and velocity limits are the vendor's. The vendor gives no rotor inertia or friction. An armature of 0.001 kg m² keeps the 9 g phalanges stable at a 2 ms timestep. Without armature, a phalanx goes through its joint limit. The friction loss is 0.01 N m.
- Colliders: 4 capsules for the palm, and a capsule for each phalanx. The palm is a slab about 26 mm thick, with a mound at the base of the thumb. As in the shoe, 3 parallel capsules of 14.5 mm radius run along the slab, from the wrist to the knuckles. Each leans 2.5 mm toward the palm face, because the palm thins toward the knuckles. 1 capsule covers the mound. A random search placed the palm capsules, to keep the palm surface inside them and the empty volume small. 2% of the palm surface lies more than 3 mm outside the palm capsules, and the empty volume inside them is 20 cm³. Each finger capsule holds 95% of the vertices of its link, and a distal capsule also covers its touch pad. The metacarpal and proximal capsules of the thumb are the exception. The proximal thumb link has a joint housing of up to 14.5 mm radius at its base, on a shaft of 10 to 12 mm radius. Thus these two capsules have an 11 mm radius, sized to the shaft, and the thumb tapers from 11 mm to the 9.5 mm of its distal capsule. Each finger tapers from about 9 mm to 7.5 mm. Through the full range of motion, two adjacent fingers overlap by 0.14 mm or less. With the thumb not abducted, the first fingertip to touch the palm is the little finger, at 93% of the closing range. On the visual meshes, the little finger touches the palm at 97%.
- Contact excludes: the palm with the first link of each digit, and with the proximal link of the thumb. The proximal link of the thumb sits in a recess of the palm that the mound capsule covers. MuJoCo welds a hand that is loaded alone to the world. MuJoCo keeps the contacts of a body with its parent if the parent is welded to the world.
- Inertia: the vendor URDF gives the palm (0.238 kg) a principal inertia of 2.1e-5, 1.4e-5 and 8.0e-6 kg m². A solid block of that mass with the size of the bounding box of the palm (40 × 73 × 78 mm) has 11 to 17 times that inertia on each axis. This repository keeps the vendor value.
- License: the meshes are the vendor's, under the Apache License 2.0. The download includes the vendor `LICENSE`, and `get_hand_dir` puts it next to the meshes. The colliders, the mount frame and the frame inertials are changes of this repository.
