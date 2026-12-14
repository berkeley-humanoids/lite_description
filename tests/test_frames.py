"""Test the link frames of each variant with cad/frames.json, and the check and the turn of frames.py."""
import copy

import mujoco
import numpy as np
import pytest

from lite_description import ROBOTS_DIR, get_mjcf_path, get_urdf_path
from lite_description import robot_model
from lite_description.workflow import frames

FRAME_VARIANTS = sorted(path.parent.parent.name for path in ROBOTS_DIR.glob(f"*/cad/{frames.CONFIG}"))


def load(variant: str):
    root = robot_model.parse(get_urdf_path(variant)).getroot()
    config = frames.load_config(ROBOTS_DIR / variant)
    return root, config, frames.reference_pose(root, config)


def world_items(root, angles: dict[str, float]) -> dict[str, np.ndarray]:
    """Return {name: 4x4 world pose} of each link, visual, collision and inertial, in the pose ``angles``."""
    out = {}
    for link, (rotation, position) in frames.poses(root, angles).items():
        out[link] = np.block([[rotation, position[:, None]], [np.zeros((1, 3)), np.ones((1, 1))]])
    for element in root.findall("link"):
        rotation, position = frames.poses(root, angles)[element.get("name")]
        items = element.findall("visual") + element.findall("collision") + element.findall("inertial")
        for k, item in enumerate(items):
            matrix, offset = frames.read_origin(item)
            pose = np.eye(4)
            pose[:3, :3], pose[:3, 3] = rotation @ matrix, position + rotation @ offset
            out[f"{element.get('name')}/{item.tag}{k}"] = pose
    return out


def world_inertia(root, link: str, rotation: np.ndarray) -> np.ndarray:
    """Return the inertia tensor of ``link`` in world axes. ``rotation`` is the world rotation of its frame."""
    inertial = next(element for element in root.findall("link") if element.get("name") == link).find("inertial")
    if inertial is None:
        return np.zeros((3, 3))
    matrix, _ = frames.read_origin(inertial)
    tensor = inertial.find("inertia")
    ixx, ixy, ixz, iyy, iyz, izz = (float(tensor.get(key)) for key in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"))
    frame = rotation @ matrix
    return frame @ np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]]) @ frame.T


def random_turns(root, rng) -> dict[str, np.ndarray]:
    turns = {}
    for link, joint in frames.read_joints(root).items():
        if joint.type in frames.MOVING:
            q, _ = np.linalg.qr(rng.normal(size=(3, 3)))
            turns[link] = q * np.sign(np.linalg.det(q))
    return turns


def test_the_variants_of_the_lite_cad_have_frames():
    assert FRAME_VARIANTS == ["lite", "lite_pro"]


@pytest.mark.parametrize("variant", FRAME_VARIANTS)
def test_link_frames_are_parallel_in_the_reference_pose(variant):
    """In the URDF and in the MJCF, each moving link frame is parallel to the root frame."""
    root, config, angles = load(variant)
    assert frames.misalignment(root, angles) < 1e-6
    model = mujoco.MjModel.from_xml_path(str(get_mjcf_path(variant)))
    data = mujoco.MjData(model)
    for name, angle in angles.items():
        data.joint(name).qpos = angle
    mujoco.mj_kinematics(model, data)
    for body in sorted(set(model.jnt_bodyid)):
        assert data.xmat[body].reshape(3, 3) == pytest.approx(np.eye(3), abs=1e-5), model.body(body).name


@pytest.mark.parametrize("variant", FRAME_VARIANTS)
def test_the_reference_pose_hangs_the_arms(variant):
    """The shoulder roll and yaw match the A pose of docs/frames.md, and joint zero is the T pose."""
    _, config, angles = load(variant)
    degrees = {name: np.degrees(angle) for name, angle in angles.items()}
    for side, sign in (("left", -1), ("right", 1)):
        assert degrees[f"{side}_shoulder_roll"] == pytest.approx(sign * 89.72, abs=0.01)
        assert degrees[f"{side}_shoulder_yaw"] == pytest.approx(sign * 10, abs=0.01)
        assert degrees[f"{side}_shoulder_pitch"] == pytest.approx(0, abs=0.01)


@pytest.mark.parametrize("variant", FRAME_VARIANTS)
def test_turned_frames_keep_the_model_and_normalize_back(variant):
    """A random turn of the link frames does not move the model in any pose. Then ``normalize``
    gives the committed hub again."""
    root, _, angles = load(variant)
    rng = np.random.default_rng(0)
    turned = copy.deepcopy(root)
    frames.turn_frames(turned, random_turns(turned, rng))
    limits = robot_model.joint_limits(root)
    for pose in [{}, angles] + [{name: rng.uniform(lim["lower"], lim["upper"]) for name, lim in limits.items()}
                                for _ in range(3)]:
        before, after = world_items(root, pose), world_items(turned, pose)
        for name in before:
            # Each link frame keeps its origin. Each visual, collision and center of mass keeps its
            # pose. An inertial frame stays parallel to its link frame, so compare the tensors below.
            assert after[name][:3, 3] == pytest.approx(before[name][:3, 3], abs=1e-7), name
            if "/" in name and "inertial" not in name:
                assert after[name][:3, :3] == pytest.approx(before[name][:3, :3], abs=1e-7), name
        turned_poses = frames.poses(turned, pose)
        for link, (rotation, _) in frames.poses(root, pose).items():
            expected = world_inertia(root, link, rotation)
            # The URDF has 9 significant digits, and a turn mixes the components.
            assert world_inertia(turned, link, turned_poses[link][0]) == pytest.approx(
                expected, abs=1e-7 * np.abs(expected).max() + 1e-15), link
    frames.normalize(turned, angles)
    for joint, again in zip(root.findall("joint"), turned.findall("joint")):
        for tag in ("origin", "axis"):
            for key in ("xyz", "rpy"):
                if joint.find(tag) is not None and joint.find(tag).get(key) is not None:
                    # The solve of the reference pose on the turned hub moves by about 1e-6 rad.
                    assert frames.numbers(again.find(tag).get(key)) == pytest.approx(
                        frames.numbers(joint.find(tag).get(key)), abs=frames.PARALLEL), (joint.get("name"), tag, key)


@pytest.mark.parametrize("variant", FRAME_VARIANTS)
def test_the_check_finds_each_wrong_connector(variant):
    """An export with each link frame on its mate connector passes the check. A turned or reversed
    mate connector fails it with the change to make in the CAD."""
    root, config, angles = load(variant)
    connectors = frames.intended_connectors(root, config, angles)
    joints = {joint.name: (link, joint) for link, joint in frames.read_joints(root).items()}
    export = copy.deepcopy(root)
    frames.turn_frames(export, {link: connectors[name] for name, (link, joint) in joints.items() if name in connectors})
    axes = {joint.get("name"): joint.find("axis").get("xyz") for joint in export.findall("joint")}
    # The joints that a person added to the URDF have axes other than z, so the check skips them.
    assert sum(axis == "0 0 1" for axis in axes.values()) >= 32
    assert frames.check_connectors(export, config, angles) == []

    wrong = copy.deepcopy(export)
    link = joints["left_shoulder_pitch"][0]
    frames.turn_frames(wrong, {link: frames.rotation((0, 0, 1), np.radians(-30))})
    link = joints["neck_pitch"][0]
    frames.turn_frames(wrong, {link: np.diag([1.0, -1.0, -1.0])})
    link = joints["right_elbow_pitch"][0]
    frames.turn_frames(wrong, {link: frames.rotation((0, 0, 1), np.radians(-20)) @ np.diag([1.0, -1.0, -1.0])})
    # An export reverses the joint with its mate connector, so the joint axis stays z.
    for joint in wrong.findall("joint"):
        if joint.get("name") in ("neck_pitch", "right_elbow_pitch"):
            joint.find("axis").set("xyz", "0 0 1")
    assert sorted(frames.check_connectors(wrong, config, angles)) == [
        "left_shoulder_pitch: turn the mate connector +30.0 deg about its z axis.",
        "neck_pitch: reverse the z axis of the mate connector. This also reverses the joint.",
        "right_elbow_pitch: reverse the z axis of the mate connector, then turn it +20.0 deg about its z axis. "
        "This also reverses the joint.",
    ]
    with pytest.raises(ValueError, match="3 mate connectors"):
        frames.apply(wrong, ROBOTS_DIR / variant)


def test_connector_rules():
    down, forward = np.array([0.0, 0.0, -1.0]), np.array([1.0, 0.0, 0.0])
    # A pitch joint has z on +y and x forward. A negative axis is made positive.
    pitch = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]]).T
    assert frames.connector(np.array([0.0, -1.0, 0.0]), down) == pytest.approx(pitch)
    # A roll joint in a leg has z on +x, y down the leg and x on -y.
    assert frames.connector(forward, down) == pytest.approx(np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]]).T)
    # A 45 deg axis between x and z is a tie, so x wins. The joint is a roll joint, with y along the limb.
    tie = frames.connector(np.array([1.0, 0.0, 1.0]), forward)
    assert tie[:, 1] == pytest.approx(np.array([1, 0, -1]) / np.sqrt(2))
    # Rule 4 puts x on the positive axis of the next joint.
    after = frames.connector(np.array([0.0, 1.0, 0.0]), down, after=np.array([-1.0, 0.0, 0.0]))
    assert after[:, 0] == pytest.approx(forward)
