"""Check the generated files of each hand, and each variant that takes a hand with each hand."""
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest

from lite_description import HANDS, HANDS_DIR, compose, get_hand_dir, get_mjcf_path, get_spec, get_urdf_path
from lite_description.workflow import hand as hand_stages
from lite_description.workflow import robot_model

from .test_models import HAND_VARIANTS

SIDES = compose.SIDES
HAND_SIDES = [(hand, side) for hand in HANDS for side in SIDES]
COMPOSED = [(variant, hand) for variant in HAND_VARIANTS for hand in HANDS]


def config(hand: str, name: str) -> dict:
    return json.loads((HANDS_DIR / hand / name).read_text())


# A stock hand comes from a vendor repository. A hand with joint properties has fingers that move.
STOCK_HANDS = [hand for hand in HANDS if "repository" in config(hand, "config.json")]
JOINTED_HANDS = [hand for hand in HANDS if set(config(hand, "joint_properties.json")) - {"_comment"}]


def hand_urdf(hand: str, side: str) -> ET.Element:
    return robot_model.parse(hand_stages.urdf_path(get_hand_dir(hand), hand, side)).getroot()


def hand_model(hand: str, side: str) -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_path(str(get_hand_dir(hand) / "mjcf" / f"{hand}_{side}.xml"))


def hand_joints(hand: str) -> set[str]:
    return {joint.get("name") for side in SIDES for joint in hand_urdf(hand, side).findall("joint")
            if joint.get("type") != "fixed"}


def joint_name(model: mujoco.MjModel, joint: int) -> str:
    return mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint)


def bodies_of(model: mujoco.MjModel, names: set[str]) -> set[int]:
    return {mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name) for name in names}


def contacts_with(model: mujoco.MjModel, data: mujoco.MjData, bodies: set[int]) -> list[tuple[str, str, float]]:
    """Return (body1, body2, depth in m) of each contact that touches one of ``bodies``."""
    found = []
    for contact in data.contact[:data.ncon]:
        pair = [model.geom_bodyid[contact.geom1], model.geom_bodyid[contact.geom2]]
        if bodies & set(pair):
            names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body) for body in pair]
            found.append((*names, contact.dist))
    return found


def test_lite_and_lite_pro_take_a_hand():
    assert {"lite", "lite_pro"} <= set(HAND_VARIANTS)


@pytest.mark.parametrize(("hand", "side"), HAND_SIDES)
def test_root_link_is_the_mount_frame(hand, side):
    assert robot_model.root_link(hand_urdf(hand, side)) == compose.mount_link(side)
    model = hand_model(hand, side)
    assert mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, 1) == compose.mount_link(side)


@pytest.mark.parametrize("hand", HANDS)
def test_urdf_meshes_match_the_mesh_files(hand):
    referenced = {Path(mesh.get("filename")).name for side in SIDES for mesh in hand_urdf(hand, side).iter("mesh")}
    files = {path.name for path in (get_hand_dir(hand) / "meshes" / "visual").iterdir()}
    assert referenced == files


@pytest.mark.parametrize("hand", HANDS)
def test_generated_files_carry_the_banner(hand):
    banner = hand_stages.banner(hand).strip()
    hand_dir = get_hand_dir(hand)
    paths = [*(hand_dir / "urdf").glob("*.urdf"), *(hand_dir / "mjcf").glob("*.xml"),
             *(hand_dir / "xacro").glob("*.xacro")]
    assert len(paths) == 2 * len(SIDES) + 1
    for path in paths:
        assert banner in path.read_text(), f"{path} has no banner"


@pytest.mark.parametrize("hand", STOCK_HANDS)
def test_hand_dir_has_the_vendor_license(hand):
    assert (get_hand_dir(hand) / "LICENSE").is_file()


@pytest.mark.parametrize("hand", HANDS)
def test_xacro_has_a_macro_for_each_side(hand):
    root = ET.parse(get_hand_dir(hand) / "xacro" / f"{hand}.xacro").getroot()
    macros = {macro.get("name") for macro in root.iter("{http://www.ros.org/wiki/xacro}macro")}
    assert macros == {f"{hand}_{side}" for side in SIDES}


@pytest.mark.parametrize("hand", HANDS)
def test_ament_build_writes_the_cached_files(hand, tmp_path):
    """The ament build runs the stages in its build directory, as get_hand_dir runs them in the cache."""
    hand_stages.main([hand, str(tmp_path)])
    cached = get_hand_dir(hand)
    names = [*(f"urdf/{hand}_{side}.urdf" for side in SIDES), f"xacro/{hand}.xacro"]
    for name in names + (["LICENSE"] if hand in STOCK_HANDS else []):
        assert (tmp_path / name).read_bytes() == (cached / name).read_bytes(), name


def test_a_changed_input_gives_a_new_hand_dir(monkeypatch, tmp_path):
    """get_hand_dir generates the hand again, in a new directory, after an input changes."""
    hand = HANDS[0]
    before = hand_stages.output_dir(hand)
    shutil.copytree(HANDS_DIR / hand, tmp_path / hand)
    colliders = tmp_path / hand / "colliders.json"
    colliders.write_text(colliders.read_text() + "\n")
    monkeypatch.setattr(hand_stages, "HANDS_DIR", tmp_path)
    assert hand_stages.output_dir(hand).parent == before.parent
    assert hand_stages.output_dir(hand) != before


@pytest.mark.parametrize(("hand", "side"), [(hand, side) for hand in JOINTED_HANDS for side in SIDES])
def test_each_mimic_joint_is_a_joint_equality_without_an_actuator(hand, side):
    mimics = robot_model.mimic_joints(hand_urdf(hand, side))
    assert mimics, "the hand has no mimic joint"
    model = hand_model(hand, side)
    equalities = {}
    for i in range(model.neq):
        assert model.eq_type[i] == mujoco.mjtEq.mjEQ_JOINT
        follower, leader = (joint_name(model, j) for j in (model.eq_obj1id[i], model.eq_obj2id[i]))
        equalities[follower] = (leader, model.eq_data[i, 1], model.eq_data[i, 0])
    assert equalities.keys() == mimics.keys()
    for follower, (leader, multiplier, offset) in mimics.items():
        assert equalities[follower][0] == leader
        assert equalities[follower][1:] == pytest.approx((multiplier, offset))
    actuated = {joint_name(model, model.actuator_trnid[a, 0]) for a in range(model.nu)}
    assert actuated == {name for name in hand_joints(hand) if name.startswith(f"{side}_")} - set(mimics)


@pytest.mark.parametrize(("hand", "side"), HAND_SIDES)
def test_hand_alone_has_no_contacts_at_rest(hand, side):
    model = hand_model(hand, side)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert data.ncon == 0, contacts_with(model, data, set(range(model.nbody)))


@pytest.mark.parametrize(("variant", "hand"), COMPOSED)
def test_composed_model_adds_the_hand(variant, hand):
    robot = mujoco.MjModel.from_xml_path(str(get_mjcf_path(variant)))
    model = mujoco.MjModel.from_xml_path(str(get_mjcf_path(variant, hand)))
    sides = [hand_model(hand, side) for side in SIDES]
    # A hand model has its mount body and the world, which the composed model does not repeat.
    assert model.nbody == robot.nbody + sum(side.nbody - 2 for side in sides)
    assert model.njnt == robot.njnt + sum(side.njnt for side in sides)
    assert model.nu == robot.nu + sum(side.nu for side in sides)
    assert model.neq == robot.neq + sum(side.neq for side in sides)
    assert sum(model.body_mass) == pytest.approx(sum(robot.body_mass) + sum(sum(side.body_mass) for side in sides))


@pytest.mark.parametrize(("variant", "hand"), COMPOSED)
def test_spec_matches_the_mjcf_file(variant, hand):
    from_spec = get_spec(variant, hand).compile()
    from_file = mujoco.MjModel.from_xml_path(str(get_mjcf_path(variant, hand)))
    for field in ("nbody", "njnt", "ngeom", "nmesh", "nu", "neq", "nexclude"):
        assert getattr(from_spec, field) == getattr(from_file, field), field


@pytest.mark.parametrize(("variant", "hand"), COMPOSED)
def test_spec_attaches_to_a_scene(variant, hand):
    """mjlab attaches the spec of each entity to its scene under a prefix (mjlab/scene/scene.py)."""
    robot = get_spec(variant, hand)
    expected = robot.compile()
    scene = mujoco.MjSpec()
    scene.attach(robot, prefix="robot/", frame=scene.worldbody.add_frame())
    model = scene.compile()
    for field in ("njnt", "nu", "neq", "nmesh"):
        assert getattr(model, field) == getattr(expected, field), field
    base = robot_model.root_link(hand_urdf(hand, "right"))
    base = hand_urdf(hand, "right").find(f"joint/parent[@link='{base}']/../child").get("link")
    assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"robot/{base}") >= 0


@pytest.mark.parametrize(("variant", "hand"), COMPOSED)
def test_composed_urdf_loads_from_the_cache(variant, hand):
    """Each mesh path of the composed URDF is absolute, so the file loads where it is written."""
    path = get_urdf_path(variant, hand)
    model = mujoco.MjModel.from_xml_path(str(path))
    assert hand_joints(hand) <= {joint_name(model, j) for j in range(model.njnt)}


@pytest.mark.parametrize(("variant", "hand"), COMPOSED)
def test_composed_model_has_no_hand_contacts_at_rest(variant, hand):
    model = get_spec(variant, hand).compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    names = {link.get("name") for side in SIDES for link in hand_urdf(hand, side).findall("link")}
    names -= {compose.mount_link(side) for side in SIDES}
    assert not contacts_with(model, data, bodies_of(model, names))


@pytest.mark.parametrize(("variant", "hand"), [(variant, hand) for variant, hand in COMPOSED if hand in JOINTED_HANDS])
def test_couplings_hold_while_the_fingers_close(variant, hand):
    """Hold the robot, close each digit to 60% of its range, and step 1 s.

    The thumb does not swing across the palm, so no digit touches another, and each
    follower stays on its mimic line.
    """
    model = get_spec(variant, hand).compile()
    data = mujoco.MjData(model)
    joints = hand_joints(hand)
    targets = {}
    for a in range(model.nu):
        joint = model.actuator_trnid[a, 0]
        name = joint_name(model, joint)
        kp, kd = (5.0, 0.05) if name in joints else (200.0, 5.0)
        model.actuator_gainprm[a, 0] = kp
        model.actuator_biasprm[a, 1:3] = (-kp, -kd)
        if name in joints and "metacarpal" not in name:
            targets[joint] = data.ctrl[a] = 0.6 * model.jnt_range[joint, 1]
    for _ in range(round(1.0 / model.opt.timestep)):
        mujoco.mj_step(model, data)
    assert not any(warning.number for warning in data.warning)
    for joint, target in targets.items():
        assert data.qpos[model.jnt_qposadr[joint]] == pytest.approx(target, abs=0.02)
    for i in range(model.neq):
        follower, leader = (data.qpos[model.jnt_qposadr[j]] for j in (model.eq_obj1id[i], model.eq_obj2id[i]))
        assert follower == pytest.approx(model.eq_data[i, 0] + model.eq_data[i, 1] * leader, abs=5e-3)
    assert np.isfinite(data.qpos).all()


def test_unknown_hand_raises():
    with pytest.raises(ValueError, match="Unknown hand"):
        get_urdf_path("lite", "unknown_hand")


def test_variant_without_mount_frames_raises():
    with pytest.raises(ValueError, match="frame_left_hand_mount"):
        get_urdf_path("lite_biped", HANDS[0])
    with pytest.raises(ValueError, match="frame_left_hand_mount"):
        get_mjcf_path("lite_biped", HANDS[0])
