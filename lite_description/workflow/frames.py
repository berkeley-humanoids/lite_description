"""Check the mate connectors of an Onshape export, then turn the link frames parallel to the root.

The ``urdf`` stage calls ``apply`` for each variant. If the variant has ``cad/frames.json``:

1. Check each mate connector against the rules in docs/frames.md, in the reference pose. In an
   export, the link frame of each joint is its mate connector. The check skips a joint whose axis
   is not the z axis of its link frame, for example a joint that a person added to the URDF.
2. Turn each moving link frame about its origin, parallel to the root frame in the reference pose.

Joint zero stays the export pose. A link from a ``frame_*`` mate connector keeps its frame. The
keys of ``cad/frames.json`` are in docs/frames.md.
"""

from dataclasses import dataclass
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import numpy as np

from lite_description import robot_model

CONFIG = "frames.json"
# A mate connector that is more than this angle from the rules fails the check.
TOLERANCE = np.radians(0.5)
# The export prints 6 significant digits, so an axis component of 0 can be a few 1e-6. The turn sets
# each axis component below SNAP to 0.
SNAP = 1e-4
# Axis components closer than TIE are equal, so a 45 deg axis stays a tie after the export rounds it.
TIE = 1e-4
# The largest change that the solve can make to the reference_pose angles.
MAX_SOLVE_STEP = np.radians(10)
# If each link frame is less than PARALLEL from the root frame in the reference pose, the hub had the
# turn already. After the turn, the solve moves by about 1e-6 rad.
PARALLEL = 1e-5  # rad
MOVING = ("revolute", "continuous")


@dataclass
class Joint:
    name: str
    type: str
    parent: str
    child: str
    rotation: np.ndarray  # of the child link frame in the parent link frame, at joint zero
    position: np.ndarray
    axis: np.ndarray  # in the child link frame
    element: ET.Element


def rpy_matrix(rpy) -> np.ndarray:
    """Return the rotation matrix of a URDF roll, pitch and yaw: Rz(yaw) Ry(pitch) Rx(roll)."""
    (cr, cp, cy), (sr, sp, sy) = np.cos(rpy), np.sin(rpy)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def matrix_rpy(matrix: np.ndarray) -> np.ndarray:
    """Return the URDF roll, pitch and yaw of a rotation matrix."""
    pitch = np.arcsin(np.clip(-matrix[2, 0], -1.0, 1.0))
    if abs(matrix[2, 0]) < 1 - 1e-12:
        return np.array([np.arctan2(matrix[2, 1], matrix[2, 2]), pitch, np.arctan2(matrix[1, 0], matrix[0, 0])])
    return np.array([0.0, pitch, np.arctan2(-matrix[0, 1], matrix[1, 1])])


def rotation(axis, angle: float) -> np.ndarray:
    """Return the rotation matrix for ``angle`` about the unit vector ``axis``."""
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def numbers(text: str | None, default=(0.0, 0.0, 0.0)) -> np.ndarray:
    return np.array([float(value) for value in text.split()]) if text else np.array(default, float)


def text(values) -> str:
    """Format a vector for the URDF with 9 significant digits and no negative zero."""
    return " ".join("0" if abs(value) < 1e-12 else f"{value:.9g}" for value in values)


def read_origin(element: ET.Element) -> tuple[np.ndarray, np.ndarray]:
    origin = element.find("origin")
    if origin is None:
        return np.eye(3), np.zeros(3)
    return rpy_matrix(numbers(origin.get("rpy"))), numbers(origin.get("xyz"))


def write_origin(element: ET.Element, matrix: np.ndarray, position: np.ndarray) -> None:
    origin = element.find("origin")
    if origin is None:
        origin = ET.Element("origin")
        element.insert(0, origin)
    origin.set("xyz", text(position))
    origin.set("rpy", text(matrix_rpy(matrix)))


def read_joints(root: ET.Element) -> dict[str, Joint]:
    """Return {child link: the joint that moves it}."""
    joints = {}
    for element in root.findall("joint"):
        matrix, position = read_origin(element)
        axis = element.find("axis")
        joints[element.find("child").get("link")] = Joint(
            element.get("name"), element.get("type"), element.find("parent").get("link"),
            element.find("child").get("link"), matrix, position,
            numbers(axis.get("xyz") if axis is not None else None, (1.0, 0.0, 0.0)), element,
        )
    for joint in joints.values():
        if joint.type not in MOVING + ("fixed",):
            raise ValueError(f"Joint {joint.name} is {joint.type}. "
                             "frames.py supports only revolute, continuous and fixed joints.")
    return joints


def poses(root: ET.Element, angles: dict[str, float]) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """Return {link: (rotation, position)} in the root link frame, with the joints at ``angles``."""
    joints = read_joints(root)
    world = {robot_model.root_link(root): (np.eye(3), np.zeros(3))}

    def pose(link: str) -> tuple[np.ndarray, np.ndarray]:
        if link not in world:
            joint = joints[link]
            parent_rotation, parent_position = pose(joint.parent)
            turn = rotation(joint.axis, angles.get(joint.name, 0.0)) if joint.type in MOVING else np.eye(3)
            world[link] = (parent_rotation @ joint.rotation @ turn, parent_position + parent_rotation @ joint.position)
        return world[link]

    for element in root.findall("link"):
        pose(element.get("name"))
    return world


def load_config(robot_dir: Path) -> dict | None:
    path = robot_dir / "cad" / CONFIG
    return json.loads(path.read_text()) if path.exists() else None


def reference_pose(root: ET.Element, config: dict) -> dict[str, float]:
    """Return {joint: angle in rad} of the reference pose. Start from ``reference_pose``, then put
    the axis of each joint in ``reference_axes`` exactly on its direction."""
    joints = {joint.name: joint for joint in read_joints(root).values()}
    names = list(config.get("reference_pose", {}))
    unknown = [name for name in names + list(config.get("reference_axes", {})) if name not in joints]
    if unknown:
        raise ValueError(f"These joints of {CONFIG} are not in the URDF: {unknown}")
    start = np.radians([config["reference_pose"][name] for name in names])
    targets = {name: np.array(direction, float) / np.linalg.norm(direction)
               for name, direction in config.get("reference_axes", {}).items()}

    def residual(values: np.ndarray) -> np.ndarray:
        world = poses(root, dict(zip(names, values)))
        errors = [np.zeros(0)]
        for name, direction in targets.items():
            axis = world[joints[name].child][0] @ joints[name].axis
            # A reversed mate connector reverses the axis. The check reports it, so ignore the sign here.
            errors.append(axis * np.sign(axis @ direction) - direction)
        return np.concatenate(errors)

    values = start.copy()
    for _ in range(50):
        error = residual(values)
        if not targets or np.linalg.norm(error) < 1e-12:
            break
        jacobian = np.column_stack([(residual(values + step) - error) / 1e-7 for step in np.eye(len(values)) * 1e-7])
        values += np.linalg.lstsq(jacobian, -error, rcond=None)[0]
    # The export prints 6 significant digits, so the axes cannot meet the directions closer than this.
    if targets and np.abs(residual(values)).max() > 1e-5:
        raise ValueError(f"No reference pose puts the axes of {list(targets)} on their directions in {CONFIG}.")
    if len(values) and np.abs(values - start).max() > MAX_SOLVE_STEP:
        raise ValueError(f"The solved reference pose is more than 10 deg from reference_pose in {CONFIG}: "
                         f"{dict(zip(names, np.degrees(values).round(3)))}. Update reference_pose.")
    return dict(zip(names, values))


def positive(axis: np.ndarray) -> tuple[np.ndarray, int]:
    """Return the unit axis with its largest component positive, and the index of that component.
    If two components are equal, x wins, then y."""
    axis = axis / np.linalg.norm(axis)
    size = np.abs(axis)
    index = next(i for i in range(3) if size[i] >= size.max() - TIE)
    return axis * np.sign(axis[index]), index


def connector(axis: np.ndarray, limb: np.ndarray, after: np.ndarray | None = None) -> np.ndarray:
    """Return the world axes x, y and z, as columns, of the mate connector that the rules ask for.

    ``axis`` is the joint axis and ``limb`` is the limb direction, in the world in the reference
    pose. ``after`` is the axis of the next joint, for rule 4.
    """
    z, index = positive(axis)
    if after is not None:
        x = positive(after)[0]
        x = x - (x @ z) * z
        x /= np.linalg.norm(x)
        return np.column_stack([x, np.cross(z, x), z])
    if index == 0:
        y = limb - (limb @ z) * z
        if np.linalg.norm(y) < 0.1:  # The limb is along the roll axis, so y points left.
            y = np.array([0.0, 1.0, 0.0]) - z[1] * z
        y /= np.linalg.norm(y)
        return np.column_stack([np.cross(y, z), y, z])
    x = np.array([1.0, 0.0, 0.0]) - z[0] * z
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def limbs(root: ET.Element, world: dict) -> dict[str, np.ndarray]:
    """Return {joint: the signed world axis along its limb}, in the reference pose ``world``.

    The limb is the chain of moving joints without branches that holds the joint. Its direction is
    from the origin of its first joint to the origin of its last joint, rounded to a world axis. If
    the two origins are the same, the direction is from the root to the joint.
    """
    joints = read_joints(root)
    moved = {link for link, joint in joints.items() if joint.type in MOVING}
    kids = {}
    for link, joint in joints.items():
        if link in moved:
            kids.setdefault(joint.parent, []).append(link)
    out = {}
    for link in moved:
        first = last = link
        while first in moved and joints[first].parent in moved and len(kids[joints[first].parent]) == 1:
            first = joints[first].parent
        while len(kids.get(last, [])) == 1:
            last = kids[last][0]
        direction = world[last][1] - world[first][1]
        if np.linalg.norm(direction) < 1e-3:
            direction = world[link][1]
        index = int(np.argmax(np.abs(direction)))
        out[joints[link].name] = np.eye(3)[index] * np.sign(direction[index])
    return out


def intended_connectors(root: ET.Element, config: dict, angles: dict[str, float]) -> dict[str, np.ndarray]:
    """Return {joint: the world axes of its mate connector, as columns} in the pose ``angles``."""
    joints = read_joints(root)
    world = poses(root, angles)
    limb = limbs(root, world)
    patterns = [re.compile(pattern) for pattern in config.get("x_along_next", [])]
    out = {}
    for link, joint in joints.items():
        if joint.type not in MOVING:
            continue
        after = None
        if any(pattern.fullmatch(joint.name) for pattern in patterns):
            nexts = [kid for kid in joints.values() if kid.parent == link and kid.type in MOVING]
            if len(nexts) != 1:
                raise ValueError(f"{joint.name} is in x_along_next, but {len(nexts)} moving joints follow it, not 1.")
            after = world[nexts[0].child][0] @ nexts[0].axis
        out[joint.name] = connector(world[link][0] @ joint.axis, limb[joint.name], after)
    return out


def check_connectors(root: ET.Element, config: dict, angles: dict[str, float]) -> list[str]:
    """Return the change to make in the CAD for each mate connector that does not follow the rules
    in the reference pose ``angles``. Check only the joints whose axis is z."""
    world, connectors = poses(root, angles), intended_connectors(root, config, angles)
    problems = []
    for link, joint in read_joints(root).items():
        if joint.type not in MOVING or not np.array_equal(joint.axis, (0.0, 0.0, 1.0)):
            continue
        frame, intended = world[link][0], connectors[joint.name]
        reversed_ = frame[:, 2] @ intended[:, 2] < 0
        if reversed_:  # Turn the frame 180 deg about x to reverse z.
            frame = frame @ np.diag([1.0, -1.0, -1.0])
        z = frame[:, 2]
        turn = np.arctan2(np.cross(frame[:, 0], intended[:, 0]) @ z, frame[:, 0] @ intended[:, 0])
        turned = abs(turn) > TOLERANCE
        if reversed_ and turned:
            problems.append(f"{joint.name}: reverse the z axis of the mate connector, then turn it "
                            f"{np.degrees(turn):+.1f} deg about its z axis. This also reverses the joint.")
        elif reversed_:
            problems.append(f"{joint.name}: reverse the z axis of the mate connector. This also reverses the joint.")
        elif turned:
            problems.append(f"{joint.name}: turn the mate connector {np.degrees(turn):+.1f} deg about its z axis.")
    return problems


def snap(axis: np.ndarray) -> np.ndarray:
    """Return the unit ``axis`` with each component below SNAP set to 0."""
    axis = np.where(np.abs(axis) < SNAP, 0.0, axis)
    return axis / np.linalg.norm(axis)


def turn_frames(root: ET.Element, turns: dict[str, np.ndarray]) -> None:
    """Turn the frame of each link in ``turns`` about its origin, and keep the model in place.

    ``turns[link]`` has the axes of the new frame, as columns, in the old frame. Write the joint
    origins, joint axes, inertials, visuals and collisions in the new frames. Snap each joint axis.
    """
    turn = {element.get("name"): turns.get(element.get("name"), np.eye(3)) for element in root.findall("link")}
    for link, joint in read_joints(root).items():
        parent = turn[joint.parent]
        write_origin(joint.element, parent.T @ joint.rotation @ turn[link], parent.T @ joint.position)
        if joint.type in MOVING:
            joint.element.find("axis").set("xyz", text(snap(turn[link].T @ joint.axis)))
    for element in root.findall("link"):
        link_turn = turn[element.get("name")]
        if np.array_equal(link_turn, np.eye(3)):
            continue
        for item in element.findall("visual") + element.findall("collision"):
            matrix, position = read_origin(item)
            write_origin(item, link_turn.T @ matrix, link_turn.T @ position)
        inertial = element.find("inertial")
        if inertial is not None:
            # Keep the inertial frame parallel to the link frame. Turn the tensor instead.
            matrix, position = read_origin(inertial)
            tensor = inertial.find("inertia")
            keys = ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")
            ixx, ixy, ixz, iyy, iyz, izz = (float(tensor.get(key)) for key in keys)
            frame = link_turn.T @ matrix
            moments = frame @ np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]]) @ frame.T
            write_origin(inertial, np.eye(3), link_turn.T @ position)
            for key, (i, j) in zip(keys, ((0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2))):
                tensor.set(key, text([moments[i, j]]))


def normalize(root: ET.Element, angles: dict[str, float]) -> None:
    """Turn each moving link frame parallel to the root frame in the pose ``angles``."""
    world = poses(root, angles)
    turn_frames(root, {link: world[link][0].T for link, joint in read_joints(root).items() if joint.type in MOVING})


def misalignment(root: ET.Element, angles: dict[str, float]) -> float:
    """Return the largest angle in rad between a moving link frame and the root frame in ``angles``."""
    world = poses(root, angles)
    moved = [link for link, joint in read_joints(root).items() if joint.type in MOVING]
    # The Frobenius norm of R - I is 2 sqrt(2) sin(angle / 2). Near 0, it is more exact than the trace.
    return max((2 * np.arcsin(min(1.0, np.linalg.norm(world[link][0] - np.eye(3)) / (2 * np.sqrt(2))))
                for link in moved), default=0.0)


def apply(root: ET.Element, robot_dir: Path) -> None:
    """Check the mate connectors and turn the link frames of ``root`` if the variant has frames.json."""
    config = load_config(robot_dir)
    if config is None:
        return
    angles = reference_pose(root, config)
    if misalignment(root, angles) < PARALLEL:
        return
    problems = check_connectors(root, config, angles)
    if problems:
        raise ValueError(
            f"{len(problems)} mate connectors of {robot_dir.name} do not follow docs/frames.md. "
            "Fix them in the CAD, then export again:\n  " + "\n  ".join(problems)
        )
    normalize(root, angles)
