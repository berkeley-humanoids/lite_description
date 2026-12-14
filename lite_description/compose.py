"""Attach a hand to the wrists of a robot variant when the robot is loaded.

A variant that takes a hand has the link ``<side>_hand_mount`` at each wrist, from the mate
connector ``frame_<side>_hand_mount`` of its CAD. The URDF and the MJCF of each side of a
hand have that same frame as their root link. Thus an attachment joins the two trees at the
frame with the same name, and no robot file holds a copy of a hand.
"""

from pathlib import Path
import xml.etree.ElementTree as ET

SIDES = ("left", "right")


def mount_link(side: str) -> str:
    """Return the name of the mount frame at the ``side`` wrist."""
    return f"{side}_hand_mount"


def _composed_comment(paths: list[Path]) -> ET.Comment:
    return ET.Comment(f" Composed by lite_description from {', '.join(path.name for path in paths)}. ")


def _absolute_meshes(root: ET.Element, urdf_path: Path) -> None:
    for mesh in root.iter("mesh"):
        mesh.set("filename", str((urdf_path.parent / mesh.get("filename")).resolve()))


def compose_urdf(robot_urdf: Path, hand_urdfs: dict[str, Path], name: str) -> ET.Element:
    """Return the robot URDF with the hand URDF of each side under its mount frame.

    Args:
      robot_urdf: the URDF of the variant.
      hand_urdfs: {side: the URDF of that side of the hand}.
      name: the robot name of the result.

    Returns:
      The root of the URDF, with absolute mesh paths, so that it loads from any directory.

    Raises:
      ValueError: the robot has no mount frame, or the hand and the robot share a name.
    """
    root = ET.parse(robot_urdf).getroot()
    root.set("name", name)
    _absolute_meshes(root, robot_urdf)
    # URDF links and joints have separate names: lite has a link and a joint left_wrist_roll.
    names = {(element.tag, element.get("name")) for element in root if element.tag in ("link", "joint")}
    for side, hand_urdf in hand_urdfs.items():
        mount = mount_link(side)
        if ("link", mount) not in names:
            raise ValueError(
                f"{robot_urdf.name} has no {mount} link. Its CAD needs the mate connector frame_{mount}."
            )
        hand = ET.parse(hand_urdf).getroot()
        _absolute_meshes(hand, hand_urdf)
        children = {joint.find("child").get("link") for joint in hand.findall("joint")}
        roots = [link.get("name") for link in hand.findall("link") if link.get("name") not in children]
        if roots != [mount]:
            raise ValueError(f"The root link of {hand_urdf.name} is {roots}, not {mount}.")
        for element in hand:
            key = (element.tag, element.get("name"))
            if element.tag not in ("link", "joint") or key == ("link", mount):
                continue
            if key in names:
                raise ValueError(f"{hand_urdf.name} and {robot_urdf.name} both have a {element.tag} {key[1]!r}.")
            names.add(key)
            root.append(element)
    root.insert(0, _composed_comment([robot_urdf, *hand_urdfs.values()]))
    ET.indent(root, space="  ")
    return root


def _absolute_mjcf_meshes(root: ET.Element, mjcf_path: Path) -> None:
    compiler = root.find("compiler")
    mesh_dir = mjcf_path.parent / compiler.attrib.pop("meshdir", "")
    for mesh in root.iter("mesh"):
        mesh.set("file", str((mesh_dir / mesh.get("file")).resolve()))


def compose_mjcf(robot_mjcf: Path, hand_mjcfs: dict[str, Path], name: str) -> ET.Element:
    """Return the robot MJCF with the hand MJCF of each side in its mount frame.

    The bodies of each hand go into the mount body of the robot, and its meshes, contact
    excludes, joint equalities and actuators go into the sections of the robot, with their
    names unchanged. The hand takes the compiler and the options of the robot. With no
    hands, the result is the robot MJCF with absolute mesh paths.

    The hand is bolted to the robot link that carries the mount, so each hand body gets a
    contact exclude with that link.

    Args:
      robot_mjcf: the MJCF of the variant.
      hand_mjcfs: {side: the MJCF of that side of the hand}.
      name: the model name of the result.

    Returns:
      The root of the MJCF, with absolute mesh paths, so that it loads from any directory.

    Raises:
      ValueError: the robot has no mount frame.
    """
    root = ET.parse(robot_mjcf).getroot()
    root.set("model", name)
    _absolute_mjcf_meshes(root, robot_mjcf)
    # {body: the body that carries it}
    carriers = {child.get("name"): body.get("name") for body in root.iter("body") for child in body.findall("body")}
    for side, hand_mjcf in hand_mjcfs.items():
        mount = root.find(f".//body[@name='{mount_link(side)}']")
        if mount is None:
            raise ValueError(
                f"{robot_mjcf.name} has no {mount_link(side)} body. "
                f"Its CAD needs the mate connector frame_{mount_link(side)}."
            )
        hand = ET.parse(hand_mjcf).getroot()
        _absolute_mjcf_meshes(hand, hand_mjcf)
        hand_bodies = hand.find(f"worldbody/body[@name='{mount_link(side)}']").findall("body")
        mount.extend(hand_bodies)
        excludes = ET.Element("contact")
        for body in (body for top in hand_bodies for body in top.iter("body")):
            ET.SubElement(excludes, "exclude", {"body1": carriers[mount_link(side)], "body2": body.get("name")})
        sections = [hand.find("asset"), hand.find("contact"), excludes, hand.find("equality"), hand.find("actuator")]
        for section in (section for section in sections if section is not None):
            target = root.find(section.tag)
            if target is None:
                target = ET.SubElement(root, section.tag)
            target.extend(section)
    root.insert(0, _composed_comment([robot_mjcf, *hand_mjcfs.values()]))
    ET.indent(root, space="  ")
    return root
