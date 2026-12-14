"""Finalize the URDF hub in place: the link frames, effort and velocity limits, mesh paths and the banner.

If the variant has ``cad/frames.json``, ``frames.apply`` checks the mate connectors and turns the
link frames. See docs/frames.md.

The hub has no ``base_link``, because only ROS and KDL need it. Thus this stage is
idempotent, and the MJCF has the CAD root link as its root. The description xacro adds
``base_link``.
"""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from lite_description import robot_model

from . import frames


def set_limits(root: ET.Element, joint_properties: dict) -> None:
    """Set the effort limit and the velocity limit of each joint from joint_properties.json.

    The Onshape export sets each effort limit and each velocity limit to 100. A joint whose
    motor has no spec table keeps the velocity limit of the export.
    """
    for joint in root.findall("joint"):
        if joint.get("type") != "fixed":
            name, limit = joint.get("name"), joint.find("limit")
            effort = robot_model.joint_property(name, joint_properties, "effort_limit")
            limit.set("effort", str(effort))
            velocity = robot_model.joint_property(name, joint_properties, "velocity_limit", None)
            if velocity is not None:
                limit.set("velocity", str(velocity))


def generate(robot_dir: Path) -> list[Path]:
    """Finalize ``urdf/<robot>.urdf`` in place."""
    robot = robot_dir.name
    hub = robot_dir / "urdf" / f"{robot}.urdf"
    joint_properties = json.loads((robot_dir / "cad" / "joint_properties.json").read_text())
    tree = robot_model.parse(hub)
    root = tree.getroot()
    frames.apply(root, robot_dir)
    set_limits(root, joint_properties)
    robot_model.rewrite_mesh_filenames(root, lambda name: f"../meshes/visual/{name}")
    robot_model.set_banner(root, robot_model.autogen_comment(robot))

    ET.indent(tree, space="  ")
    tree.write(hub, encoding="utf-8", xml_declaration=True)
    return [hub]


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Finalize the URDF hub of a robot in place.")
    parser.add_argument("robot", help="Variant name, under lite_description/robots/.")
    args = parser.parse_args(argv)
    for path in generate(robot_model.resolve_robot_dir(args.robot)):
        print(f"Wrote {path}")


if __name__ == "__main__":
    main()
