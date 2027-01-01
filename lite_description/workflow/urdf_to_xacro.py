"""Generate the ROS 2 xacro of a robot from its URDF hub and ``cad/ros2_control.json``.

The three files in ``xacro/`` split as in ros2_control_demos:

* ``<robot>.description.xacro``: the hub kinematics in a macro, under a massless
  ``base_link``, with ``${mesh_root}`` mesh paths.
* ``<robot>.ros2_control.xacro``: the hardware macros. These are the joint macros, a
  macro for each joint group, the block macros of the backends, and a top macro that
  selects a backend.
* ``<robot>.urdf.xacro``: the assembly, which declares the args and calls the two macros.
  A variant with a mount frame at each wrist also has the ``hand`` arg, which attaches
  ``robots/hands/<hand>/xacro/<hand>.xacro``.

A variant without ``ros2_control.json`` gets no hardware file. The backend switches follow
the Universal Robots description: one boolean for each backend that is not the real
hardware, and the real hardware when both are false. The switches select the
``<hardware>`` plugin only. The position limits come from the URDF.

Each ``${...}`` below is a xacro expression, written ``${{...}}`` in an f-string.
"""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from lite_description import compose, robot_model

PACKAGE = "lite_description"
XACRO_NS = "http://www.ros.org/wiki/xacro"

# Backend-switch args. Both false selects real hardware.
MOCK_ARG = "use_mock_hardware"
SIM_ARG = "sim_mujoco"

# State interfaces of an IMU, in the order imu_sensor_broadcaster expects.
IMU_STATE_INTERFACES = (
    "orientation.x", "orientation.y", "orientation.z", "orientation.w",
    "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
    "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z",
)

MAX_LINE = 100


def _banner(robot: str) -> str:
    """Return the generated-asset banner as a literal XML comment."""
    return f"<!--{robot_model.autogen_comment(robot)}-->"


def _pack(tokens: list[str], indent: str) -> str:
    """Join tokens into ``MAX_LINE``-wide lines, hanging-indented by ``indent``.

    The budget leaves two columns for the tag's closing ``">`` or ``/>``.
    """
    lines: list[list[str]] = [[]]
    for token in tokens:
        if lines[-1] and len(indent) + len(" ".join(lines[-1] + [token])) > MAX_LINE - 2:
            lines.append([])
        lines[-1].append(token)
    return ("\n" + indent).join(" ".join(line) for line in lines)


def _macro_open(name: str, params: list[str]) -> str:
    """Return a ``<xacro:macro>`` opening tag, wrapping a long parameter list."""
    head = f'  <xacro:macro name="{name}"'
    if not params:
        return f"{head}>"
    single = f'{head} params="{" ".join(params)}">'
    if len(single) <= MAX_LINE:
        return single
    # Wrapped form puts params= under name=, and its continuations under the open quote.
    head_indent = " " * len("  <xacro:macro ")
    body_indent = head_indent + " " * len('params="')
    return f'{head}\n{head_indent}params="{_pack(params, body_indent)}">'


def _sensor_element(name: str, indent: str) -> str:
    """Return a ros2_control ``<sensor>`` carrying the IMU state interfaces."""
    interfaces = "\n".join(
        f'{indent}  <state_interface name="{n}"/>' for n in IMU_STATE_INTERFACES
    )
    return f'{indent}<sensor name="{name}">\n{interfaces}\n{indent}</sensor>'


# ---------------------------------------------------------------------------
# Description macro (model kinematics)
# ---------------------------------------------------------------------------


def build_description_xacro(root: ET.Element, robot: str) -> str:
    """Return the description xacro: the hub kinematics in a macro, under ``base_link``.

    KDL and robot_state_publisher need a root link without inertia, and the CAD root link
    has inertia. Thus a massless ``base_link`` holds the CAD root link through a fixed joint.
    """
    child = robot_model.root_link(root)
    robot_model.rewrite_mesh_filenames(root, lambda name: f"${{mesh_root}}/{name}")
    joint = ET.Element("joint", {"name": f"base_link_to_{child}", "type": "fixed"})
    ET.SubElement(joint, "parent", {"link": "base_link"})
    ET.SubElement(joint, "child", {"link": child})
    ET.SubElement(joint, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})

    ET.register_namespace("xacro", XACRO_NS)
    robot_element = ET.Element("robot")
    macro = ET.SubElement(
        robot_element,
        f"{{{XACRO_NS}}}macro",
        {"name": f"{robot}_description", "params": f"mesh_root:=package://{PACKAGE}/robots/{robot}/meshes/visual"},
    )
    macro.extend([ET.Element("link", {"name": "base_link"}), joint, *root])
    ET.indent(robot_element, space="  ")
    return f'<?xml version="1.0"?>\n{_banner(robot)}\n{ET.tostring(robot_element, encoding="unicode")}\n'


def build_hand_xacro(roots: dict[str, ET.Element], hand: str, banner: str) -> str:
    """Return the xacro of a hand: the macro ``<hand>_<side>`` for each side.

    The root link of each side is the mount frame of the robot, so each macro leaves that link
    out. The first joint of the macro attaches the hand to the mount frame of the robot.
    ``banner`` is the text of the comment at the top of the file.
    """
    ET.register_namespace("xacro", XACRO_NS)
    robot_element = ET.Element("robot")
    for side, root in roots.items():
        robot_model.rewrite_mesh_filenames(root, lambda name: f"${{mesh_root}}/{name}")
        macro = ET.SubElement(
            robot_element,
            f"{{{XACRO_NS}}}macro",
            {"name": f"{hand}_{side}", "params": f"mesh_root:=package://{PACKAGE}/robots/hands/{hand}/meshes/visual"},
        )
        mount = compose.mount_link(side)
        # A comment has a function as its tag.
        elements = [element for element in root if isinstance(element.tag, str)]
        macro.extend(element for element in elements if (element.tag, element.get("name")) != ("link", mount))
    ET.indent(robot_element, space="  ")
    return f'<?xml version="1.0"?>\n<!--{banner}-->\n{ET.tostring(robot_element, encoding="unicode")}\n'


# ---------------------------------------------------------------------------
# ros2_control macros
# ---------------------------------------------------------------------------


def _joint_macro(robot: str, command: list[str], state: list[str], firmware_gains: dict) -> str:
    """Return the joint macro."""
    lines = [f'      <command_interface name="{n}"/>' for n in command]
    lines += [f'      <state_interface name="{n}"/>' for n in state]
    interfaces = "\n".join(lines)
    hardware = ("can_id", "model", "direction",
                "lower_limit", "upper_limit", "torque_limit", "current_limit",
                *(next(iter(firmware_gains.values())) if firmware_gains else ()))
    header = f"""  <!-- One joint: {len(command)} command + {len(state)} state interfaces (MIT mode).
       The params are read by humanoid_devices_robstride. The mock and MuJoCo backends
       ignore params they do not know, so this one macro serves all three. -->"""
    body = "\n".join(f'      <param name="{param}">${{{param}}}</param>' for param in hardware)
    return f"""{header}
{_macro_open(f"{robot}_joint", ["name", *hardware])}
    <joint name="${{name}}">
{interfaces}
{body}
    </joint>
  </xacro:macro>"""


def _joint_call(robot: str, joint: dict, limits: dict, firmware_gains: dict) -> str:
    """Return one joint-macro instantiation, with position limits taken from the URDF."""
    limit = limits[joint["name"]]
    attributes = [
        f'name="{joint["name"]}"',
        f'can_id="{joint["can_id"]}"',
        f'model="{joint["model"]}"',
        f'direction="{joint["direction"]}"',
        f'lower_limit="{limit["lower"]}"',
        f'upper_limit="{limit["upper"]}"',
        f'torque_limit="{joint["torque_limit"]}"',
        f'current_limit="{joint["current_limit"]}"',
    ]
    if firmware_gains:
        attributes += [f'{param}="{gain}"' for param, gain in firmware_gains[joint["model"]].items()]
    head = f"    <xacro:{robot}_joint "
    return f"{head}{_pack(attributes, ' ' * len(head))}/>"


def _group_macro(robot: str, group: str, joints: list[dict], limits: dict, firmware_gains: dict) -> str:
    """Return the macro that instantiates every joint of one group."""
    calls = "\n".join(_joint_call(robot, joint, limits, firmware_gains) for joint in joints)
    return f"""{_macro_open(f"{robot}_{group}_joints", [])}
{calls}
  </xacro:macro>"""


def _combined_macro(robot: str, groups: list[dict], backends: dict, imu: dict | None) -> str:
    """Return the mock and MuJoCo macro: one block per bus, named as the real one."""
    blocks = []
    for group in groups:
        # Only mock declares the safety gpio. The real backend exports the two interfaces
        # from export_unlisted_state_interface_descriptions(). MujocoSystem overrides the
        # by-value export_state_interfaces(), which skips the gpio handling of the base
        # class, so MujocoSystem would never export them.
        safety = (
            f'\n      <xacro:unless value="${{{SIM_ARG}}}">\n'
            f'        <gpio name="{group["block_name"]}">\n'
            f'          <state_interface name="safety_level"/>\n'
            f'          <state_interface name="safety_flags"/>\n'
            f'        </gpio>\n'
            f'      </xacro:unless>'
        )
        blocks.append(f"""    <ros2_control name="{group["block_name"]}" type="system">
      <hardware>
        <xacro:if value="${{{SIM_ARG}}}">
          <plugin>{backends["sim"]}</plugin>
        </xacro:if>
        <xacro:unless value="${{{SIM_ARG}}}">
          <plugin>{backends["mock"]}</plugin>
        </xacro:unless>
      </hardware>
      <xacro:{robot}_{group["name"]}_joints/>{safety}
    </ros2_control>""")
    if imu:
        # The real backend has a sensor component for the IMU, so sim has one with the
        # same name. Mock has no source for the IMU.
        blocks.append(
            f'    <xacro:if value="${{{SIM_ARG}}}">\n'
            f'      <ros2_control name="{imu["real_block_name"]}" type="sensor">\n'
            f'        <hardware>\n'
            f'          <plugin>{backends["sim"]}</plugin>\n'
            f'        </hardware>\n'
            f'{_sensor_element(imu["name"], "        ")}\n'
            f'      </ros2_control>\n'
            f'    </xacro:if>')
    body = "\n".join(blocks)
    return f"""  <!-- Mock and MuJoCo backends. One block per bus, carrying the same component
       names as the real backend, so anything keyed by component name means the
       same thing on every backend: a controller's safety_components, the
       hardware_spawner, the manager's hardware_components_initial_state. -->
{_macro_open(f"{robot}_ros2_control_combined", [SIM_ARG])}
{body}
  </xacro:macro>"""


def _real_macro(
    robot: str, groups: list[dict], params: list[str], backends: dict, imu: dict | None,
    hardware_params: dict
) -> str:
    """Return the real-hardware macro: one ``<ros2_control>`` block per CAN bus."""
    blocks = []
    constants = "".join(f'\n        <param name="{k}">{v}</param>' for k, v in hardware_params.items())
    for group in groups:
        blocks.append(f"""    <ros2_control name="{group["block_name"]}" type="system">
      <hardware>
        <plugin>{backends["real"]}</plugin>
        <param name="can_interface">${{{group["can_interface_arg"]}}}</param>
        <param name="calibration_file">${{calibration_file}}</param>{constants}
      </hardware>
      <xacro:{robot}_{group["name"]}_joints/>
    </ros2_control>""")
    if imu:
        blocks.append(f"""    <ros2_control name="{imu["real_block_name"]}" type="sensor">
      <hardware>
        <plugin>{imu["real_plugin"]}</plugin>
        <param name="port">${{imu_port}}</param>
        <param name="mount_rpy">${{imu_mount_rpy}}</param>
      </hardware>
{_sensor_element(imu["name"], "      ")}
    </ros2_control>""")
    body = "\n".join(blocks)
    return f"""  <!-- Real hardware: one <ros2_control> block per CAN bus. The controller_manager
       runs them concurrently and exposes a single flat joint list to controllers. -->
{_macro_open(f"{robot}_ros2_control_real", params)}
{body}
  </xacro:macro>"""


def _top_macro(robot: str, args: list[str], real_params: list[str]) -> str:
    """Return the top macro dispatching to the combined or the real block."""
    forwarded = "\n".join(f'        {arg}="${{{arg}}}"' for arg in real_params)
    return f"""  <!-- Backend dispatch, following the Universal Robots description convention: one
       boolean per non-real backend, real hardware as the fallback when both are false.
       {SIM_ARG} wins over {MOCK_ARG}. -->
{_macro_open(f"{robot}_ros2_control", args)}
    <xacro:if value="${{{SIM_ARG} or {MOCK_ARG}}}">
      <xacro:{robot}_ros2_control_combined {SIM_ARG}="${{{SIM_ARG}}}"/>
    </xacro:if>
    <xacro:unless value="${{{SIM_ARG} or {MOCK_ARG}}}">
      <xacro:{robot}_ros2_control_real
{forwarded}/>
    </xacro:unless>
  </xacro:macro>"""


def build_ros2_control_xacro(robot: str, ros2_control: dict, limits: dict) -> str:
    """Return the hardware xacro: joint macros, group macros and the three block macros."""
    joints_by_group: dict[str, list[dict]] = {}
    for joint in ros2_control["joints"]:
        joints_by_group.setdefault(joint["group"], []).append(joint)

    command = ros2_control["interfaces"]["command"]
    state = ros2_control["interfaces"]["state"]
    groups = ros2_control["groups"]
    imu = ros2_control.get("imu")
    firmware_gains = ros2_control.get("firmware_gains", {})
    args = list(ros2_control["args"])
    # The real macro takes every arg except the backend switches, which only the top
    # macro reads. An arg a robot does not have (imu_port, imu_mount_rpy) is absent
    # everywhere, so ros2_control.json's `args` is the single source for both lists.
    real_params = [a for a in args if a not in (MOCK_ARG, SIM_ARG)]

    parts = [_joint_macro(robot, command, state, firmware_gains)]
    parts += [
        _group_macro(robot, group["name"], joints_by_group[group["name"]], limits, firmware_gains)
        for group in groups
    ]
    parts += [
        _combined_macro(robot, groups, ros2_control["backends"], imu),
        _real_macro(robot, groups, real_params, ros2_control["backends"], imu,
                    ros2_control.get("hardware_params", {})),
        _top_macro(robot, args, real_params),
    ]

    body = "\n\n".join(parts)
    return (
        f'<?xml version="1.0"?>\n{_banner(robot)}\n'
        f'<robot xmlns:xacro="{XACRO_NS}">\n\n{body}\n\n</robot>\n'
    )


# ---------------------------------------------------------------------------
# Top assembly
# ---------------------------------------------------------------------------


# The hand arg: "none", or the name of a directory under robots/hands/.
HAND_ARG = "hand"


def build_assembly_xacro(robot: str, ros2_control: dict | None, takes_hand: bool) -> str:
    """Return the assembly xacro. Without a ros2_control spec it emits the model alone.

    With ``takes_hand``, the ``hand`` arg selects the hand that the assembly attaches to the
    mount frames. The default, ``none``, attaches no hand.
    """
    args = dict(ros2_control["args"]) if ros2_control else {}
    if takes_hand:
        args[HAND_ARG] = "none"
    declarations = "".join(f'  <xacro:arg name="{k}" default="{v}"/>\n' for k, v in args.items())
    includes = f'  <xacro:include filename="$(find {PACKAGE})/robots/{robot}/xacro/{robot}.description.xacro"/>'
    if ros2_control:
        includes += f'\n  <xacro:include filename="$(find {PACKAGE})/robots/{robot}/xacro/{robot}.ros2_control.xacro"/>'
    calls = f"  <xacro:{robot}_description/>"
    if takes_hand:
        selected = f"${{{HAND_ARG} != 'none'}}"
        hand_xacro = f"$(find {PACKAGE})/robots/hands/${{{HAND_ARG}}}/xacro/${{{HAND_ARG}}}.xacro"
        includes = (
            f'  <xacro:property name="{HAND_ARG}" value="$(arg {HAND_ARG})"/>\n{includes}\n'
            f'  <xacro:if value="{selected}">\n'
            f'    <xacro:include filename="{hand_xacro}"/>\n'
            f'  </xacro:if>'
        )
        hand_calls = "\n".join(f'    <xacro:call macro="${{{HAND_ARG}}}_{side}"/>' for side in compose.SIDES)
        calls += f'\n  <xacro:if value="{selected}">\n{hand_calls}\n  </xacro:if>'
    if ros2_control:
        forwarded = "\n".join(f'    {arg}="$(arg {arg})"' for arg in ros2_control["args"])
        calls += f"\n\n  <xacro:{robot}_ros2_control\n{forwarded}/>"
    return f"""<?xml version="1.0"?>
{_banner(robot)}
<robot xmlns:xacro="{XACRO_NS}" name="{robot}">
{declarations}
{includes}

{calls}
</robot>
"""


# ---------------------------------------------------------------------------
# Driver
# ---------------------------------------------------------------------------


def build(robot_dir: Path) -> dict[str, str]:
    """Return the xacro files of a robot as {file name: text}."""
    robot = robot_dir.name
    root = robot_model.parse(robot_dir / "urdf" / f"{robot}.urdf").getroot()
    ros2_control_path = robot_dir / "cad" / "ros2_control.json"
    ros2_control = json.loads(ros2_control_path.read_text()) if ros2_control_path.exists() else None
    links = {link.get("name") for link in root.findall("link")}
    takes_hand = all(compose.mount_link(side) in links for side in compose.SIDES)
    files = {
        f"{robot}.description.xacro": build_description_xacro(root, robot),
        f"{robot}.urdf.xacro": build_assembly_xacro(robot, ros2_control, takes_hand),
    }
    if ros2_control is not None:
        files[f"{robot}.ros2_control.xacro"] = build_ros2_control_xacro(
            robot, ros2_control, robot_model.joint_limits(root))
    return files


def generate(robot_dir: Path) -> list[Path]:
    """Write the xacro files of a robot."""
    xacro_dir = robot_dir / "xacro"
    xacro_dir.mkdir(exist_ok=True)
    written = []
    for name, text in build(robot_dir).items():
        (xacro_dir / name).write_text(text)
        written.append(xacro_dir / name)
    return written


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Generate the ROS 2 xacro of a robot from its URDF hub.")
    parser.add_argument("robot", help="Variant name, under lite_description/robots/.")
    args = parser.parse_args(argv)
    for path in generate(robot_model.resolve_robot_dir(args.robot)):
        print(f"Wrote {path}")


if __name__ == "__main__":
    main()
