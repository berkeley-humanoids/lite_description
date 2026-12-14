"""Fetch a hand, and generate the URDF, MJCF and xacro of each side.

A stock hand comes from the repository of its vendor. Git holds only the inputs of the hand,
in ``robots/hands/<hand>/``. A hand without a vendor repository also has its URDFs and meshes in
``robots/hands/<hand>/``:

  config.json            the vendor repository and commit (stock hands only), the URDF of each
                         side, the mount pose
  joint_properties.json  the armature, friction loss, effort limit and velocity limit of each joint
  colliders.json         the primitive colliders of each link
  physics.json           the contact excludes of each side

The stages write to an output directory, in this order:

  fetch  copy the URDF and meshes of each side from the vendor repository at the commit, or
         from robots/hands/<hand>/ -> urdf/<hand>_<side>.urdf, meshes/visual/, the vendor LICENSE
  urdf   finalize each URDF in place: the mount frame, the colliders, the frame inertials,
         the effort and velocity limits and the banner
  mjcf   URDF -> mjcf/<hand>_<side>.xml. This stage needs MuJoCo.
  xacro  URDFs -> xacro/<hand>.xacro, with one macro for each side

The root link of each side is the mount frame of the robot, ``<side>_hand_mount``. Thus the
hand attaches to a robot when the robot is loaded. See ``lite_description.compose``.

``lite_description.get_hand_dir`` runs the stages in the cache directory. The ament build runs
them in its build directory:

  python -m lite_description.workflow.hand revo2 build/hands/revo2
"""

import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
import urllib.request
import xml.etree.ElementTree as ET

from lite_description import HANDS, HANDS_DIR
from lite_description.compose import SIDES, mount_link

from lite_description import robot_model

from . import finalize_urdf, urdf_to_xacro

PACKAGE_DIR = Path(__file__).parents[1]
# The mass of a frame link, as onshape-to-robot writes it for a frame_ mate connector.
FRAME_MASS = "1e-9"
# The sources of the generated files. A change to one of them changes the output directory.
GENERATOR_FILES = ["compose.py", "robot_model.py", *(f"workflow/{name}.py" for name in
                                                       ("hand", "finalize_urdf", "urdf_to_mjcf", "urdf_to_xacro"))]


def cache_dir() -> Path:
    """Return ``$XDG_CACHE_HOME/lite_description``, or ``~/.cache/lite_description``."""
    return Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache") / "lite_description"


def stamp(hand: str) -> str:
    """Return a digest of the files in ``robots/hands/<hand>/`` and of the generator source files."""
    digest = hashlib.sha256()
    inputs = sorted(path for path in (HANDS_DIR / hand).rglob("*") if path.is_file())
    for path in [*inputs, *(PACKAGE_DIR / name for name in GENERATOR_FILES)]:
        digest.update(path.name.encode())
        digest.update(path.read_bytes())
    return digest.hexdigest()


def output_dir(hand: str) -> Path:
    """Return the cache directory of the generated files of ``hand``.

    The name of the directory is the stamp of the hand. Thus a change to the inputs or to the
    generator gives a new directory, and the files in it are never stale.
    """
    return cache_dir() / "hands" / hand / stamp(hand)[:16]


def urdf_path(out_dir: Path, hand: str, side: str) -> Path:
    return out_dir / "urdf" / f"{hand}_{side}.urdf"


def _config(hand: str, name: str) -> dict:
    return json.loads((HANDS_DIR / hand / name).read_text())


def _download(url: str, path: Path) -> None:
    try:
        with urllib.request.urlopen(url, timeout=60) as response:
            data = response.read()
    except OSError as error:
        raise RuntimeError(
            f"Cannot download {url}: {error}. The first use of a hand downloads its vendor files. Connect to the "
            f"network, or copy {cache_dir() / 'vendor'} from a computer that has the download."
        ) from error
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)


def _visual_meshes(root: ET.Element) -> list[ET.Element]:
    return [mesh for link in root.findall("link") for visual in link.findall("visual") for mesh in visual.iter("mesh")]


def _repository_path(mesh: ET.Element) -> str:
    """Return the path of a mesh in the source directory. A mesh is package://<package>/<path>."""
    return mesh.get("filename").removeprefix("package://").split("/", 1)[1]


def vendor_dir(hand: str) -> Path:
    """Return the directory of the vendor files of ``hand``, and download the files on first use.

    The directory holds the URDF of each side, the visual meshes of the URDFs and the license,
    at their paths in the vendor repository. The files of a commit do not change, so this
    function downloads them once for each commit. The download goes to a temporary directory,
    which this function renames when the download is complete. Thus a process never reads a
    partial download.
    """
    config = _config(hand, "config.json")
    target = cache_dir() / "vendor" / config["repository"] / config["commit"]
    if target.is_dir():
        return target
    base = f"https://raw.githubusercontent.com/{config['repository']}/{config['commit']}/"
    print(f"Downloading the {hand} hand from github.com/{config['repository']} at {config['commit'][:12]}.",
          file=sys.stderr)
    target.parent.mkdir(parents=True, exist_ok=True)
    partial = Path(tempfile.mkdtemp(dir=target.parent, prefix=".download-"))
    try:
        for side in SIDES:
            _download(base + config["urdf"][side], partial / config["urdf"][side])
            root = ET.parse(partial / config["urdf"][side]).getroot()
            for source in sorted({_repository_path(mesh) for mesh in _visual_meshes(root)}):
                if not (partial / source).exists():
                    _download(base + source, partial / source)
        _download(base + config["license"], partial / config["license"])
        try:
            partial.rename(target)
        except OSError:
            # Another process finished the same download first.
            if not target.is_dir():
                raise
    finally:
        shutil.rmtree(partial, ignore_errors=True)
    return target


def source_dir(hand: str) -> Path:
    """Return the directory of the source files of ``hand``: the vendor files, or ``robots/hands/<hand>/``."""
    if "repository" in _config(hand, "config.json"):
        return vendor_dir(hand)
    return HANDS_DIR / hand


def fetch(hand: str, out_dir: Path) -> list[Path]:
    """Copy the URDF of each side, its visual meshes and the vendor license to ``out_dir``.

    The urdf stage replaces the collision meshes of the vendor with primitives, so this stage
    removes them. Each mesh keeps its file name, with a lowercase ``.stl``.
    """
    vendor = source_dir(hand)
    config = _config(hand, "config.json")
    visual_dir = out_dir / "meshes" / "visual"
    shutil.rmtree(visual_dir, ignore_errors=True)
    visual_dir.mkdir(parents=True)
    written = []
    for side in SIDES:
        root = ET.parse(vendor / config["urdf"][side]).getroot()
        for link in root.findall("link"):
            for collision in link.findall("collision"):
                link.remove(collision)
        for mesh in root.iter("mesh"):
            source = _repository_path(mesh)
            name = f"{Path(source).stem}.stl"
            shutil.copyfile(vendor / source, visual_dir / name)
            mesh.set("filename", f"../meshes/visual/{name}")
        path = urdf_path(out_dir, hand, side)
        path.parent.mkdir(exist_ok=True)
        ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
        written.append(path)
    if "license" not in config:
        return [*written, visual_dir]
    shutil.copyfile(vendor / config["license"], out_dir / "LICENSE")
    return [*written, visual_dir, out_dir / "LICENSE"]


def _frame_inertial() -> ET.Element:
    inertial = ET.Element("inertial")
    ET.SubElement(inertial, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
    ET.SubElement(inertial, "mass", {"value": FRAME_MASS})
    ET.SubElement(inertial, "inertia", {key: "0" for key in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")})
    return inertial


def _numbers(values: list[float]) -> str:
    return " ".join(str(value) for value in values)


def banner(hand: str) -> str:
    """Return the text of the banner comment at the top of each generated file of ``hand``."""
    config = _config(hand, "config.json")
    if "repository" in config:
        source = f"github.com/{config['repository']} at {config['commit'][:12]}"
    else:
        source = f"lite_description/robots/hands/{hand}"
    # An XML comment cannot contain "--".
    return f" GENERATED by lite_description.workflow.hand from {source}. Do not edit by hand. "


def set_mount(root: ET.Element, side: str, hand: str, pose: dict) -> None:
    """Make the mount frame the root link, and put the hand's base link at ``pose`` in it.

    The fetched URDF has the base link as its root. If the URDF already has the mount frame,
    only the pose changes.
    """
    mount, joint_name = mount_link(side), f"{side}_{hand}_mount"
    base = robot_model.root_link(root)
    if base != mount:
        link = ET.Element("link", {"name": mount})
        link.append(_frame_inertial())
        joint = ET.Element("joint", {"name": joint_name, "type": "fixed"})
        ET.SubElement(joint, "origin")
        ET.SubElement(joint, "parent", {"link": mount})
        ET.SubElement(joint, "child", {"link": base})
        root.insert(0, link)
        root.insert(1, joint)
    joint = root.find(f"joint[@name='{joint_name}']")
    joint.find("origin").attrib.update({"xyz": _numbers(pose["xyz"]), "rpy": _numbers(pose["rpy"])})


def set_colliders(root: ET.Element, colliders: dict) -> None:
    """Replace the colliders of each link with the primitives of ``colliders.json``.

    A ``cylinder`` entry is ``[radius, length]``. The mjcf stage makes each cylinder a capsule
    with the same radius, and ``length`` between the centers of its two caps.
    """
    for link in root.findall("link"):
        for collision in link.findall("collision"):
            link.remove(collision)
        for shape in colliders.get(link.get("name"), []):
            collision = ET.SubElement(link, "collision")
            ET.SubElement(collision, "origin", {"xyz": _numbers(shape["xyz"]), "rpy": _numbers(shape["rpy"])})
            geometry = ET.SubElement(collision, "geometry")
            if "box" in shape:
                ET.SubElement(geometry, "box", {"size": _numbers(shape["box"])})
            else:
                radius, length = shape["cylinder"]
                ET.SubElement(geometry, "cylinder", {"radius": str(radius), "length": str(length)})


def finalize(hand: str, out_dir: Path) -> list[Path]:
    """Finalize ``urdf/<hand>_<side>.urdf`` of each side in place."""
    config = _config(hand, "config.json")
    joint_properties = _config(hand, "joint_properties.json")
    colliders = _config(hand, "colliders.json")
    written = []
    for side in SIDES:
        path = urdf_path(out_dir, hand, side)
        tree = robot_model.parse(path)
        root = tree.getroot()
        root.set("name", f"{hand}_{side}")
        set_mount(root, side, hand, config["mount"][side])
        set_colliders(root, colliders)
        for link in root.findall("link"):
            # A frame link of the vendor, such as a fingertip, has no inertial.
            if link.find("inertial") is None:
                link.insert(0, _frame_inertial())
            # urdfdom keys materials by name, so each link gets a material with its own name.
            for material in link.iter("material"):
                if not material.get("name"):
                    material.set("name", f"{link.get('name')}_material")
        finalize_urdf.set_limits(root, joint_properties)
        robot_model.set_banner(root, banner(hand))
        ET.indent(tree, space="  ")
        tree.write(path, encoding="utf-8", xml_declaration=True)
        written.append(path)
    return written


def mjcf(hand: str, out_dir: Path) -> list[Path]:
    """Write ``mjcf/<hand>_<side>.xml`` of each side, with the contact excludes of ``physics.json``.

    The MJCF has no ``<option>``, because the hand takes the options of the robot.
    """
    from . import urdf_to_mjcf  # This import needs MuJoCo, which only this stage uses.

    joint_properties = _config(hand, "joint_properties.json")
    exclude = _config(hand, "physics.json")["exclude"]
    written = []
    for side in SIDES:
        # The MJCF of a side has only the bodies of that side.
        physics = {"exclude": [pair for pair in exclude if all(body.startswith(f"{side}_") for body in pair)]}
        root = urdf_to_mjcf.build(
            urdf_path(out_dir, hand, side), out_dir / "meshes" / "visual", joint_properties, physics, banner(hand),
        )
        written.append(urdf_to_mjcf.write(root, out_dir / "mjcf" / f"{hand}_{side}.xml"))
    return written


def xacro(hand: str, out_dir: Path) -> list[Path]:
    """Write ``xacro/<hand>.xacro``, with the macro ``<hand>_<side>`` for each side."""
    roots = {side: robot_model.parse(urdf_path(out_dir, hand, side)).getroot() for side in SIDES}
    path = out_dir / "xacro" / f"{hand}.xacro"
    path.parent.mkdir(exist_ok=True)
    path.write_text(urdf_to_xacro.build_hand_xacro(roots, hand, banner(hand)))
    return [path]


STAGES = {"fetch": fetch, "urdf": finalize, "mjcf": mjcf, "xacro": xacro}


def has_mujoco() -> bool:
    return importlib.util.find_spec("mujoco") is not None


def default_stages() -> list[str]:
    """Return all stages, without the mjcf stage if MuJoCo is not installed."""
    return ["fetch", "urdf", "xacro", *(["mjcf"] if has_mujoco() else [])]


def generate(hand: str, out_dir: Path, stages: list[str]) -> list[Path]:
    """Run ``stages`` of ``hand`` in order, and write the files to ``out_dir``."""
    out_dir.mkdir(parents=True, exist_ok=True)
    written = []
    for stage in stages:
        written += STAGES[stage](hand, out_dir)
    return written


def ensure(hand: str, mjcf_needed: bool) -> Path:
    """Return ``output_dir(hand)``, and generate its files first if the directory is missing.

    The stages run in a temporary directory, which is renamed when all stages are done. Thus a
    process never reads a partial directory.

    Args:
      hand: The name of a directory in ``robots/hands/``.
      mjcf_needed: If true, the MJCF must be in the directory. If MuJoCo is installed, the
        MJCF is generated in any case. A directory has no MJCF if MuJoCo was not installed
        when the directory was generated.

    Raises:
      RuntimeError: A download failed.
      ModuleNotFoundError: ``mjcf_needed`` is true, and MuJoCo is not installed.
    """
    out_dir = output_dir(hand)
    if not out_dir.is_dir():
        out_dir.parent.mkdir(parents=True, exist_ok=True)
        partial = Path(tempfile.mkdtemp(dir=out_dir.parent, prefix=".generate-"))
        try:
            generate(hand, partial, default_stages())
            try:
                partial.rename(out_dir)
            except OSError:
                # Another process finished the same directory first.
                if not out_dir.is_dir():
                    raise
        finally:
            shutil.rmtree(partial, ignore_errors=True)
    has_mjcf = all((out_dir / "mjcf" / f"{hand}_{side}.xml").is_file() for side in SIDES)
    if not has_mjcf and (mjcf_needed or has_mujoco()):
        mjcf(hand, out_dir)
    return out_dir


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Fetch a hand and generate its files in a directory.")
    parser.add_argument("hand", choices=HANDS)
    parser.add_argument("out_dir", type=Path, help="The directory to write to, such as the build directory of ament.")
    args = parser.parse_args(argv)
    for path in generate(args.hand, args.out_dir, default_stages()):
        print(f"wrote {path}")


if __name__ == "__main__":
    main()
