"""Paths to the generated Lite robot descriptions, and the attachment of a hand to a robot.

Each robot path names a file inside the installed package. A URDF or MJCF reaches its meshes
by a path relative to its own directory, so open the file where it lies instead of copying it
out. The generated hand files are not in the package: the first use of a hand fetches it,
from its vendor for a stock hand, and generates its files in the cache directory. A robot with a hand is written to the cache
directory too, with absolute mesh paths.
"""

import os
from pathlib import Path
import xml.etree.ElementTree as ET

from lite_description import compose

ROBOTS_DIR = Path(__file__).parent / "robots"
VARIANTS = tuple(sorted(path.name for path in ROBOTS_DIR.iterdir() if path.is_dir()))
# The inputs of each hand. The generated files are in the cache directory.
HANDS_DIR = Path(__file__).parent / "hands"
HANDS = tuple(sorted(path.parent.name for path in HANDS_DIR.glob("*/config.json")))

__all__ = [
    "HANDS", "HANDS_DIR", "ROBOTS_DIR", "VARIANTS",
    "get_foot_hull_path", "get_hand_dir", "get_mjcf_path", "get_spec", "get_urdf_path",
]


def get_urdf_path(variant: str, hand: str | None = None) -> Path:
    """Return the flat URDF of ``variant``, for Isaac Lab and other URDF consumers.

    With ``hand``, each call writes the URDF of the variant with that hand at both wrists to
    ``<cache>/<variant>_<hand>.urdf`` and returns that path. ``<cache>`` is
    ``$XDG_CACHE_HOME/lite_description``, or ``~/.cache/lite_description``. See
    ``get_hand_dir`` for the first use of a hand.
    """
    path = _variant_dir(variant) / "urdf" / f"{variant}.urdf"
    if hand is None:
        return path
    hand_dir = _hand_dir(hand, mjcf_needed=False)
    hand_urdfs = {side: hand_dir / "urdf" / f"{hand}_{side}.urdf" for side in compose.SIDES}
    root = compose.compose_urdf(path, hand_urdfs, f"{variant}_{hand}")
    return _write_cache(f"{variant}_{hand}.urdf", _xml_text(root))


def get_mjcf_path(variant: str, hand: str | None = None) -> Path:
    """Return the MJCF of ``variant``, the MuJoCo training and deployment model.

    With ``hand``, each call writes the MJCF of the variant with that hand at both wrists to
    ``<cache>/<variant>_<hand>.xml`` and returns that path, as ``get_urdf_path`` does. The
    first use of a hand needs ``mujoco``, to compile the MJCF of the hand.
    """
    path = _variant_dir(variant) / "mjcf" / f"{variant}.xml"
    if hand is None:
        return path
    return _write_cache(f"{variant}_{hand}.xml", _xml_text(_compose_mjcf(variant, hand)))


def get_spec(variant: str, hand: str | None = None):
    """Return the ``mujoco.MjSpec`` of ``variant``, with ``hand`` at both wrists if it is given.

    The mesh paths are absolute, so you can attach the spec to a scene in any directory, as
    in mjlab: ``EntityCfg(spec_fn=lambda: get_spec("lite", "revo2"))``. This needs ``mujoco``.
    """
    import mujoco

    return mujoco.MjSpec.from_string(_xml_text(_compose_mjcf(variant, hand)))


def get_hand_dir(hand: str) -> Path:
    """Return the directory of the generated files of ``hand``.

    The directory has ``urdf/<hand>_<side>.urdf``, ``mjcf/<hand>_<side>.xml``,
    ``xacro/<hand>.xacro``, ``meshes/visual/`` and, for a stock hand, the vendor ``LICENSE``.
    The root link of each side is the mount frame ``<side>_hand_mount``.

    For a stock hand, the first call downloads the vendor files at the commit in
    ``hands/<hand>/config.json``. The first call generates the files in ``<cache>/hands/<hand>/``. Later calls use these files again,
    until the inputs of the hand or the generator change. The MJCF is generated only if
    ``mujoco`` is installed.

    Raises:
      ValueError: ``hand`` is not in ``HANDS``.
      RuntimeError: a download failed.
    """
    return _hand_dir(hand, mjcf_needed=False)


def get_foot_hull_path(variant: str, side: str) -> Path:
    """Return the optional sole hull of the ``side`` foot, an STL in the foot frame.

    The MJCF does not reference the hull. Only ``lite_biped`` ships one.
    """
    path = _variant_dir(variant) / "meshes" / "collision" / f"{side}_foot_hull.stl"
    if not path.is_file():
        raise FileNotFoundError(f"{variant} ships no {side} foot hull at {path}.")
    return path


def _compose_mjcf(variant: str, hand: str | None) -> ET.Element:
    path = _variant_dir(variant) / "mjcf" / f"{variant}.xml"
    if hand is None:
        return compose.compose_mjcf(path, {}, variant)
    hand_dir = _hand_dir(hand, mjcf_needed=True)
    hand_mjcfs = {side: hand_dir / "mjcf" / f"{hand}_{side}.xml" for side in compose.SIDES}
    return compose.compose_mjcf(path, hand_mjcfs, f"{variant}_{hand}")


def _xml_text(root: ET.Element) -> str:
    return '<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(root, encoding="unicode") + "\n"


def _variant_dir(variant: str) -> Path:
    if variant not in VARIANTS:
        raise ValueError(f"Unknown variant {variant!r}. Expected one of {VARIANTS}.")
    return ROBOTS_DIR / variant


def _hand_dir(hand: str, mjcf_needed: bool) -> Path:
    if hand not in HANDS:
        raise ValueError(f"Unknown hand {hand!r}. Expected one of {HANDS}.")
    from lite_description.workflow import hand as hand_stages

    return hand_stages.ensure(hand, mjcf_needed)


def _write_cache(name: str, text: str) -> Path:
    """Write ``text`` to ``<cache>/<name>`` and return the path.

    The write goes through a temporary file and a rename. Thus a process that reads the file
    while another process writes it reads a whole file.
    """
    from lite_description.workflow import hand as hand_stages

    cache = hand_stages.cache_dir()
    cache.mkdir(parents=True, exist_ok=True)
    path = cache / name
    temporary = path.with_name(f".{name}.{os.getpid()}")
    temporary.write_text(text)
    os.replace(temporary, path)
    return path
