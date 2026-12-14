"""Render the images of docs/frames.md from ``lite``. Run this module from a checkout.

Usage:
  MUJOCO_GL=egl uv run --group docs python -m lite_description.workflow.render_frames
"""

from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from lite_description import ROBOTS_DIR, get_mjcf_path, get_urdf_path, robot_model

from . import frames

IMAGES_DIR = Path(__file__).parents[2] / "docs" / "images"
VARIANT = "lite"
SUPERSAMPLING = 2
FOVY = 5.0  # deg. With a narrow view, the camera of a small tile stays outside the robot.
AZIMUTH, ELEVATION = 225.0, -20.0  # deg. The camera looks from the front left and a little above.
AXIS_RGB = [(214, 39, 40), (44, 160, 44), (31, 119, 180)]  # x, y, z
LINK_RGBA = (0.55, 0.57, 0.6, 1.0)
FAINT_RGBA = (0.75, 0.76, 0.78, 0.18)
BACKGROUND = (255, 255, 255)
TEXT = (40, 40, 40)
TILE = 260  # px
OVERVIEW_HEIGHT = 720  # px

# The tiles of images 2 and 3: (title, joints with mate connectors to show, links to show solid).
SIDES = ("left", "right")
TORSO = [("pelvis", [], ["pelvis"]), ("waist_yaw", ["waist_yaw"], None), ("neck_yaw", ["neck_yaw"], None),
         ("neck_roll", ["neck_roll"], None), ("neck_pitch", ["neck_pitch"], None)]
ARM = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch", "wrist_yaw", "wrist_roll", "wrist_pitch"]
LEG = ["hip_pitch", "hip_roll", "hip_yaw", "knee_pitch", "ankle_yaw", "ankle_pitch", "ankle_roll"]


class Scene:
    """The model in the reference pose and the mate connector of each joint."""

    def __init__(self, variant: str):
        root = robot_model.parse(get_urdf_path(variant)).getroot()
        config = frames.load_config(ROBOTS_DIR / variant)
        self.angles = frames.reference_pose(root, config)
        self.joints = {joint.name: (link, joint) for link, joint in frames.read_joints(root).items()}
        self.connectors = frames.intended_connectors(root, config, self.angles)
        self.reference = frames.poses(root, self.angles)
        self.zero = frames.poses(root, {})

        spec = mujoco.MjSpec.from_file(str(get_mjcf_path(variant)))
        spec.add_texture(name="background", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                         builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT, rgb1=[1, 1, 1], rgb2=[1, 1, 1], width=8, height=8)
        spec.worldbody.add_light(type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, dir=[-0.5, -0.3, -1.0],
                                 diffuse=[0.5, 0.5, 0.5], castshadow=False)
        self.model = spec.compile()
        self.model.vis.global_.fovy = FOVY
        self.model.vis.map.zfar = 500
        self.model.vis.headlight.ambient = [0.35, 0.35, 0.35]
        self.model.vis.headlight.diffuse = [0.35, 0.35, 0.35]
        self.model.vis.quality.offsamples = 4
        self.data = mujoco.MjData(self.model)
        self.visual = np.flatnonzero(self.model.geom_group == 1)

    def pose(self, reference: bool) -> None:
        self.data.qpos[:] = 0
        if reference:
            for name, angle in self.angles.items():
                self.data.joint(name).qpos = angle
        mujoco.mj_kinematics(self.model, self.data)

    def triad(self, joint: str, reference: bool, turned: bool = False) -> tuple[np.ndarray, np.ndarray]:
        """Return the origin and axes, as columns, of the mate connector of ``joint``, or of its link
        frame after the turn if ``turned``. In the export pose, the mate connector turns with its link."""
        link = self.joints[joint][0] if joint in self.joints else joint
        rotation, origin = (self.reference if reference else self.zero)[link]
        if joint not in self.connectors:
            return origin, rotation
        axes = np.eye(3) if turned else self.connectors[joint]
        return origin, rotation @ self.reference[link][0].T @ axes

    def bodies(self, joints: list[str]) -> set[int]:
        return {self.model.body(self.joints[joint][0]).id for joint in joints}


def camera_axes() -> tuple[np.ndarray, np.ndarray]:
    a, e = np.radians(AZIMUTH), np.radians(ELEVATION)
    forward = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    right = np.cross(forward, [0, 0, 1])
    right /= np.linalg.norm(right)
    return right, np.cross(right, forward)


def render(scene: Scene, solid: set[int] | None, triads: list, length: float, center: np.ndarray, extent: float,
           width: int, height: int, letters: bool = True) -> Image.Image:
    """Render the visual geoms with the ``triads`` on top, and label each arrow tip with x, y or z.

    The ``solid`` bodies are solid and the other bodies are faint. If ``solid`` is None, all bodies
    are solid. ``extent`` is the view height in m.
    """
    model, data = scene.model, scene.data
    w, h = width * SUPERSAMPLING, height * SUPERSAMPLING
    model.vis.global_.offwidth, model.vis.global_.offheight = max(w, 64), max(h, 64)
    for geom in scene.visual:
        model.geom_rgba[geom] = LINK_RGBA if solid is None or model.geom_bodyid[geom] in solid else FAINT_RGBA
    camera = mujoco.MjvCamera()
    camera.orthographic = 1
    camera.lookat[:] = center
    camera.distance = extent / (2 * np.tan(np.radians(FOVY) / 2))
    camera.azimuth, camera.elevation = AZIMUTH, ELEVATION
    option = mujoco.MjvOption()
    option.geomgroup[:] = 0
    option.geomgroup[1] = 1
    with mujoco.Renderer(model, h, w) as renderer:
        renderer.update_scene(data, camera, option)
        body = renderer.render()
        # Render the arrows alone on black, so that no part hides them.
        option.geomgroup[1] = 0
        renderer.update_scene(data, camera, option)
        renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SKYBOX] = 0
        for origin, axes in triads:
            for k in range(3):
                geom = renderer.scene.geoms[renderer.scene.ngeom]
                rgba = np.array([*AXIS_RGB[k], 255]) / 255
                mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3),
                                    np.eye(3).ravel(), rgba)
                # MuJoCo draws an arrow at half the length of its connector, so give twice the length.
                mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_ARROW, length * 0.05, origin,
                                     origin + axes[:, k] * 2 * length)
                geom.emission = 0.6
                renderer.scene.ngeom += 1
        arrows = renderer.render()
    alpha = np.clip(arrows.max(axis=2, keepdims=True) / 60.0, 0, 1)
    image = (body * (1 - alpha) + arrows * alpha).astype(np.uint8)
    image = Image.fromarray(image).resize((width, height), Image.LANCZOS)

    if not letters:
        return image
    # Put the axis letters past each arrow tip.
    right, up = camera_axes()
    draw = ImageDraw.Draw(image)
    font = ImageFont.load_default(size=13)
    scale = height / extent
    for origin, axes in triads:
        for k, letter in enumerate("xyz"):
            tip = axes[:, k] * length * 1.25 + origin - center
            u, v = width / 2 + tip @ right * scale, height / 2 - tip @ up * scale
            draw.text((u, v), letter, fill=AXIS_RGB[k], font=font, anchor="mm", stroke_width=2, stroke_fill=BACKGROUND)
    return image


def frame_view(scene: Scene, solid: set[int], triads: list, width: int, height: int) -> Image.Image:
    """Render a tile of the ``solid`` bodies and ``triads``, with a margin."""
    right, up = camera_axes()
    points = [scene.data.geom_xpos[g] + s * scene.model.geom_rbound[g] * np.array(c)
              for g in scene.visual if scene.model.geom_bodyid[g] in solid
              for s in (-1, 1) for c in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
    size = np.ptp(np.array(points), axis=0).max() if points else 0.1
    length = max(0.35 * size, 0.012)
    points += [origin + axes[:, k] * length * 1.3 for origin, axes in triads for k in range(3)]
    points = np.array(points)
    u, v = points @ right, points @ up
    center_u, center_v = (u.min() + u.max()) / 2, (v.min() + v.max()) / 2
    extent = 1.15 * max(np.ptp(v), np.ptp(u) * height / width)
    # Put the center back in 3D, on the plane through the triads.
    depth = np.mean([origin for origin, _ in triads], axis=0) if triads else points.mean(0)
    forward = np.cross(up, right)
    center = right * center_u + up * center_v + forward * (depth @ forward)
    return render(scene, solid, triads, length, center, extent, width, height)


def add_legend(image: Image.Image) -> Image.Image:
    """Add a legend of the x, y and z colors under the image."""
    font = ImageFont.load_default(size=16)
    out = Image.new("RGB", (image.width, image.height + 34), BACKGROUND)
    out.paste(image, (0, 0))
    draw = ImageDraw.Draw(out)
    x = out.width / 2 - 90
    for k, letter in enumerate("xyz"):
        draw.line([(x, image.height + 14), (x + 34, image.height + 14)], fill=AXIS_RGB[k], width=5)
        draw.text((x + 42, image.height + 14), letter, fill=AXIS_RGB[k], font=font, anchor="lm")
        x += 70
    return out


def titled(image: Image.Image, title: str) -> Image.Image:
    """Put ``title`` under the image. If the title is wider than the image, make the image wider."""
    font = ImageFont.load_default(size=15)
    width = max(image.width, round(font.getlength(title)) + 16)
    out = Image.new("RGB", (width, image.height + 26), BACKGROUND)
    out.paste(image, ((width - image.width) // 2, 0))
    ImageDraw.Draw(out).text((width / 2, image.height + 12), title, fill=TEXT, font=font, anchor="mm")
    return out


def sheet(rows: list[tuple[str, list[Image.Image]]], path: Path) -> None:
    """Lay the tiles out in rows under their headings, and save the image."""
    font = ImageFont.load_default(size=18)
    gap, heading = 10, 30
    width = max(len(tiles) for _, tiles in rows) * (TILE + gap) + gap
    height = sum(heading + tiles[0].height + gap for _, tiles in rows) + gap
    out = Image.new("RGB", (width, height), BACKGROUND)
    draw = ImageDraw.Draw(out)
    y = gap
    for name, tiles in rows:
        draw.text((gap, y + heading / 2), name, fill=TEXT, font=font, anchor="lm")
        y += heading
        for i, tile in enumerate(tiles):
            out.paste(tile, (gap + i * (TILE + gap), y))
            draw.rectangle([gap + i * (TILE + gap), y, gap + i * (TILE + gap) + TILE - 1, y + tile.height - 1],
                           outline=(220, 220, 220))
        y += tiles[0].height + gap
    out.save(path, optimize=True)
    print(f"Wrote {path}")


def tiles(scene: Scene, specs: list) -> list[Image.Image]:
    out = []
    for title, joints, solid_links in specs:
        solid = ({scene.model.body(link).id for link in solid_links} if solid_links else scene.bodies(joints))
        triads = [scene.triad(joint, True) for joint in joints] or [scene.triad("pelvis", True)]
        out.append(titled(frame_view(scene, solid, triads, TILE, TILE), title))
    return out


def overview(scene: Scene, path: Path) -> None:
    """Render the whole robot in three panels: the mate connectors in the reference pose and in the
    export pose, and the link frames after the turn."""
    joints = list(scene.connectors)
    panels = []
    for title, reference, turned in (("Mate connectors, A pose", True, False),
                                     ("Mate connectors, T pose (export)", False, False),
                                     ("Link frames after conversion, A pose", True, True)):
        scene.pose(reference)
        triads = [scene.triad("pelvis", reference)] + [scene.triad(joint, reference, turned) for joint in joints]
        low = (scene.data.geom_xpos[scene.visual] - scene.model.geom_rbound[scene.visual, None]).min(0)
        high = (scene.data.geom_xpos[scene.visual] + scene.model.geom_rbound[scene.visual, None]).max(0)
        image = render(scene, None, triads, 0.07, (low + high) / 2, 1.05 * (high - low)[2] + 0.1,
                       round(OVERVIEW_HEIGHT * 1.3), OVERVIEW_HEIGHT, letters=False)
        # Crop to the robot and its arrows.
        ink = np.flatnonzero((np.asarray(image).min(axis=2) < 250).any(axis=0))
        image = image.crop((max(ink[0] - 12, 0), 0, min(ink[-1] + 12, image.width), image.height))
        panels.append(titled(image, title))
    gap = 40
    out = Image.new("RGB", (sum(p.width for p in panels) + gap * (len(panels) + 1), panels[0].height + 2 * 16),
                    BACKGROUND)
    x = gap
    for panel in panels:
        out.paste(panel, (x, 16))
        x += panel.width + gap
    out = add_legend(out)
    out.save(path, optimize=True)
    print(f"Wrote {path}")


def main() -> None:
    scene = Scene(VARIANT)
    overview(scene, IMAGES_DIR / "frames_overview.png")
    scene.pose(True)
    arms = [(f"{side.capitalize()} arm", tiles(scene, [(f"{side}_{j}", [f"{side}_{j}"], None) for j in ARM]))
            for side in SIDES]
    sheet([("Pelvis, torso and head", tiles(scene, TORSO))] + arms, IMAGES_DIR / "frames_torso_arms.png")
    legs = [(f"{side.capitalize()} leg", tiles(scene, [(f"{side}_{j}", [f"{side}_{j}"], None) for j in LEG]))
            for side in SIDES]
    sheet(legs, IMAGES_DIR / "frames_legs.png")


if __name__ == "__main__":
    main()
