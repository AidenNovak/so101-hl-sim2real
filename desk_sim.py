# [INPUT] SO101 MJCF、CAD 和运动学
# [OUTPUT] 桌面模型和双路相机
# [POS] 抓放仿真场景
# [PROTOCOL]: 变更时更新此头部，然后检查 AGENTS.md
from math import pi, radians
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from PIL import Image

OUT_DIR = Path(__file__).resolve().parent
SOURCE = OUT_DIR / "model"
WHITE = ".95 .95 .92 1"
IVORY = ".93 .92 .88 1"
GREY = ".22 .24 .26 1"
PAD_WHITE = ".96 .96 .95 1"

# Real desk scene layout (mm, SO-101 base-axis origin at desk surface; +X forward, +Y left, +Z up)
PART_START_MM = np.array([190.0, 72.0])
PART_YAW_DEG = -85.0
PAD_GOAL_MM = np.array([175.0, -48.0])
PAD_YAW_DEG = 0.0


def vec(vals):
    return " ".join(f"{float(x):.10g}" for x in vals)


def mm(vals):
    return vec(np.asarray(vals, dtype=float) / 1000.0)


def ensure_desk_texture() -> Path:
    """Generate a procedural black-and-gold veined desk texture matching the real desk."""
    tex_path = OUT_DIR / "desk_tex.png"
    if tex_path.exists():
        return tex_path

    w, h = 1024, 1024
    rng = np.random.default_rng(42)
    base = np.full((h, w, 3), [28, 29, 31], dtype=np.float32)

    # Subtle stone/wood grain noise
    yy, xx = np.mgrid[0:h, 0:w]
    grain = np.sin(xx * 0.015 + np.sin(yy * 0.008) * 2.0) * 3.5 + rng.normal(
        0, 1.8, (h, w)
    )
    base += grain[..., None]

    # Diagonal warm gold veins (matching the real black-and-gold desk)
    vein_color = np.array([186.0, 148.0, 110.0], dtype=np.float32)
    for k in range(14):
        y0 = rng.uniform(0, h)
        slope = rng.uniform(-0.14, 0.14)
        amp1 = rng.uniform(10, 32)
        freq1 = rng.uniform(0.006, 0.014)
        phase1 = rng.uniform(0, 2 * pi)
        amp2 = rng.uniform(3, 9)
        freq2 = rng.uniform(0.025, 0.05)
        phase2 = rng.uniform(0, 2 * pi)
        width = rng.uniform(1.6, 4.2)
        strength = rng.uniform(0.35, 0.85)

        center_y = (
            y0
            + slope * xx
            + amp1 * np.sin(xx * freq1 + phase1)
            + amp2 * np.sin(xx * freq2 + phase2)
        ) % h
        dist = np.minimum(np.abs(yy - center_y), h - np.abs(yy - center_y))
        mask = np.exp(-0.5 * (dist / width) ** 2) * strength
        base = base * (1.0 - mask[..., None]) + vein_color * mask[..., None]

    img = Image.fromarray(np.clip(base, 0, 255).astype(np.uint8)).transpose(
        Image.Transpose.ROTATE_90
    )
    img.save(tex_path)
    return tex_path


def geom(body, pos, size, *, shape="box", color=WHITE, **attrs):
    return ET.SubElement(
        body, "geom", type=shape, pos=mm(pos), size=mm(size), rgba=color, **attrs
    )


def build_real_desk_model(seed: int = 0):
    """Build MuJoCo model matching the real desk, SO-101 arm, rotation_pitch accessory, and target pad."""
    tex_path = ensure_desk_texture()
    root = ET.parse(SOURCE / "so101_new_calib_camera.xml").getroot()
    root.find("compiler").set("meshdir", str(SOURCE / "assets"))

    ET.SubElement(
        root,
        "option",
        timestep=".002",
        integrator="implicitfast",
        cone="elliptic",
        impratio="20",
        tolerance="1e-10",
        iterations="70",
    )
    ET.SubElement(
        root.find("default"),
        "geom",
        friction=".70 .003 .0002",
        solref=".005 1",
        solimp=".95 .99 .001",
    )

    visual = ET.SubElement(root, "visual")
    ET.SubElement(
        visual,
        "global",
        offwidth="1280",
        offheight="960",
        azimuth="145",
        elevation="-28",
    )
    ET.SubElement(visual, "quality", shadowsize="4096", offsamples="4")
    ET.SubElement(visual, "map", znear=".004", zfar="8", shadowscale=".42")
    ET.SubElement(
        visual,
        "headlight",
        ambient=".38 .38 .38",
        diffuse=".34 .34 .34",
        specular=".18 .18 .18",
    )

    asset = root.find("asset")
    ET.SubElement(
        asset,
        "texture",
        name="desk_tex",
        type="2d",
        file=str(tex_path),
    )
    ET.SubElement(
        asset,
        "material",
        name="desk_mat",
        texture="desk_tex",
        texrepeat="2.5 2.5",
        specular=".42",
        shininess=".55",
        reflectance=".06",
    )
    # Exact CAD mesh for the white SO-ARM101 accessory on the desk
    ET.SubElement(
        asset,
        "mesh",
        name="desk_part_mesh",
        file="rotation_pitch_so101_v1.stl",
    )

    # White 3D-printed finish matching the real SO-ARM101 arm
    for material in root.findall("asset/material"):
        rgba = material.get("rgba") or ""
        if rgba.startswith("1 0.82"):
            material.set("rgba", ".94 .94 .91 1")
        material.set("specular", ".22")
        material.set("shininess", ".28")

    world = root.find("worldbody")
    # Daylight from window behind the arm + soft overhead fill
    ET.SubElement(
        world,
        "light",
        pos="-.25 -.15 .75",
        dir=".45 .20 -1",
        diffuse=".55 .55 .58",
        specular=".22 .22 .22",
        cutoff="65",
    )
    ET.SubElement(
        world,
        "light",
        pos=".35 .25 .65",
        dir="-.35 -.35 -1",
        diffuse=".36 .36 .38",
        castshadow="false",
    )

    # Black-and-gold veined desk surface at z = 0
    ET.SubElement(
        world,
        "geom",
        name="desk",
        type="box",
        pos=mm((180, -40, -15)),
        size=mm((650, 650, 15)),
        material="desk_mat",
        friction=".50 .003 .0002",
        priority="1",
    )

    # Real-world matched virtual cameras:
    # 1) ugreen_front: low desk-level front-left view looking back at part + arm
    # Look from (415, -35, 58) toward (190, -10, 42)
    def add_cam(name, eye_mm, at_mm, up=(0, 0, 1), fovy=46):
        eye = np.asarray(eye_mm, float) / 1000.0
        at = np.asarray(at_mm, float) / 1000.0
        f = at - eye
        f /= np.linalg.norm(f)
        u = np.asarray(up, float)
        right = np.cross(f, u)
        right /= np.linalg.norm(right)
        cam_up = np.cross(right, f)
        ET.SubElement(
            world,
            "camera",
            name=name,
            pos=vec(eye),
            xyaxes=vec(np.r_[right, cam_up]),
            fovy=str(fovy),
        )

    add_cam("ugreen_front", (455, -55, 62), (210, -5, 44), up=(0, 0, 1), fovy=44)
    add_cam("iphone_top", (195, -45, 520), (210, -45, 0), up=(1, 0, 0), fovy=50)
    add_cam("iso_view", (440, 260, 270), (170, -40, 45), up=(0, 0, 1), fovy=42)

    # Mount wrist camera too
    wcam = world.find(".//body[@name='wrist_camera']")
    if wcam is not None:
        ET.SubElement(
            wcam,
            "camera",
            name="wrist",
            pos="0 0 .020",
            xyaxes="1 0 0 0 -1 0",
            fovy="70",
        )

    # SO-101 base origin at first servo axis on the desk surface
    world.find("body").set("pos", "-.0388353 0 .0024")
    for act in root.findall("actuator/position"):
        act.set(
            "forcerange", "-.36 .36" if act.get("name") == "gripper" else "-2.94 2.94"
        )

    # Replace convex-hull jaw collisions with exact non-convex contact pads (from SO-ARM101/sim)
    fixed = world.find(".//body[@name='gripper']")
    moving = world.find(".//body[@name='moving_jaw_so101_v1']")
    for body, mesh in [
        (fixed, "wrist_roll_follower_so101_v1"),
        (moving, "moving_jaw_so101_v1"),
    ]:
        col = body.find(f"geom[@mesh='{mesh}'][@class='collision']")
        if col is not None:
            body.remove(col)
    for body, label, pos, size in [
        (fixed, "finger", (-10.9, -0.218, -98.8), (3, 5, 5.6)),
        (moving, "jaw", (-9.3, -75.4, 18.95), (3, 5.6, 5)),
    ]:
        geom(
            body,
            pos,
            size,
            name=label,
            color=GREY,
            friction="1.25 .005 .0002",
            priority="2",
            condim="4",
            solref=".004 1",
            solimp=".85 .98 .001",
        )
    geom(fixed, (-16, -0.2, -82), (4.4, 6.7, 11.5), group="3")
    geom(fixed, (-21, -0.2, -60), (8, 8, 12), group="3")
    geom(fixed, (-10, 0, -31), (23, 23, 19), group="3")
    geom(moving, (-3, -58.6, 18.95), (5.3, 11.5, 6.7), group="3")
    geom(moving, (-2, -28, 18.95), (6, 20, 8), group="3")

    rng = np.random.default_rng(seed)
    part_xy = PART_START_MM + (rng.uniform(-10, 10, 2) if seed else 0.0)
    part_yaw = PART_YAW_DEG + (float(rng.uniform(-10, 10)) if seed else 0.0)
    pad_xy = PAD_GOAL_MM + (rng.uniform(-8, 8, 2) if seed else 0.0)

    # Target placement pad (white folded tissue on right side of desk)
    pad = ET.SubElement(
        world,
        "body",
        name="target_pad",
        pos=mm((pad_xy[0], pad_xy[1], 1.5)),
        euler=vec((0, 0, radians(PAD_YAW_DEG))),
    )
    geom(
        pad,
        (0, 0, 0),
        (46, 55, 1.5),
        color=PAD_WHITE,
        name="target_pad_geom",
        friction=".75 .004 .0002",
    )

    # White SO-ARM101 molded accessory (rotation_pitch_so101_v1.stl)
    # In STL coords: X=[-59.8, 0] (vertical height after Ry(-90°): X=-59.8 at base, X=0 at ear tops),
    # Y=[0.2, 84.4] (length ~84mm), Z=[-23, 23] (width 46mm).
    # Rotate mesh by Ry(-90°) -> maps (x, y, z) -> (-z, y, x).
    # Offset mesh by (0, -42.3, +59.8) mm so base sits at z=0 and XY is centered!
    part = ET.SubElement(
        world,
        "body",
        name="white_part",
        pos=mm((part_xy[0], part_xy[1], 0.4)),
        euler=vec((0, 0, radians(part_yaw))),
    )
    ET.SubElement(part, "freejoint", name="white_part")

    # Visual-only exact CAD STL mesh (contype=0, conaffinity=0)
    ET.SubElement(
        part,
        "geom",
        name="white_part_visual",
        type="mesh",
        mesh="desk_part_mesh",
        pos=mm((0.0, -42.3, 59.8)),
        euler=vec((0, -pi / 2, 0)),
        rgba=IVORY,
        contype="0",
        conaffinity="0",
        mass="0",
    )

    # Non-convex multi-box collision primitives (group="3" hidden in RGB, active in physics!)
    # 1) Base platform (z = 0..15 mm)
    geom(
        part,
        (0, 0, 7.5),
        (21, 39, 7.5),
        name="wp_base",
        group="3",
        mass="0.015",
        friction="0.95 0.004 0.0002",
    )
    # 2) Front ribbed cradle block (y = +16..+40 mm, z = 15..32 mm)
    geom(
        part,
        (0, 28, 23.5),
        (19, 12, 8.5),
        name="wp_cradle",
        group="3",
        mass="0.006",
        friction="0.95 0.004 0.0002",
    )
    # 3) Two upright 4-hole ears at y = -16 mm (left & right along X after Ry(-90°): x = ±14 mm, thickness ~6mm, height z=15..59mm)
    # Wait: in STL, ears are at X=[-15..0] -> z=[45..59.8], Y=[0.2..56.4] -> y=[-42..+14], Z=[-12..+12] -> x=[-12..+12]!
    # Actually let's place the graspable central upright ear/bridge cleanly matching the STL bounds!
    # At X > -45 (z > 15mm): Y in [0.2, 56.4] -> local y in [-42.1, +14.1], Z in [-12, +12] -> local x in [-12, +12]
    geom(
        part,
        (0, -14, 37.0),
        (11.5, 22, 22.0),
        name="wp_ears",
        group="3",
        mass="0.009",
        friction="1.10 0.005 0.0002",
    )

    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    layout = {
        "white_part": part_xy,
        "white_part_yaw_deg": part_yaw,
        "target_pad": pad_xy,
    }
    return model, layout


def render_options():
    opt = mj.MjvOption()
    opt.geomgroup[3:] = 0
    opt.sitegroup[:] = 0
    return opt
