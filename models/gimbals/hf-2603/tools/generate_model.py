#!/usr/bin/env python3
"""从 parameters.json 参数化生成 hf-2603 网格、Gazebo 模型与预览/验收世界。

外观按《结构尺寸图.jpg》与《产品规格.jpg》参数化重建：
- 外径 Ø60 mm、总外露高度 100 mm（基座平面 z=0 至 R35 球形光学整流罩顶点 z=100 mm）；
- 底部 8 mm 安装法兰环、主圆柱金属壳体、顶部锥面压圈、半透明 R35 球形光学整流罩；
- 内部两轴框架球心位于 z=65 mm（与 R35 整流罩球心重合），外轴 yaw (+X)、内轴 pitch (-Y)；
- 零位光轴沿本体 +Z 竖直向上，与头朝上竖直安装姿态一致。
"""
from __future__ import annotations

import copy
import json
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MODEL_NAME = "hf_2603"
MODEL_URI = "model://hf-2603"


def elem(parent, tag, text=None, **attrs):
    e = ET.SubElement(parent, tag, attrs)
    if text is not None:
        e.text = str(text)
    return e


def number(value: float) -> str:
    return format(float(value), ".12g")


def vector(values) -> str:
    return " ".join(number(v) for v in values)


def geometry(parent, shape: str, values: dict) -> None:
    g = elem(elem(parent, "geometry"), shape)
    for k, v in values.items():
        elem(g, k, v)


def set_material(parent, rgba: str, specular: str = ".45 .45 .45 1") -> None:
    mat = elem(parent, "material")
    elem(mat, "ambient", rgba)
    elem(mat, "diffuse", rgba)
    elem(mat, "specular", specular)


def write_binary_stl(path: Path, triangles: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tris = np.asarray(triangles, dtype=np.float32).reshape(-1, 3, 3)
    v0 = tris[:, 0]
    v1 = tris[:, 1]
    v2 = tris[:, 2]
    normals = np.cross(v1 - v0, v2 - v0)
    lengths = np.linalg.norm(normals, axis=1, keepdims=True)
    lengths[lengths < 1e-12] = 1.0
    normals = normals / lengths
    header = b"hf-2603 parametric mesh".ljust(80, b"\x00")[:80]
    dtype = np.dtype(
        [("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attr", "<u2")]
    )
    buf = np.zeros(len(tris), dtype=dtype)
    buf["normal"] = normals
    buf["vertices"] = tris
    buf["attr"] = 0
    with path.open("wb") as fh:
        fh.write(header)
        fh.write(struct.pack("<I", len(tris)))
        fh.write(buf.tobytes())


def revolve_profile(profile_rz: list[tuple[float, float]], segments: int = 64,
                    cap_bottom: bool = False, cap_top: bool = False) -> np.ndarray:
    """绕 +Z 旋转二维轮廓 [(r, z), ...] 生成闭合三角面（法向朝外）。"""
    angles = np.linspace(0.0, 2.0 * math.pi, segments, endpoint=False)
    cos_a = np.cos(angles)
    sin_a = np.sin(angles)
    tris: list[list[list[float]]] = []
    for idx in range(len(profile_rz) - 1):
        r0, z0 = profile_rz[idx]
        r1, z1 = profile_rz[idx + 1]
        for s in range(segments):
            sn = (s + 1) % segments
            p00 = [r0 * cos_a[s], r0 * sin_a[s], z0]
            p01 = [r0 * cos_a[sn], r0 * sin_a[sn], z0]
            p10 = [r1 * cos_a[s], r1 * sin_a[s], z1]
            p11 = [r1 * cos_a[sn], r1 * sin_a[sn], z1]
            if r0 > 1e-9:
                tris.append([p00, p01, p11])
            if r1 > 1e-9:
                tris.append([p00, p11, p10])
    if cap_bottom and profile_rz[0][0] > 1e-9:
        r0, z0 = profile_rz[0]
        center = [0.0, 0.0, z0]
        for s in range(segments):
            sn = (s + 1) % segments
            p0 = [r0 * cos_a[s], r0 * sin_a[s], z0]
            p1 = [r0 * cos_a[sn], r0 * sin_a[sn], z0]
            tris.append([center, p1, p0])
    if cap_top and profile_rz[-1][0] > 1e-9:
        rt, zt = profile_rz[-1]
        center = [0.0, 0.0, zt]
        for s in range(segments):
            sn = (s + 1) % segments
            p0 = [rt * cos_a[s], rt * sin_a[s], zt]
            p1 = [rt * cos_a[sn], rt * sin_a[sn], zt]
            tris.append([center, p0, p1])
    return np.asarray(tris, dtype=np.float64)


def generate_meshes(cfg: dict) -> None:
    """生成 Ø60×100 mm 外壳、安装法兰环、R35 半透明球形整流罩与内部光学组件网格。"""
    meshes_dir = ROOT / "meshes"
    meshes_dir.mkdir(parents=True, exist_ok=True)

    r_outer = cfg["housing_diameter_m"] / 2.0  # 0.030 m
    r_flange = cfg.get("spigot_diameter_m", 0.057) / 2.0  # 0.0285 m
    flange_h = cfg.get("flange_thickness_m", 0.008)  # 0.008 m
    dome_r = cfg.get("dome_radius_m", 0.035)  # 0.035 m
    dome_cz = cfg.get("dome_center_z_m", 0.065)  # 0.065 m
    seat_r = 0.0265  # 整流罩压圈口径 Ø53 mm
    seat_z = dome_cz + math.sqrt(max(1e-6, dome_r * dome_r - seat_r * seat_r))  # ~0.08785 m
    cavity_r = 0.0250
    cavity_floor_z = 0.044

    # 1) 底部安装环（z=0..8 mm，略收口 Ø58.5..60 mm 对应实物底部螺钉定位环）
    collar_profile = [
        (r_flange, 0.0),
        (r_flange + 0.0008, 0.0012),
        (r_flange + 0.0008, flange_h - 0.0012),
        (r_outer, flange_h),
    ]
    write_binary_stl(
        meshes_dir / "base_collar.stl",
        revolve_profile(collar_profile, segments=64, cap_bottom=True, cap_top=True),
    )

    # 2) 主金属筒体与上压圈（含内部光学暗腔，z=8 mm..seat_z）
    housing_profile = [
        (r_outer, flange_h),
        (r_outer, 0.0775),
        (r_outer - 0.0007, 0.0815),
        (seat_r + 0.0014, 0.0855),
        (seat_r, seat_z),
        (cavity_r, seat_z - 0.0010),
        (cavity_r, cavity_floor_z),
        (0.0, cavity_floor_z),
    ]
    write_binary_stl(
        meshes_dir / "housing_shell.stl",
        revolve_profile(housing_profile, segments=64, cap_bottom=True, cap_top=False),
    )

    # 3) R35 球形光学整流罩（纯外表面薄壳，无碰撞，从压圈过渡到顶点 z=100 mm）
    theta_max = math.asin(seat_r / dome_r)
    n_rings = 18
    dome_profile = []
    for i in range(n_rings, -1, -1):
        theta = theta_max * (i / n_rings)
        dome_profile.append((dome_r * math.sin(theta), dome_cz + dome_r * math.cos(theta)))
    write_binary_stl(
        meshes_dir / "optical_dome.stl",
        revolve_profile(dome_profile, segments=64, cap_bottom=False, cap_top=False),
    )

    # 4) 内部光学球头与物镜筒（在 camera_link 局部坐标中，球心位于 0,0,0）
    lens_barrel_profile = [
        (0.0155, -0.012),
        (0.0185, -0.007),
        (0.0190, 0.004),
        (0.0160, 0.013),
        (0.0145, 0.021),
        (0.0120, 0.0235),
        (0.0110, 0.0220),
    ]
    write_binary_stl(
        meshes_dir / "camera_barrel.stl",
        revolve_profile(lens_barrel_profile, segments=48, cap_bottom=True, cap_top=True),
    )


def validate_configuration(c: dict) -> None:
    rate = c.get("max_rate_dps")
    if type(rate) not in (int, float) or not 0 < rate <= 60 or not math.isfinite(rate):
        raise ValueError("max_rate_dps 必须为 (0, 60] 的有限数值")
    if c["kinematics"]["yaw_axis"] != [1, 0, 0] or c["kinematics"]["pitch_axis"] != [0, -1, 0]:
        raise ValueError("机械轴必须为外轴 +X 及内轴 -Y")
    for axis_key in ("yaw_limits_deg", "pitch_limits_deg"):
        lim = c.get(axis_key)
        if (
            not isinstance(lim, list)
            or len(lim) != 2
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in lim)
            or not (lim[0] <= 0 <= lim[1])
            or lim[0] >= lim[1]
        ):
            raise ValueError(f"{axis_key} 必须为包含 0 的递增二元有限数组")
    if "tele_camera" in c:
        raise ValueError("hf-2603 为单路可见光导引头，不应包含 tele_camera 配置")
    expected_rpy = [0.0, -math.pi / 2.0, 0.0]
    rpy = c["camera"]["sensor_rpy_rad"]
    if len(rpy) != 3 or any(
        not math.isfinite(v) or abs(v - e) > 1e-10 for v, e in zip(rpy, expected_rpy)
    ):
        raise ValueError("camera 光学基底必须与本地 +Z 光轴约定一致")
    if not math.isfinite(c["mass_kg"]) or c["mass_kg"] <= 0:
        raise ValueError("总质量必须为正有限数")
    truth_range = c.get("truth_max_range_m", 500.0)
    if not math.isfinite(truth_range) or truth_range <= 0:
        raise ValueError("truth_max_range_m 必须为正有限数")


def cylinder_inertia(mass: float, radius: float, length: float) -> tuple[float, float, float]:
    ixx = mass * (3.0 * radius * radius + length * length) / 12.0
    izz = 0.5 * mass * radius * radius
    return ixx, ixx, izz


def sphere_inertia(mass: float, radius: float) -> tuple[float, float, float]:
    val = 0.4 * mass * radius * radius
    return val, val, val


def add_inertial(link_node, mass: float, center_xyz: list[float], ixx: float, iyy: float, izz: float) -> None:
    inertial = elem(link_node, "inertial")
    elem(inertial, "pose", vector([*center_xyz, 0.0, 0.0, 0.0]))
    elem(inertial, "mass", number(mass))
    tensor = elem(inertial, "inertia")
    for k, v in (
        ("ixx", ixx),
        ("iyy", iyy),
        ("izz", izz),
        ("ixy", 0.0),
        ("ixz", 0.0),
        ("iyz", 0.0),
    ):
        elem(tensor, k, number(v))


def add_mesh_visual(link_node, name: str, uri: str, rgba: str,
                    pose: str = "0 0 0 0 0 0", specular: str = ".45 .45 .45 1",
                    cast_shadows: bool = True) -> None:
    vis = elem(link_node, "visual", name=name)
    elem(vis, "pose", pose)
    if not cast_shadows:
        elem(vis, "cast_shadows", "false")
    geometry(vis, "mesh", {"uri": uri})
    set_material(vis, rgba, specular)


def add_shape_visual(link_node, name: str, shape: str, values: dict,
                     pose: str, rgba: str, specular: str = ".35 .35 .35 1") -> None:
    vis = elem(link_node, "visual", name=name)
    elem(vis, "pose", pose)
    geometry(vis, shape, values)
    set_material(vis, rgba, specular)


def add_shape_collision(link_node, name: str, shape: str, values: dict, pose: str) -> None:
    col = elem(link_node, "collision", name=name)
    elem(col, "pose", pose)
    geometry(col, shape, values)


def add_joint(model_node, name: str, parent: str, child: str,
              axis: list[float], limits: list[float], rate: float) -> None:
    node = elem(model_node, "joint", name=name, type="revolute")
    elem(node, "parent", parent)
    elem(node, "child", child)
    elem(node, "pose", "0 0 0 0 0 0")
    a = elem(node, "axis")
    elem(a, "xyz", vector(axis))
    limit = elem(a, "limit")
    elem(limit, "lower", number(math.radians(limits[0])))
    elem(limit, "upper", number(math.radians(limits[1])))
    elem(limit, "effort", "5")
    elem(limit, "velocity", number(math.radians(rate)))
    elem(elem(a, "dynamics"), "damping", "0.08")


def add_camera_sensor(link_node, name: str, cfg: dict, topic: str) -> None:
    sensor = elem(link_node, "sensor", name=name, type="camera")
    elem(sensor, "pose", vector(cfg["sensor_offset_m"] + cfg["sensor_rpy_rad"]))
    elem(sensor, "always_on", "true")
    elem(sensor, "update_rate", cfg["fps"])
    elem(sensor, "topic", topic)
    cam = elem(sensor, "camera")
    elem(cam, "horizontal_fov", number(math.radians(cfg["hfov_deg"])))
    image = elem(cam, "image")
    elem(image, "width", cfg["width"])
    elem(image, "height", cfg["height"])
    elem(image, "format", "R8G8B8")
    clip = elem(cam, "clip")
    elem(clip, "near", cfg["near_m"])
    elem(clip, "far", cfg["far_m"])


def visual_box(link_node, name: str, size: str, pose: str, color: str) -> None:
    add_shape_visual(link_node, name + "_visual", "box", {"size": size}, pose, color)


def generate_preview_worlds(model_node) -> None:
    """生成头朝上竖直放置的预览世界与动态目标跟踪验收世界。"""
    sdf = ET.Element("sdf", version="1.9")
    world = elem(sdf, "world", name="hf_2603_preview")
    elem(world, "gravity", "0 0 -9.8")
    physics = elem(world, "physics", type="ode")
    elem(physics, "max_step_size", "0.004")
    elem(physics, "real_time_factor", "1")
    for filename, name in (
        ("gz-sim-physics-system", "gz::sim::systems::Physics"),
        ("gz-sim-user-commands-system", "gz::sim::systems::UserCommands"),
        ("gz-sim-scene-broadcaster-system", "gz::sim::systems::SceneBroadcaster"),
    ):
        elem(world, "plugin", filename=filename, name=name)
    sensors = elem(
        world, "plugin", filename="gz-sim-sensors-system", name="gz::sim::systems::Sensors"
    )
    elem(sensors, "render_engine", "ogre2")

    scene = elem(world, "scene")
    elem(scene, "ambient", ".68 .68 .68 1")
    elem(scene, "background", ".82 .87 .93 1")
    elem(scene, "grid", "false")
    elem(scene, "shadows", "true")

    gui = elem(world, "gui", fullscreen="false")
    minimal = elem(gui, "plugin", filename="MinimalScene", name="3D View")
    elem(minimal, "engine", "ogre2")
    elem(minimal, "scene", "scene")
    elem(minimal, "camera_pose", "0.26 -0.26 1.62 0 0.28 2.356")
    clip = elem(minimal, "camera_clip")
    elem(clip, "near", "0.005")
    elem(clip, "far", "100.0")
    for filename, name in (
        ("GzSceneManager", "Scene Manager"),
        ("InteractiveViewControl", "Interactive view control"),
        ("CameraTracking", "Camera Tracking"),
        ("EntityTree", "Entity tree"),
        ("WorldControl", "World control"),
    ):
        elem(gui, "plugin", filename=filename, name=name)

    light = elem(world, "light", name="sun", type="directional")
    elem(light, "pose", "0 0 5 0 0 0")
    elem(light, "diffuse", ".88 .88 .88 1")
    elem(light, "specular", ".35 .35 .35 1")
    elem(light, "direction", "-.4 .5 -1")

    ground = elem(world, "model", name="ground")
    elem(ground, "static", "true")
    glink = elem(ground, "link", name="link")
    add_shape_visual(
        glink, "ground_visual", "plane", {"normal": "0 0 1", "size": "40 40"},
        "0 0 0 0 0 0", ".40 .42 .45 1",
    )

    pedestal = elem(world, "model", name="seeker_pedestal")
    elem(pedestal, "static", "true")
    plink = elem(pedestal, "link", name="link")
    visual_box(plink, "post", ".12 .12 1.46", "0 0 .73 0 0 0", ".30 .32 .35 1")

    # 竖直向上视场内的测试目标（距导引头 10 m，位于 ±10° 视场中央偏置处，避免竖直奇异）
    for name, pose, color in (
        ("target_aircraft", "0.25 0.20 11.46 0 0 0", ".95 .35 .05 1"),
        ("target_aircraft_2", "-0.30 -0.25 11.46 0 0 0", ".10 .55 .95 1"),
    ):
        target = elem(world, "model", name=name)
        elem(target, "static", "true")
        elem(target, "pose", pose)
        tlink = elem(target, "link", name="link")
        visual_box(tlink, "body", ".55 .14 .14", "0 0 0 0 0 0", color)
        visual_box(tlink, "wing", ".18 .76 .04", "0 0 0 0 0 0", ".92 .92 .92 1")
        visual_box(tlink, "tail", ".14 .26 .04", "-.26 0 0 0 0 0", color)
        visual_box(tlink, "nose", ".10 .09 .09", ".30 0 0 0 0 0", ".95 .95 .95 1")

    # 外部近景观察相机（俯拍 Ø60×100 mm 外形与 R35 半透明整流罩内部两轴镜头）
    overview = elem(world, "model", name="overview")
    elem(overview, "static", "true")
    elem(overview, "pose", "0.22 -0.22 1.63 0 0.32 2.356")
    olink = elem(overview, "link", name="link")
    overview_cfg = {
        "width": 960,
        "height": 720,
        "fps": 10,
        "hfov_deg": 37,
        "near_m": 0.005,
        "far_m": 100,
        "sensor_offset_m": [0, 0, 0],
        "sensor_rpy_rad": [0, 0, 0],
    }
    add_camera_sensor(olink, "overview", overview_cfg, "/hf_2603/overview")

    # 无碰撞定位标志
    marker = elem(world, "model", name="HF_2603_LOCATION_MARKER")
    elem(marker, "static", "true")
    elem(marker, "pose", "-0.08 -0.22 1.52 0 0 0")
    mlink = elem(marker, "link", name="link")
    visual_box(mlink, "shaft", ".016 .16 .016", "0 0 0 0 0 0", "1 .35 .02 1")
    cone = elem(mlink, "visual", name="arrowhead_visual")
    elem(cone, "pose", "0 .12 0 -1.5707963267948966 0 0")
    geometry(cone, "cone", {"radius": ".036", "length": ".085"})
    set_material(cone, "1 .35 .02 1")

    # 头朝上竖直固定在试验台顶面 z=1.46 m
    fixture = copy.deepcopy(model_node)
    fixture.set("name", "HF_2603")
    elem(fixture, "pose", "0 0 1.46 0 0 0")
    fixed = elem(fixture, "joint", name="world_mount", type="fixed")
    elem(fixed, "parent", "world")
    elem(fixed, "child", "mount_link")
    world.append(fixture)

    (ROOT / "tests").mkdir(parents=True, exist_ok=True)
    ET.indent(sdf, space="  ")
    ET.ElementTree(sdf).write(
        ROOT / "tests/preview.world.sdf", encoding="utf-8", xml_declaration=True
    )

    # 动态跟踪世界：目标在 z=11.46 m（距导引头 10 m）做周期横向运动，覆盖 ~16.8°/s 视线角速度
    los_sdf = copy.deepcopy(sdf)
    los_world = los_sdf.find("world")
    motion = elem(
        los_world,
        "plugin",
        filename="gz-hf-2603-target-motion",
        name="hf_2603::TargetMotion",
    )
    for key, value in (
        ("target_name", "target_aircraft"),
        ("center_x", "0.25"),
        ("center_y", "0.0"),
        ("center_z", "11.46"),
        ("amp_y", "1.40"),
        ("amp_z", "0.0"),
        ("period_y", "3.0"),
        ("period_z", "8.0"),
        ("phase_y", "0.0"),
        ("phase_z", "0.0"),
    ):
        elem(motion, key, value)
    ET.indent(los_sdf, space="  ")
    ET.ElementTree(los_sdf).write(
        ROOT / "tests/los25.world.sdf", encoding="utf-8", xml_declaration=True
    )


def generate() -> None:
    c = json.loads((ROOT / "parameters.json").read_text(encoding="utf-8"))
    validate_configuration(c)
    generate_meshes(c)

    total_mass = float(c["mass_kg"])
    m_mount = round(total_mass * 0.62, 6)
    m_yaw = round(total_mass * 0.16, 6)
    m_cam = round(total_mass - m_mount - m_yaw, 6)
    pivot_z = float(c["kinematics"]["yaw_origin_m"][2])

    sdf = ET.Element("sdf", version="1.9")
    model = elem(sdf, "model", name=MODEL_NAME)
    elem(model, "self_collide", "false")

    # 1) mount_link: 固定圆柱壳体 + 底部安装环 + R35 半透明光学整流罩
    mount_link = elem(model, "link", name="mount_link")
    elem(mount_link, "pose", "0 0 0 0 0 0")
    ixx, iyy, izz = cylinder_inertia(m_mount, c["housing_diameter_m"] / 2.0, 0.088)
    add_inertial(mount_link, m_mount, [0.0, 0.0, 0.044], ixx, iyy, izz)
    add_mesh_visual(
        mount_link, "base_collar_visual", f"{MODEL_URI}/meshes/base_collar.stl",
        ".36 .35 .33 1", specular=".50 .50 .48 1",
    )
    add_mesh_visual(
        mount_link, "housing_shell_visual", f"{MODEL_URI}/meshes/housing_shell.stl",
        ".60 .58 .53 1", specular=".55 .55 .52 1",
    )
    add_mesh_visual(
        mount_link, "optical_dome_visual", f"{MODEL_URI}/meshes/optical_dome.stl",
        ".74 .85 .95 .26", specular=".95 .98 1.0 .80", cast_shadows=False,
    )
    add_shape_collision(
        mount_link, "housing_collision", "cylinder",
        {"radius": number(c["housing_diameter_m"] / 2.0), "length": "0.088"},
        "0 0 0.044 0 0 0",
    )

    # 2) yaw_arm_link: 内部偏航外框（绕本地 +X 转动，球心位于 z=65 mm）
    yaw_link = elem(model, "link", name="yaw_arm_link")
    elem(yaw_link, "pose", vector([0.0, 0.0, pivot_z, 0.0, 0.0, 0.0]))
    ixx, iyy, izz = sphere_inertia(m_yaw, 0.022)
    add_inertial(yaw_link, m_yaw, [0.0, 0.0, -0.004], ixx, iyy, izz)
    add_shape_visual(
        yaw_link, "yaw_yoke_base_visual", "cylinder",
        {"radius": "0.022", "length": "0.006"}, "0 0 -0.014 0 0 0", ".18 .19 .21 1",
    )
    add_shape_visual(
        yaw_link, "yaw_yoke_left_visual", "box",
        {"size": "0.006 0.004 0.022"}, "0 0.020 -0.003 0 0 0", ".18 .19 .21 1",
    )
    add_shape_visual(
        yaw_link, "yaw_yoke_right_visual", "box",
        {"size": "0.006 0.004 0.022"}, "0 -0.020 -0.003 0 0 0", ".18 .19 .21 1",
    )
    add_shape_collision(
        yaw_link, "yaw_arm_collision", "sphere", {"radius": "0.015"}, "0 0 0 0 0 0",
    )

    # 3) camera_link: 内部俯仰光学球头与单可见光镜头（绕随动 -Y 转动）
    cam_link = elem(model, "link", name="camera_link")
    elem(cam_link, "pose", vector([0.0, 0.0, pivot_z, 0.0, 0.0, 0.0]))
    ixx, iyy, izz = sphere_inertia(m_cam, 0.019)
    add_inertial(cam_link, m_cam, [0.0, 0.0, 0.004], ixx, iyy, izz)
    add_mesh_visual(
        cam_link, "camera_barrel_visual", f"{MODEL_URI}/meshes/camera_barrel.stl",
        ".11 .12 .14 1", specular=".45 .45 .50 1",
    )
    add_shape_visual(
        cam_link, "lens_bezel_visual", "cylinder",
        {"radius": "0.0135", "length": "0.003"}, "0 0 0.0225 0 0 0",
        ".22 .24 .28 1", specular=".55 .55 .60 1",
    )
    add_shape_visual(
        cam_link, "lens_glass_visual", "cylinder",
        {"radius": "0.0105", "length": "0.0012"}, "0 0 0.0241 0 0 0",
        ".10 .36 .56 1", specular=".85 .92 1.0 1",
    )
    add_shape_collision(
        cam_link, "camera_collision", "sphere", {"radius": "0.016"}, "0 0 0.004 0 0 0",
    )
    add_camera_sensor(cam_link, "camera", c["camera"], "/hf_2603/camera")

    # 两轴关节：外轴 yaw (+X)、内轴 pitch (-Y)，范围 ±13°，限速 30°/s
    add_joint(
        model, "yaw_joint", "mount_link", "yaw_arm_link",
        c["kinematics"]["yaw_axis"], c["yaw_limits_deg"], c["max_rate_dps"],
    )
    add_joint(
        model, "pitch_joint", "yaw_arm_link", "camera_link",
        c["kinematics"]["pitch_axis"], c["pitch_limits_deg"], c["max_rate_dps"],
    )

    # 独立自包含单光两轴控制插件
    plugin = elem(
        model, "plugin", filename="gz-hf-2603-controller", name="hf_2603::GimbalController"
    )
    settings = dict(
        yaw_joint="yaw_joint",
        pitch_joint="pitch_joint",
        mount_link="mount_link",
        camera_link="camera_link",
        camera_sensor="camera",
        mount_mode="upright",
        command_topic="/hf_2603/command",
        telemetry_topic="/hf_2603/telemetry",
        command_result_topic="/hf_2603/command_result",
        image_topic="/hf_2603/camera",
        control_rate=100,
        tracking_backend="sim_truth",
        telemetry_config=f"{MODEL_URI}/controller/service/telemetry.json",
        max_rate_dps=c["max_rate_dps"],
        max_acc_dps2=c["max_acc_dps2"],
        servo_kp=c.get("servo_kp", 4),
        yaw_min_deg=c["yaw_limits_deg"][0],
        yaw_max_deg=c["yaw_limits_deg"][1],
        pitch_min_deg=c["pitch_limits_deg"][0],
        pitch_max_deg=c["pitch_limits_deg"][1],
        truth_max_range_m=c.get("truth_max_range_m", 500),
    )
    for k, v in settings.items():
        elem(plugin, k, v)
    if c.get("los_observer_cg_model") is not None:
        elem(plugin, "los_observer_cg_model", vector(c["los_observer_cg_model"]))
    for target_name in c.get("truth_target_names", []):
        elem(plugin, "sim_truth_target_name", target_name)

    ET.indent(sdf, space="  ")
    ET.ElementTree(sdf).write(ROOT / "model.sdf", encoding="utf-8", xml_declaration=True)
    generate_preview_worlds(model)
    print(f"已生成 hf-2603 模型与预览世界：{ROOT}")


if __name__ == "__main__":
    generate()
