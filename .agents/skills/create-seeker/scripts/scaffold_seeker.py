#!/usr/bin/env python3
"""导引头仿真组件目录骨架与参数真源初始化工具。

严格基于仓库内经过实际开发验证的两套标杆基线：
- 两轴导引头 -> 统一参考 aisheng-d75（单光型号同样基于 aisheng-d75 裁剪掉附加长焦镜头）
- 捷联导引头 -> 统一参考 jielian-A2416A

强制要求显式传入 --appearance-ref，防止在未获人工确认时静默默认模型外观。
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import shutil

REPO_ROOT = Path(__file__).resolve().parents[4]
BASELINE_DIRS = frozenset({"aisheng-d75", "jielian-A2416A"})


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def validate_identifiers(dir_name: str, model_name: str) -> None:
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]*", dir_name):
        raise ValueError(f"非法的目录名：{dir_name}（只允许英文、数字、._-）")
    if dir_name in BASELINE_DIRS:
        raise ValueError(f"禁止覆盖已验证标杆模型目录：{dir_name}")
    if not re.fullmatch(r"[a-z][a-z0-9_]*", model_name):
        raise ValueError(f"非法的模型名：{model_name}（须为小写下划线标识符）")


def validate_appearance_combination(arch: str, appearance_ref: str) -> None:
    if arch == "two-axis" and appearance_ref == "jielian-A2416A":
        raise ValueError(
            "机构与外观不匹配：两轴导引头不能引用捷联固定圆柱 jielian-A2416A；"
            "请指定 aisheng-d75（单光将基于 aisheng-d75 裁剪长焦镜头）或 custom")
    if arch == "strapdown" and appearance_ref == "aisheng-d75":
        raise ValueError(
            "机构与外观不匹配：捷联导引头无机械框架，不能引用 aisheng-d75 两轴网格；"
            "请指定 jielian-A2416A 或 custom")


def copy_d75_cad_assets(dest_dir: Path) -> dict[str, str]:
    src_root = REPO_ROOT / "models/gimbals/aisheng-d75"
    props_path = src_root / "cad/properties.json"
    if not props_path.is_file():
        raise FileNotFoundError(f"找不到 aisheng-d75 CAD 属性文件：{props_path}")
    props = json.loads(props_path.read_text(encoding="utf-8"))

    baseline: dict[str, str] = {}
    cad_files = ("cad/motion_head.step", "cad/motion_head.step.json", "cad/properties.json")
    for rel in cad_files:
        src = src_root / rel
        if src.is_file():
            dst = dest_dir / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)
            baseline[f"models/gimbals/aisheng-d75/{rel}"] = sha256_file(src)

    for rel, expected_hash in props.get("sha256", {}).items():
        src = src_root / rel
        if not src.is_file():
            raise FileNotFoundError(f"缺少 aisheng-d75 CAD 导出文件：{src}")
        actual_hash = sha256_file(src)
        if actual_hash != expected_hash:
            raise ValueError(f"aisheng-d75 源资产哈希校验失败：{src}")
        dst = dest_dir / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        baseline[f"models/gimbals/aisheng-d75/{rel}"] = actual_hash
    return baseline


def write_d75_based_scaffold(
    dest_dir: Path,
    model_name: str,
    optics: str,
    transport: str,
    appearance_ref: str,
    control_port: int,
    rtsp_port: int,
    mass_kg: float,
) -> dict[str, str]:
    for sub in (
        "cad",
        "meshes",
        "common",
        "controller/include",
        "controller/src",
        "gateway",
        "ground_station",
        "tools",
        "tests",
        "docs",
    ):
        (dest_dir / sub).mkdir(parents=True, exist_ok=True)

    baseline: dict[str, str] = {}
    if appearance_ref == "aisheng-d75":
        baseline = copy_d75_cad_assets(dest_dir)

    params: dict = {
        "housing_diameter_m": 0.084,
        "overall_height_m": 0.091,
        "body_height_m": 0.083,
        "flange_thickness_m": 0.008,
        "camera_diameter_m": 0.048,
        "camera_center_m": [0.015, 0, 0.056],
        "mass_kg": mass_kg,
        "mass_distribution": "uniform_effective_density_over_cad_solids",
        "kinematics": {
            "yaw_origin_m": [0, 0, 0.056],
            "yaw_axis": [1, 0, 0],
            "pitch_axis": [0, -1, 0],
        },
        "yaw_limits_deg": [-60, 60],
        "pitch_limits_deg": [-80, 30],
        "max_rate_dps": 60,
        "max_acc_dps2": 160,
        "servo_kp": 4,
        "truth_target_names": ["target_aircraft", "target_aircraft_2"],
        "los_observer_cg_model": [0, 0, 0],
        "camera": {
            "width": 1920,
            "height": 1080,
            "fps": 30,
            "hfov_deg": 38,
            "near_m": 0.005,
            "far_m": 30000,
            "sensor_offset_m": [0, 0, 0.0237],
            "sensor_rpy_rad": [0, -math.pi / 2, 0],
        },
    }
    if optics == "dual":
        params["tele_camera"] = {
            "width": 1920,
            "height": 1080,
            "fps": 30,
            "hfov_deg": 12.7,
            "near_m": 0.005,
            "far_m": 30000,
            "sensor_offset_m": [0.013, 0, 0.0225],
            "sensor_rpy_rad": [0, -math.pi / 2, 0],
        }
    (dest_dir / "parameters.json").write_text(
        json.dumps(params, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )

    session_block = ""
    if optics == "dual":
        session_block = (
            "\n[session]\n"
            "# 启动时激活的镜头：wide 或 tele\n"
            "lens = wide\n"
            "# true 时不发送启动镜头切换命令\n"
            "no_lens_switch = false\n"
        )
    gcs_ini = (
        "[network]\n"
        f"# 导引头/网关地址（传输协议：{transport.upper()}，二进制帧通信）\n"
        "host = 127.0.0.1\n"
        f"control_port = {control_port}\n"
        "\n[forward]\n"
        "# JSON 遥测外发目的地址，默认关闭，不进入 PX4 SITL\n"
        "ip = 127.0.0.1\n"
        "port = 9100\n"
        "\n[binary_forward]\n"
        "# 原始二进制遥测帧复检外发目的地址，默认关闭\n"
        "ip = 127.0.0.1\n"
        "port = 9000\n"
        "\n[video]\n"
        f"rtsp_url = rtsp://127.0.0.1:{rtsp_port}/{model_name}_1\n"
        f"{session_block}"
    )
    (dest_dir / "ground_station/config.ini").write_text(gcs_ini, encoding="utf-8")

    for pkg in ("common", "gateway", "ground_station"):
        (dest_dir / pkg / "__init__.py").write_text("", encoding="utf-8")

    return baseline


def write_strapdown_scaffold(
    dest_dir: Path,
    dir_name: str,
    model_name: str,
    transport: str,
    control_port: int,
    rtsp_port: int,
    mass_kg: float,
) -> dict[str, str]:
    for sub in (
        "common",
        "protocol",
        "src",
        "gateway",
        "video",
        "ground_station",
        "scripts",
        "tests",
        "worlds",
        "docs",
    ):
        (dest_dir / sub).mkdir(parents=True, exist_ok=True)

    width_px, height_px = 1920, 1080
    hfov_deg, vfov_deg = 37.0, 21.0
    fx_px = width_px / (2.0 * math.tan(math.radians(hfov_deg) / 2.0))
    fy_px = height_px / (2.0 * math.tan(math.radians(vfov_deg) / 2.0))
    marker_name = f"{model_name.upper()}_LOCATION_MARKER"

    if transport == "tcp":
        network_block = (
            "\n[network]\n"
            "# SITL 优先默认使用 TCP 服务端流式承载二进制协议（兼容串口协议网络映射）\n"
            "transport = tcp\n"
            "bind = 0.0.0.0\n"
            f"port = {control_port}\n"
            "telemetry_hz = 100\n"
        )
    else:
        network_block = (
            "\n[network]\n"
            "transport = udp\n"
            "udp_bind = 127.0.0.1\n"
            f"udp_port = {control_port}\n"
            "peer_timeout_s = 2.0\n"
            "telemetry_hz = 100\n"
        )

    params_ini = (
        f"# {dir_name} 捷联式导引头仿真参数。长度单位为 m，角度单位为 deg。\n"
        "[model]\n"
        f"name = {model_name}\n"
        "diameter_m = 0.060\n"
        "height_m = 0.060\n"
        f"mass_kg = {mass_kg:.4f}\n"
        "\n[optics]\n"
        f"width_px = {width_px}\n"
        f"height_px = {height_px}\n"
        "fps = 25\n"
        f"hfov_deg = {hfov_deg:g}\n"
        f"vfov_deg = {vfov_deg:g}\n"
        f"fx_px = {fx_px:.15g}\n"
        f"fy_px = {fy_px:.15g}\n"
        f"cx_px = {width_px // 2}\n"
        f"cy_px = {height_px // 2}\n"
        "near_clip_m = 0.005\n"
        "far_clip_m = 30000\n"
        "\n[tracking]\n"
        "target_names = target_aircraft,target_aircraft_2,target_aircraft_3,target_aircraft_4\n"
        "measurement_hz = 50\n"
        "auto_detection_range_m = 780\n"
        "manual_tracking_range_m = 1200\n"
        "lost_timeout_s = 2.5\n"
        "max_targets = 4\n"
        "misalignment_limit_deg = 20\n"
        "crosshair_max_speed_px_s = 400\n"
        "crosshair_timeout_s = 0.5\n"
        "gate_scale_min = 0.5\n"
        "gate_scale_max = 4.0\n"
        "\n[protocol]\n"
        f"command_topic = /{model_name}/command\n"
        f"telemetry_topic = /{model_name}/telemetry\n"
        f"command_result_topic = /{model_name}/command_result\n"
        f"{network_block}"
        "\n[video]\n"
        "rtsp_bind = 127.0.0.1\n"
        f"rtsp_port = {rtsp_port}\n"
        f"rtsp_mount = /{model_name}_1\n"
        "codec = H264\n"
        "bitrate_kbps = 2000\n"
        "\n[viewer]\n"
        "near_clip_m = 0.005\n"
        "sensitivity = 0.1\n"
        "\n[demo]\n"
        f"world_name = {model_name}_preview\n"
        f"marker_name = {marker_name}\n"
    )
    (dest_dir / "parameters.ini").write_text(params_ini, encoding="utf-8")

    gcs_ini = (
        "[network]\n"
        f"# 导引头网关端口（传输协议：{transport.upper()}，二进制帧通信）\n"
        "host = 127.0.0.1\n"
        f"port = {control_port}\n"
        "\n[forward]\n"
        "# JSON 外发目的地址，默认关闭，不进入 PX4 SITL\n"
        "ip = 127.0.0.1\n"
        "port = 9100\n"
        "\n[binary_forward]\n"
        "# 原始二进制遥测帧复检外发目的地址，默认关闭\n"
        "ip = 127.0.0.1\n"
        "port = 9000\n"
        "\n[video]\n"
        f"rtsp_url = rtsp://127.0.0.1:{rtsp_port}/{model_name}_1\n"
        f"width = {width_px}\n"
        f"height = {height_px}\n"
        "fps = 25\n"
        "\n[display]\n"
        "width = 960\n"
        "height = 540\n"
        f"window_title = {dir_name} 捷联导引头地面站\n"
    )
    (dest_dir / "ground_station/config.ini").write_text(gcs_ini, encoding="utf-8")

    for pkg in ("common", "protocol", "gateway", "video", "ground_station"):
        (dest_dir / pkg / "__init__.py").write_text("", encoding="utf-8")

    return {}


def write_common_metadata(
    dest_dir: Path,
    dir_name: str,
    model_name: str,
    arch: str,
    optics: str,
    transport: str,
    appearance_ref: str,
    baseline: dict[str, str],
) -> None:
    appearance_note = (
        f"{appearance_ref} (cropped tele lens)"
        if (appearance_ref == "aisheng-d75" and optics == "single")
        else appearance_ref
    )
    model_config = (
        '<?xml version="1.0"?>\n'
        "<model>\n"
        f"  <name>{model_name}</name>\n"
        "  <version>1.0</version>\n"
        '  <sdf version="1.9">model.sdf</sdf>\n'
        "  <description>\n"
        f"    {dir_name} ({arch}, {optics}-optics, appearance={appearance_note})\n"
        "  </description>\n"
        "</model>\n"
    )
    (dest_dir / "model.config").write_text(model_config, encoding="utf-8")

    impl_base = "aisheng-d75" if arch == "two-axis" else "jielian-A2416A"
    readme = (
        f"# {dir_name} 导引头仿真组件\n\n"
        f"- 机构形式：`{arch}`（工程实现基准：`{impl_base}`）\n"
        f"- 光学配置：`{optics}`\n"
        f"- 外观来源：`{appearance_note}`\n"
        f"- 外部传输：`{transport.upper()}`（二进制帧）\n"
        f"- 定位标志：`{model_name.upper()}_LOCATION_MARKER`（无碰撞体），浏览相机近裁剪 `0.005 m`、建议灵敏度 `0.1`\n"
    )
    (dest_dir / "README.md").write_text(readme, encoding="utf-8")

    manifest = {
        "dir_name": dir_name,
        "model_name": model_name,
        "arch": arch,
        "optics": optics,
        "transport": transport,
        "appearance_ref": appearance_ref,
        "appearance_note": appearance_note,
        "implementation_baseline": impl_base,
        "copied_source_sha256": baseline,
    }
    (dest_dir / ".source_baseline.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="初始化新导引头目录骨架与参数真源（强制要求显式指定外观方案）")
    parser.add_argument("--dir-name", required=True, help="目标目录名，如 aisheng-d65")
    parser.add_argument("--model-name", help="SDF 与话题下划线标识符，默认由 dir-name 派生")
    parser.add_argument("--arch", required=True, choices=("two-axis", "strapdown"), help="机构形式")
    parser.add_argument("--optics", default="single", choices=("single", "dual"), help="光学路数")
    parser.add_argument(
        "--transport",
        default="tcp",
        choices=("tcp", "udp"),
        help="传输层协议（SITL 默认优先 tcp，兼容串口协议映射；仅显式指定时使用 udp）",
    )
    parser.add_argument(
        "--appearance-ref",
        required=True,
        choices=("aisheng-d75", "jielian-A2416A", "custom"),
        help="必填：用户显式确认的外观来源（两轴单光同样选 aisheng-d75 并自动按单光裁剪长焦镜头，或选 custom）",
    )
    parser.add_argument("--control-port", type=int, default=8001, help="控制/遥测默认端口")
    parser.add_argument("--rtsp-port", type=int, default=8554, help="RTSP 默认端口")
    parser.add_argument("--mass-kg", type=float, help="仿真总质量 kg")
    parser.add_argument(
        "--target-root",
        default=str(REPO_ROOT / "models/gimbals"),
        help="生成根目录（默认仓库 models/gimbals，测试时可指向 /tmp）",
    )
    args = parser.parse_args(argv)

    model_name = args.model_name or re.sub(r"[^a-z0-9]+", "_", args.dir_name.lower()).strip("_")
    transport = args.transport
    mass_kg = args.mass_kg if args.mass_kg is not None else (0.24 if args.arch == "two-axis" else 0.05)
    if not math.isfinite(mass_kg) or mass_kg <= 0:
        raise ValueError("mass-kg 必须为有限正数")

    validate_identifiers(args.dir_name, model_name)
    validate_appearance_combination(args.arch, args.appearance_ref)

    dest_dir = Path(args.target_root).resolve() / args.dir_name
    if dest_dir.exists() and any(dest_dir.iterdir()):
        raise FileExistsError(f"目标目录已存在且非空，拒绝覆盖：{dest_dir}")
    dest_dir.mkdir(parents=True, exist_ok=True)

    if args.arch == "two-axis":
        baseline = write_d75_based_scaffold(
            dest_dir,
            model_name,
            args.optics,
            transport,
            args.appearance_ref,
            args.control_port,
            args.rtsp_port,
            mass_kg,
        )
    else:
        baseline = write_strapdown_scaffold(
            dest_dir,
            args.dir_name,
            model_name,
            transport,
            args.control_port,
            args.rtsp_port,
            mass_kg,
        )

    write_common_metadata(
        dest_dir,
        args.dir_name,
        model_name,
        args.arch,
        args.optics,
        transport,
        args.appearance_ref,
        baseline,
    )
    print(f"已初始化导引头骨架：{dest_dir}")
    print(f"  arch={args.arch} optics={args.optics} transport={transport} appearance={args.appearance_ref}")
    if baseline:
        print(f"  已从 aisheng-d75 只读复制并校验 {len(baseline)} 项 CAD/网格文件")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
