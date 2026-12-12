#!/usr/bin/env python3
"""导引头交付物静态契约与仓库规则校验器。

校验项目：
1. 仓库既有已跟踪基础模型（models/gimbals/* 与 models/vehicles/*）零意外修改；
2. 参数真源（两轴 parameters.json / 捷联 parameters.ini）数值与光学内参一致性、CAD SHA256；
3. model.sdf 关节与相机传感器数量契约（捷联 0 关节、两轴 2 个 revolute 关节、单/双相机）；
4. 预览世界无碰撞 *_LOCATION_MARKER 与浏览相机 near <= 0.005；
5. 必需交付文件、Shell 脚本语法（bash -n）与文档不含临时阶段编号。
"""
from __future__ import annotations

import argparse
import configparser
import hashlib
import json
import math
from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET

REPO_ROOT = Path(__file__).resolve().parents[4]
PHASE_PATTERN = re.compile(r"\bphase\s*[1-5]\b", re.IGNORECASE)


class Reporter:
    def __init__(self) -> None:
        self.failures: list[str] = []
        self.warnings: list[str] = []
        self.passes: list[str] = []

    def ok(self, msg: str) -> None:
        self.passes.append(msg)
        print(f"[PASS] {msg}")

    def warn(self, msg: str) -> None:
        self.warnings.append(msg)
        print(f"[WARN] {msg}")

    def fail(self, msg: str) -> None:
        self.failures.append(msg)
        print(f"[FAIL] {msg}")


def check_git_base_models(model_dir: Path, rep: Reporter) -> None:
    resolved_target = model_dir.resolve()
    tree_res = subprocess.run(
        ["git", "-C", str(REPO_ROOT), "ls-tree", "-d", "--name-only", "HEAD", "models/gimbals/", "models/vehicles/"],
        capture_output=True,
        text=True,
    )
    if tree_res.returncode != 0:
        rep.warn(f"无法读取 git 基础模型目录列表：{tree_res.stderr.strip()}")
        return
    paths_to_check = [
        rel.strip()
        for rel in tree_res.stdout.splitlines()
        if rel.strip() and (REPO_ROOT / rel.strip()).resolve() != resolved_target
    ]
    if not paths_to_check:
        return
    res = subprocess.run(
        ["git", "-C", str(REPO_ROOT), "status", "--porcelain", "--", *paths_to_check],
        capture_output=True,
        text=True,
    )
    if res.returncode != 0:
        rep.warn(f"无法执行 git 状态检查：{res.stderr.strip()}")
        return
    dirty = [line for line in res.stdout.splitlines() if line.strip()]
    if dirty:
        rep.fail("检测到既有已跟踪基础模型被修改：\n  " + "\n  ".join(dirty))
    else:
        rep.ok("既有已跟踪基础模型 Git 工作区零修改")


def check_d75_based_params(model_dir: Path, optics: str, rep: Reporter) -> None:
    pjson = model_dir / "parameters.json"
    if not pjson.is_file():
        rep.fail(f"缺少两轴参数文件：{pjson}")
        return
    data = json.loads(pjson.read_text(encoding="utf-8"))
    mass = data.get("mass_kg")
    rate = data.get("max_rate_dps")
    if type(mass) not in (int, float) or not math.isfinite(mass) or mass <= 0:
        rep.fail(f"mass_kg 非法：{mass}")
    if type(rate) not in (int, float) or not math.isfinite(rate) or rate <= 0:
        rep.fail(f"max_rate_dps 非法：{rate}")
    for key in ("yaw_limits_deg", "pitch_limits_deg"):
        lim = data.get(key)
        if not isinstance(lim, list) or len(lim) != 2 or not (lim[0] <= 0 <= lim[1]):
            rep.fail(f"{key} 必须为包含 0 的有序二元数组：{lim}")
    if "camera" not in data:
        rep.fail("parameters.json 缺少主相机 camera 配置")
    has_tele = "tele_camera" in data
    if optics == "dual" and not has_tele:
        rep.fail("双镜头两轴导引头缺少 tele_camera 配置")
    elif optics == "single" and has_tele:
        rep.fail("单镜头两轴导引头应裁剪掉 tele_camera 配置")
    else:
        rep.ok(f"parameters.json 机械限位与 {optics} 镜头配置合法")

    cad_props = model_dir / "cad/properties.json"
    if cad_props.is_file():
        props = json.loads(cad_props.read_text(encoding="utf-8"))
        mismatches = []
        for rel, expected in props.get("sha256", {}).items():
            fpath = model_dir / rel
            if not fpath.is_file():
                mismatches.append(f"缺失 {rel}")
            elif hashlib.sha256(fpath.read_bytes()).hexdigest() != expected:
                mismatches.append(f"哈希不一致 {rel}")
        if mismatches:
            rep.fail("CAD 导出资产校验失败：" + "; ".join(mismatches))
        else:
            rep.ok("CAD 导出网格 SHA256 校验通过")


def check_strapdown_params(model_dir: Path, rep: Reporter) -> None:
    pini = model_dir / "parameters.ini"
    if not pini.is_file():
        rep.fail(f"缺少捷联参数文件：{pini}")
        return
    cfg = configparser.ConfigParser(interpolation=None)
    cfg.read(pini, encoding="utf-8")
    required = ("model", "optics", "tracking", "protocol", "network", "video", "viewer", "demo")
    missing = [s for s in required if s not in cfg]
    if missing:
        rep.fail(f"parameters.ini 缺少分区：{', '.join(missing)}")
        return
    optics = cfg["optics"]
    w = optics.getint("width_px")
    h = optics.getint("height_px")
    hfov = optics.getfloat("hfov_deg")
    vfov = optics.getfloat("vfov_deg")
    fx = optics.getfloat("fx_px")
    fy = optics.getfloat("fy_px")
    expected_fx = w / (2.0 * math.tan(math.radians(hfov) / 2.0))
    expected_fy = h / (2.0 * math.tan(math.radians(vfov) / 2.0))
    if abs(fx - expected_fx) > 1e-4 or abs(fy - expected_fy) > 1e-4:
        rep.fail(f"光学内参不一致：fx={fx} (期望 {expected_fx:.4f}), fy={fy} (期望 {expected_fy:.4f})")
    elif cfg["tracking"].getfloat("manual_tracking_range_m") < cfg["tracking"].getfloat("auto_detection_range_m"):
        rep.fail("manual_tracking_range_m 不能小于 auto_detection_range_m")
    elif optics.getfloat("far_clip_m") <= optics.getfloat("near_clip_m"):
        rep.fail("far_clip_m 必须大于 near_clip_m")
    else:
        rep.ok("parameters.ini 分区、光学内参一致性与距离门限校验通过")


def check_model_sdf(model_dir: Path, arch: str, optics: str, rep: Reporter) -> None:
    sdf_path = model_dir / "model.sdf"
    if not sdf_path.is_file():
        rep.fail(f"缺少模型文件：{sdf_path}")
        return
    root = ET.parse(sdf_path).getroot()
    joints = root.findall(".//joint")
    revolute_joints = [j for j in joints if j.attrib.get("type") == "revolute"]
    if arch == "strapdown":
        if joints:
            rep.fail(f"捷联模型不应含任何 joint，当前发现 {len(joints)} 个")
        else:
            rep.ok("model.sdf 满足捷联 0 关节契约")
    else:
        if len(revolute_joints) != 2:
            rep.fail(f"两轴模型应含 2 个 revolute 关节，当前发现 {len(revolute_joints)} 个")
        else:
            rep.ok("model.sdf 满足两轴 2 个 revolute 关节契约")

    cameras = [s for s in root.findall(".//sensor") if s.attrib.get("type") == "camera"]
    expected_cams = 2 if optics == "dual" else 1
    if len(cameras) != expected_cams:
        rep.fail(f"相机传感器数量不符：期望 {expected_cams} 个，实际 {len(cameras)} 个")
    else:
        rep.ok(f"model.sdf 相机传感器数量正确（{expected_cams} 路）")


def check_preview_world(model_dir: Path, rep: Reporter) -> None:
    candidates = [
        model_dir / "tests/preview.world.sdf",
        model_dir / "worlds/preview.sdf",
    ]
    world_path = next((p for p in candidates if p.is_file()), None)
    if world_path is None:
        rep.fail("缺少预览世界文件（tests/preview.world.sdf 或 worlds/preview.sdf）")
        return
    root = ET.parse(world_path).getroot()
    markers = [
        m for m in root.findall(".//model")
        if m.attrib.get("name", "").endswith("_LOCATION_MARKER")
    ]
    if not markers:
        rep.fail(f"预览世界缺少 *_LOCATION_MARKER 定位标志：{world_path}")
    else:
        collisions = [c for m in markers for c in m.findall(".//collision")]
        if collisions:
            rep.fail(f"定位标志不应包含 <collision> 元素（发现 {len(collisions)} 个）")
        else:
            names = ", ".join(m.attrib.get("name", "") for m in markers)
            rep.ok(f"预览世界包含无碰撞定位标志：{names}")

    near_nodes = root.findall(".//gui//plugin[@filename='MinimalScene']//camera_clip/near")
    if not near_nodes or not near_nodes[0].text:
        rep.fail(f"预览世界缺少 MinimalScene 浏览相机 camera_clip/near 配置：{world_path}")
    else:
        near_val = float(near_nodes[0].text.strip())
        if near_val > 0.005 + 1e-9:
            rep.fail(f"浏览相机 near 裁剪过大：{near_val} m（要求 <= 0.005 m）")
        else:
            rep.ok(f"预览世界浏览相机近裁剪合格（near={near_val} m）")


def check_deliverables_and_docs(model_dir: Path, rep: Reporter) -> None:
    required_files = [
        "README.md",
        "model.config",
        "ground_station/config.ini",
        "ground_station/run.sh",
        "ground_station/stop.sh",
    ]
    missing = [rel for rel in required_files if not (model_dir / rel).is_file()]
    if missing:
        rep.fail("缺少必需交付文件：" + ", ".join(missing))
    else:
        rep.ok("必需交付入口文件齐备")

    shell_scripts = [
        p for p in [
            model_dir / "ground_station/run.sh",
            model_dir / "ground_station/stop.sh",
            model_dir / "tests/run_demo.sh",
            model_dir / "tests/run_preview.sh",
            model_dir / "scripts/run_services.sh",
        ]
        if p.is_file()
    ]
    for sh in shell_scripts:
        res = subprocess.run(["bash", "-n", str(sh)], capture_output=True, text=True)
        if res.returncode != 0:
            rep.fail(f"Shell 语法错误 {sh}：{res.stderr.strip()}")
    if shell_scripts:
        rep.ok(f"Shell 入口脚本语法检查通过（共 {len(shell_scripts)} 个）")

    doc_files = [model_dir / "README.md"] + sorted((model_dir / "docs").glob("*.md"))
    bad_docs = []
    for doc in doc_files:
        if doc.is_file():
            text = doc.read_text(encoding="utf-8", errors="replace")
            if PHASE_PATTERN.search(text):
                bad_docs.append(str(doc.relative_to(model_dir)))
    if bad_docs:
        rep.fail("文档包含禁止的临时阶段命名（phase1~phase5）：" + ", ".join(bad_docs))
    else:
        rep.ok("文档清洁度检查通过（无临时阶段命名）")

    check_limits = model_dir / "tests/check_limits.py"
    if check_limits.is_file():
        text = check_limits.read_text(encoding="utf-8", errors="replace")
        if "--control-port" in text:
            rep.ok("tests/check_limits.py 支持 --control-port 端口覆盖")
        else:
            rep.warn("tests/check_limits.py 建议支持 --control-port，避免宿主机端口冲突")


def check_zero_cross_references(
    model_dir: Path, assembly_dir: Path | None, rep: Reporter
) -> None:
    """扫描新建组件与载机装配目录，确保与仓库其他导引头型号零代码/插件耦合。"""
    gimbals_root = REPO_ROOT / "models/gimbals"
    forbidden: set[str] = set()
    if gimbals_root.is_dir():
        for entry in gimbals_root.iterdir():
            if not entry.is_dir() or entry.name.startswith("."):
                continue
            if entry.resolve() == model_dir.resolve():
                continue
            forbidden.add(entry.name)
            forbidden.add(entry.name.replace("-", "_"))
            forbidden.add(entry.name.replace("-", "_").lower())
    if model_dir.name not in ("two_axis_pod", "aisheng-d75"):
        forbidden.add("two_axis::GimbalController")

    if not forbidden:
        rep.ok("零跨型号引用审计跳过（无可比对兄弟型号）")
        return

    pattern = re.compile(
        r"(?<![A-Za-z0-9_])(" + "|".join(re.escape(tok) for tok in sorted(forbidden, key=len, reverse=True)) + r")(?![A-Za-z0-9_])"
    )
    skip_dirs = {"docs", "build", "runtime", "__pycache__", "results", ".git", "cad"}
    skip_files = {"README.md", ".source_baseline.json"}
    code_suffixes = {".py", ".cc", ".hh", ".h", ".sdf", ".json", ".ini", ".sh"}

    roots = [model_dir]
    if assembly_dir is not None:
        roots.append(assembly_dir)

    hits: list[str] = []
    for root in roots:
        for path in sorted(root.rglob("*")):
            if not path.is_file():
                continue
            rel = path.relative_to(root)
            if any(part in skip_dirs for part in rel.parts) or path.name in skip_files:
                continue
            if path.suffix not in code_suffixes and path.name != "CMakeLists.txt":
                continue
            text = path.read_text(encoding="utf-8", errors="replace")
            for lineno, line in enumerate(text.splitlines(), 1):
                match = pattern.search(line)
                if match:
                    hits.append(f"{root.name}/{rel}:{lineno} ({match.group(1)})")
                    if len(hits) >= 20:
                        break
            if len(hits) >= 20:
                break

    if hits:
        rep.fail("检测到跨型号代码/插件耦合引用：\n  " + "\n  ".join(hits))
    else:
        scope = model_dir.name + (f" + {assembly_dir.name}" if assembly_dir else "")
        rep.ok(f"零跨型号引用静态审计通过（{scope}）")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="校验导引头组件交付物与仓库契约")
    parser.add_argument("--model-dir", required=True, help="待校验导引头目录路径")
    parser.add_argument("--assembly-dir", default="", help="可选载机装配目录路径（如 assembledmodels/rocket_<name>）")
    parser.add_argument("--arch", required=True, choices=("two-axis", "strapdown"), help="机构形式")
    parser.add_argument("--optics", default="single", choices=("single", "dual"), help="光学路数")
    parser.add_argument("--skip-git-check", action="store_true", help="跳过既有基础模型 Git 零修改检查")
    args = parser.parse_args(argv)

    model_dir = Path(args.model_dir).resolve()
    if not model_dir.is_dir():
        print(f"[FAIL] 目录不存在：{model_dir}")
        return 1
    assembly_dir = Path(args.assembly_dir).resolve() if args.assembly_dir else None
    if assembly_dir is not None and not assembly_dir.is_dir():
        print(f"[FAIL] 载机装配目录不存在：{assembly_dir}")
        return 1

    rep = Reporter()
    if not args.skip_git_check:
        check_git_base_models(model_dir, rep)
    if args.arch == "two-axis":
        check_d75_based_params(model_dir, args.optics, rep)
    else:
        check_strapdown_params(model_dir, rep)
    check_model_sdf(model_dir, args.arch, args.optics, rep)
    check_preview_world(model_dir, rep)
    check_deliverables_and_docs(model_dir, rep)
    check_zero_cross_references(model_dir, assembly_dir, rep)

    print(
        f"\n汇总：{len(rep.passes)} 通过，{len(rep.warnings)} 警告，{len(rep.failures)} 失败"
    )
    return 0 if not rep.failures else 1


if __name__ == "__main__":
    raise SystemExit(main())
