#!/usr/bin/env python3
"""YC_vision 赛场相机参数快速调整流水线。

用途：到达比赛场地后，用尽量短的时间重新确定相机曝光/帧率、传统阈值/通道/ratio
（或 YOLO score），生成一份新的赛场配置，并做只读预览验证。

安全边界（脚本写死）：
  * 不创建 send_enable / 不传 --send，不向云台发送任何控制指令；
  * 生成配置强制 aimer.auto_fire=false、fire_controller.keep_friction=false；
  * 只使用相机抓拍/录制/离线回放/只读预览，不开启自动开火；
  * 不修改 --base 指定的原配置，新配置写到 configs/venue_<时间戳>.yaml。

用法示例：
  python3 scripts/venue_camera_setup.py                       # 交互式全流程（推荐）
  python3 scripts/venue_camera_setup.py --yes                 # 全部接受脚本推荐
  python3 scripts/venue_camera_setup.py --fast --fps 100 --exposure-ms 8
  python3 scripts/venue_camera_setup.py --apply-only --fps 100 --exposure-ms 8 \
      --threshold 180 --channel enemy                         # 不打开相机，直接生成配置
  python3 scripts/venue_camera_setup.py --dry-run --yes       # 不碰相机，检查配置生成
"""

from __future__ import annotations

import argparse
import copy
import csv
import json
import os
import re
import shutil
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Iterable

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_BASE = ROOT / "configs" / "sentry_test.yaml"
YOLO_PRETRAIN_TEMPLATE = ROOT / "configs" / "sentry_hik_yolo_pretrain.yaml"
LIVE_BENCH_DIR = Path("/home/saobing/yc_live_bench")
DEFAULT_PREVIEW_BIN = LIVE_BENCH_DIR / "preview_serial"

# 预设：(标签, fps, exposure_us)。曝光上限受帧周期约束；gain 上限 12 dB。
CAMERA_PRESETS = [
    ("40fps/16ms", 40, 16000),
    ("60fps/12ms", 60, 12000),
    ("60fps/10ms", 60, 10000),
    ("80fps/8ms", 80, 8000),
    ("100fps/8ms", 100, 8000),
    ("120fps/6ms", 120, 6000),
    ("120fps/4ms", 120, 4000),
]

# 传统检测扫描候选：蓝色灯条优先走 enemy(蓝)通道；gray 留作强光/特殊场地兜底。
DEFAULT_CHANNELS = ["enemy", "gray"]
DEFAULT_THRESHOLDS = {
    "enemy": [140, 160, 180, 200, 220],
    "gray": [150, 170, 190, 210, 230],
    "blue": [140, 160, 180, 200, 220],
    "red": [140, 160, 180, 200, 220],
    "max": [140, 160, 180, 200, 220],
}
DEFAULT_RATIOS = [(1.5, 3.6), (1.0, 5.0), (1.4, 3.6)]
DEFAULT_YOLO_THRESHOLDS = [0.25, 0.30, 0.35, 0.40]

# 生成配置时强制写入的推荐安全/稳定性参数（来自 2026-12-28 bench）。
RECOMMENDED_MAX_OBS_RATIO = 3.40
RECOMMENDED_RECOVERY_REPROJ = 2.50
RECOMMENDED_TENTATIVE_MISSED = 2
DEFAULT_MIN_PLATE_Z = -0.50


# ---------------------------------------------------------------------------
# 终端输出与交互
# ---------------------------------------------------------------------------
def banner(title: str) -> None:
    print("\n" + "=" * 74)
    print(title)
    print("=" * 74, flush=True)


def tip(text: str) -> None:
    print(f"\n提示：{text}", flush=True)


def note(text: str) -> None:
    print(f"  [说明] {text}", flush=True)


def warn(text: str) -> None:
    print(f"  [注意] {text}", flush=True)


class Context:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.interactive = not args.yes and sys.stdin.isatty()
        self.timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.base_cfg: dict[str, Any] = {}
        self.base_path = Path(args.base).resolve()
        if args.session_dir:
            self.session_dir = Path(args.session_dir).resolve()
        elif LIVE_BENCH_DIR.exists():
            self.session_dir = LIVE_BENCH_DIR / "venue_sessions" / f"venue_{self.timestamp}"
        else:
            self.session_dir = ROOT / "runs" / f"venue_{self.timestamp}"
        self.out_config = (
            Path(args.out_config).resolve()
            if args.out_config
            else ROOT / "configs" / f"venue_{self.timestamp}.yaml"
        )
        self.artifacts: dict[str, Any] = {
            "session_dir": str(self.session_dir),
            "base_config": str(self.base_path),
            "out_config": str(self.out_config),
            "camera_scan": [],
            "detector_sweep": [],
            "selected": {},
            "verify": None,
            "warnings": [],
            "mock_verify": False,
        }

    def ask_enter(self, text: str) -> None:
        if self.interactive:
            try:
                input("\n" + text + "（按 Enter 继续，Ctrl-C 取消）...")
            except EOFError:
                pass
        else:
            print("\n" + text + "（非交互/--yes：自动继续）", flush=True)

    def ask_choice(self, prompt: str, default: int, count: int) -> int:
        if not self.interactive:
            return default
        while True:
            try:
                ans = input(f"\n{prompt} [1-{count}，Enter=推荐 {default + 1}]：").strip()
            except EOFError:
                return default
            if not ans:
                return default
            if ans.lower() in ("q", "quit", "exit"):
                raise KeyboardInterrupt
            try:
                idx = int(ans) - 1
            except ValueError:
                print("  请输入编号。")
                continue
            if 0 <= idx < count:
                return idx
            print(f"  编号需在 1-{count} 之间。")


# ---------------------------------------------------------------------------
# 工具执行与解析
# ---------------------------------------------------------------------------
def tool_env(log_dir: Path) -> dict[str, str]:
    env = os.environ.copy()
    mvs = "/opt/MVS/lib/64"
    env["LD_LIBRARY_PATH"] = mvs + (":" + env["LD_LIBRARY_PATH"] if env.get("LD_LIBRARY_PATH") else "")
    env["MVCAM_COMMON_RUNENV"] = mvs
    env["MVCAM_SDK_PATH"] = "/opt/MVS"
    env["YC_LOG_DIR"] = str(log_dir)
    env.pop("YC_BENCH_RECORD_DIR", None)  # 本流水线不录制 bench raw/annotated/jsonl
    return env


def run_tool(
    ctx: Context,
    cmd: list[str],
    log_path: Path,
    timeout: float,
    echo: bool = False,
) -> tuple[int, str]:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    env = tool_env(ctx.session_dir / "logs")
    header = f"$ (cwd={ROOT}) {' '.join(str(c) for c in cmd)}\n"
    try:
        cp = subprocess.run(
            [str(c) for c in cmd],
            cwd=str(ROOT),
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=timeout,
        )
        rc = cp.returncode
        out = cp.stdout or ""
    except subprocess.TimeoutExpired as exc:
        rc = 124
        raw = exc.stdout or ""
        out = raw.decode(errors="ignore") if isinstance(raw, bytes) else raw
        out += f"\n[TIMEOUT] 超过 {timeout:.0f}s，已终止。\n"
    except FileNotFoundError as exc:
        rc = 127
        out = f"[NOT FOUND] {exc}\n"
    log_path.write_text(header + out, encoding="utf-8")
    if echo:
        tail = "\n".join(out.strip().splitlines()[-8:])
        if tail:
            print(tail)
    return rc, out


def parse_exposure(text: str) -> dict[str, float] | None:
    m = re.search(
        r"\[exposure\]\s+mean=([\d.]+)/255\s+p50=(\d+)\s+p90=(\d+)\s+p99=(\d+)\s+>=250=([\d.]+)%",
        text,
    )
    if not m:
        return None
    return {
        "mean": float(m.group(1)),
        "p50": int(m.group(2)),
        "p90": int(m.group(3)),
        "p99": int(m.group(4)),
        "sat250": float(m.group(5)),
    }


def parse_offline(text: str) -> dict[str, Any] | None:
    m = re.search(
        r"frames=(\d+)\s+detection_rate=([\d.]+)%\s+armors=(\d+)\s+solved=(\d+)\s+"
        r"target_rate=([\d.]+)%\s+control=(\d+)\s+fire=(\d+)\s+"
        r"avg_reproj=([\d.]+)px\s+avg_distance=([\d.]+)m",
        text,
    )
    t = re.search(
        r"all_ids=(\d+)\s+confirmed_ids=(\d+)\s+selected_ids=(\d+)\s+selected_changes=(\d+)\s*\|"
        r"\s*states tracking=(\d+)\s+temp_lost=(\d+)\s+lost=(\d+)",
        text,
    )
    if not m or not t:
        return None
    d: dict[str, Any] = {
        "frames": int(m.group(1)),
        "detection_rate": float(m.group(2)),
        "armors": int(m.group(3)),
        "solved": int(m.group(4)),
        "target_rate": float(m.group(5)),
        "control": int(m.group(6)),
        "fire": int(m.group(7)),
        "avg_reproj": float(m.group(8)),
        "avg_distance": float(m.group(9)),
        "all_ids": int(t.group(1)),
        "confirmed_ids": int(t.group(2)),
        "selected_ids": int(t.group(3)),
        "selected_changes": int(t.group(4)),
        "tracking": int(t.group(5)),
        "temp_lost": int(t.group(6)),
        "lost": int(t.group(7)),
    }
    total = max(1, d["tracking"] + d["temp_lost"] + d["lost"])
    d["track_frac"] = d["tracking"] / total
    # 启发式“建议分”：目标率高、tracking 高、切换/ID/重投影少。
    d["score"] = (
        d["target_rate"]
        + 25.0 * d["track_frac"]
        - 2.0 * d["selected_changes"]
        - 0.5 * d["all_ids"]
        - 0.2 * d["avg_reproj"]
        - 0.05 * (d["temp_lost"] + d["lost"])
    )
    return d


def parse_live(text: str) -> dict[str, Any]:
    lines = [l for l in text.splitlines() if "[live] fps=" in l]
    fps = [float(x) for x in re.findall(r"\[live\] fps=([\d.]+)", text)]
    lat = [float(x) for x in re.findall(r"latency=([\d.]+)ms", text)]
    armors = [int(x) for x in re.findall(r"armors=(\d+)", text)]
    states = re.findall(r"target=(\w+)", text)
    sends = re.findall(r"send=(\d)", text)
    fires = re.findall(r"fire=(\w+)", text)
    exit_m = re.search(r"\[live\] exit, frames=(\d+)", text)
    return {
        "log_lines": len(lines),
        "fps_mean": round(float(np.mean(fps[-8:])), 1) if fps else 0.0,
        "fps_tail": fps[-4:],
        "latency_mean": round(float(np.mean(lat[-8:])), 1) if lat else 0.0,
        "armors": {str(k): armors.count(k) for k in sorted(set(armors))},
        "states": {s: states.count(s) for s in sorted(set(states))},
        "send_any": any(x == "1" for x in sends),
        "fire_any": any(x.lower() == "true" for x in fires),
        "exit_frames": int(exit_m.group(1)) if exit_m else None,
    }


def analyze_image(path: Path) -> dict[str, Any] | None:
    img = cv2.imread(str(path))
    if img is None:
        return None
    b, g, r = cv2.split(img)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    return {
        "mean": round(float(gray.mean()), 1),
        "p99": int(np.percentile(gray, 99)),
        "sat250": round(float((gray >= 250).mean() * 100.0), 2),
        "blue180": int((b > 180).sum()),
        "blue200": int((b > 200).sum()),
        "blue220": int((b > 220).sum()),
        "blue_dom": int(((b.astype(np.int16) - np.maximum(r, g).astype(np.int16)) > 40).sum()),
    }


# ---------------------------------------------------------------------------
# 配置读写与参数构建
# ---------------------------------------------------------------------------
def load_yaml(path: Path) -> dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        raise ValueError(f"配置不是 YAML 映射: {path}")
    for key in ("camera", "detector", "tracker", "aimer"):
        if key not in data or not isinstance(data[key], dict):
            raise ValueError(f"基础配置缺少 {key} 段: {path}")
    return data


class _FlowListDumper(yaml.SafeDumper):
    """映射用块风格、序列用行内风格，兼容项目自带的简化 YAML 解析器。

    基础配置里的 camera_matrix / distort_coeffs / R_* / classes 都是行内列表
    [a, b, c]；项目 C++ 的 YAML 解析器不接受块状 "- a" 序列，因此这里统一把
    Python list 输出成 flow style。
    """


def _represent_list(dumper: yaml.SafeDumper, data: list[Any]) -> yaml.SequenceNode:
    return dumper.represent_sequence("tag:yaml.org,2002:seq", data, flow_style=True)


_FlowListDumper.add_representer(list, _represent_list)


def dump_yaml(cfg: dict[str, Any], path: Path, header: Iterable[str] = ()) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = []
    for line in header:
        lines.append("# " + line if line else "#")
    if lines:
        lines.append("")
    body = yaml.dump(
        cfg,
        Dumper=_FlowListDumper,
        sort_keys=False,
        allow_unicode=True,
        default_flow_style=False,
        width=120,
    )
    path.write_text("\n".join(lines) + body, encoding="utf-8")
    # 立即回读校验，避免写出格式坏掉的配置。
    load_yaml(path)


def validate_camera(fps: int, exposure_us: int, gain_db: float) -> list[str]:
    warnings: list[str] = []
    if fps < 1 or fps > 249:
        raise ValueError(f"fps 需在 1–249 之间（当前 {fps}）")
    period_us = 1e6 / fps
    if exposure_us < 100:
        raise ValueError(f"曝光需 ≥100 us（当前 {exposure_us}）")
    if exposure_us > period_us * 0.98:
        warnings.append(
            f"曝光 {exposure_us} us 超过 {fps} fps 帧周期的 98%（{period_us:.0f} us）；"
            "相机可能自动限帧或无法达到目标帧率。"
        )
    if gain_db < 0 or gain_db > 12.0:
        warnings.append(f"gain {gain_db} dB 超出 0–12 dB；相机实际会钳位到 12 dB。")
    if fps > 120:
        warnings.append(f"{fps} fps 超过我们实测过的 120 fps；请确认 USB/相机支持，扫描会实测。")
    return warnings


def apply_camera(cfg: dict[str, Any], fps: int, exposure_us: int, gain_db: float) -> None:
    cam = cfg.setdefault("camera", {})
    hik = cam.setdefault("hikrobot", {})
    hik["fps"] = fps
    hik["exposure_us"] = exposure_us
    hik["gain_db"] = gain_db
    cam["exposure_ms"] = round(exposure_us / 1000.0, 3)
    cam["gain"] = gain_db


def apply_common(
    cfg: dict[str, Any],
    armor_width: float,
    min_plate_z: float | None,
    z_gate: bool,
) -> None:
    """写入安全项、11D 门限和 bench 验证过的推荐参数。"""
    cfg["aimer"]["auto_fire"] = False
    cfg["fire_controller"]["keep_friction"] = False
    cfg.setdefault("solver", {})["small_armor_width"] = float(armor_width)
    tracker = cfg.setdefault("tracker", {})
    vehicle = tracker.setdefault("vehicle", {})
    vehicle["max_observation_ratio"] = RECOMMENDED_MAX_OBS_RATIO
    vehicle["recovery_max_reprojection_error_px"] = RECOMMENDED_RECOVERY_REPROJ
    vehicle["tentative_max_missed_frames"] = RECOMMENDED_TENTATIVE_MISSED
    if z_gate:
        vehicle["min_plate_z_m"] = (
            float(min_plate_z) if min_plate_z is not None else DEFAULT_MIN_PLATE_Z
        )
    else:
        vehicle["min_plate_z_m"] = -1.0e9


def apply_traditional(
    cfg: dict[str, Any],
    channel: str,
    threshold: float,
    min_ratio: float,
    max_ratio: float,
) -> None:
    det = cfg.setdefault("detector", {})
    det["backend"] = "traditional"
    det["threshold_channel"] = channel
    det["threshold"] = float(threshold)
    det["min_armor_ratio"] = float(min_ratio)
    det["max_armor_ratio"] = float(max_ratio)
    # 灯条级反光抑制：下方反光与上方真灯条水平对齐时忽略下方灯条（2026-12-29）。
    det["suppress_reflections"] = True


def yolo_template() -> dict[str, Any]:
    if YOLO_PRETRAIN_TEMPLATE.exists():
        try:
            base = load_yaml(YOLO_PRETRAIN_TEMPLATE)
            y = base.get("detector", {}).get("yolo")
            if isinstance(y, dict):
                return copy.deepcopy(y)
        except Exception:
            pass
    return {
        "model": "models/pretrain_rmcv_768/armor_obb_openvino.xml",
        "input_size": [768, 768],
        "classes": ["blue_small", "blue_big", "red_small", "red_big"],
        "imagenet_normalize": True,
        "score_threshold": 0.35,
        "nms_iou": 0.45,
        "max_detections": 30,
        "threads": 4,
        "device": "CPU",
    }


def infer_yolo_size(model: str, fallback: int = 768) -> int:
    m = re.search(r"(512|640|768|960)", Path(model).name + " " + model)
    return int(m.group(1)) if m else fallback


def apply_yolo(
    cfg: dict[str, Any],
    model: str,
    size: int,
    score_threshold: float,
) -> None:
    det = cfg.setdefault("detector", {})
    det["backend"] = "yolo"
    y = yolo_template()
    y["model"] = model
    y["input_size"] = [int(size), int(size)]
    y["classes"] = ["blue_small", "blue_big", "red_small", "red_big"]
    y["imagenet_normalize"] = True
    y["score_threshold"] = float(score_threshold)
    y["nms_iou"] = 0.45
    y["max_detections"] = 30
    y["threads"] = 4
    y["device"] = "CPU"
    det["yolo"] = y


def build_camera_config(
    base: dict[str, Any],
    fps: int,
    exposure_us: int,
    gain_db: float,
    armor_width: float,
    min_plate_z: float | None,
    z_gate: bool,
) -> dict[str, Any]:
    cfg = copy.deepcopy(base)
    apply_common(cfg, armor_width, min_plate_z, z_gate)
    apply_camera(cfg, fps, exposure_us, gain_db)
    # 相机扫描阶段不依赖检测参数；写一套安全默认，避免基础配置缺字段。
    apply_traditional(cfg, "enemy", 180.0, 1.5, 3.6)
    return cfg


def build_eval_config(
    base: dict[str, Any],
    camera: dict[str, Any],
    ctx: Context,
    backend: str,
    *,
    channel: str = "enemy",
    threshold: float = 180.0,
    min_ratio: float = 1.5,
    max_ratio: float = 3.6,
    yolo_model: str = "",
    yolo_size: int = 768,
    score_threshold: float = 0.35,
) -> dict[str, Any]:
    args = ctx.args
    cfg = copy.deepcopy(base)
    apply_common(cfg, args.armor_width, args.min_plate_z, not args.no_z_gate)
    apply_camera(cfg, int(camera["fps"]), int(camera["exposure_us"]), float(camera["gain_db"]))
    if backend == "yolo":
        apply_yolo(cfg, yolo_model, yolo_size, score_threshold)
        # 传统字段也填一套，方便切换回传统时无需改其他参数；backend 保持 yolo。
        td = cfg["detector"]
        td["threshold_channel"] = "enemy"
        td["threshold"] = 180.0
        td["min_armor_ratio"] = 1.5
        td["max_armor_ratio"] = 3.6
        td["suppress_reflections"] = True
    else:
        apply_traditional(cfg, channel, threshold, min_ratio, max_ratio)
    return cfg


# ---------------------------------------------------------------------------
# 各阶段
# ---------------------------------------------------------------------------
def preflight(ctx: Context) -> None:
    banner("Step 0/6  预检与安全确认")
    print("本流水线会按顺序完成：")
    print("  1) 预检  2) 相机 fps/曝光扫描  3) 录制 2 秒参考片段")
    print("  4) 检测参数扫参（传统阈值/通道/ratio 或 YOLO score）")
    print("  5) 生成赛场配置  6) 只读预览验证 + 报告")
    print("\n安全边界：")
    print("  * 全程不创建 send_enable、不向云台发送控制、不开启自动开火；")
    print("  * 生成配置强制 auto_fire=false、keep_friction=false；")
    print("  * 只使用相机抓拍/录制/离线回放/只读预览；不改 --base 原配置。")
    print("\n现场请先确认：云台转动范围内无人/线缆，手放在 SWA 上可随时上拨。")
    print("若只是重新调相机参数，保持 SWA 在手动/IDLE 即可。\n")

    ctx.base_cfg = load_yaml(ctx.base_path)
    print(f"基础配置：{ctx.base_path}")
    cam = ctx.base_cfg.get("camera", {})
    hik = cam.get("hikrobot", {})
    print(
        f"当前相机：fps={hik.get('fps')} exposure_us={hik.get('exposure_us')} "
        f"gain_db={hik.get('gain_db')} size={hik.get('width')}x{hik.get('height')}"
    )
    det = ctx.base_cfg.get("detector", {})
    print(
        f"当前检测：backend={det.get('backend', 'traditional')} "
        f"threshold={det.get('threshold')} channel={det.get('threshold_channel', 'gray')}"
    )
    gimbal = ctx.base_cfg.get("gimbal", {})
    port = gimbal.get("port")
    mock = gimbal.get("mock", False)
    if mock:
        print("当前云台：gimbal.mock=true（只读离线/台架模式）")
    elif port and not Path(str(port)).exists():
        msg = f"云台串口不存在：{port}；只读预览时会自动用 mock 云台配置替代。"
        warn(msg)
        ctx.artifacts["warnings"].append(msg)
    else:
        print(f"当前云台：真实串口 {port}")

    if not (ROOT / "build").exists():
        raise RuntimeError("未找到 build/，请先在仓库根目录编译：cmake -S . -B build && cmake --build build -j")
    tools = {
        "snapshot": ROOT / "build/camera_snapshot_test",
        "record": ROOT / "build/camera_record_test",
        "offline": ROOT / "build/auto_aim_offline_test",
    }
    missing = [k for k, v in tools.items() if not v.exists()]
    if missing:
        msg = f"缺少编译工具：{', '.join(missing)}；请先 cmake --build build"
        if ctx.args.apply_only or ctx.args.dry_run:
            warn(msg)
            ctx.artifacts["warnings"].append(msg)
        else:
            raise RuntimeError(msg)
    print(f"输出目录：{ctx.session_dir}")
    print(f"新配置将写入：{ctx.out_config}（不会覆盖基础配置）")
    if ctx.args.dry_run:
        note("--dry-run：不打开相机、不运行外部工具；只生成配置/报告/命令清单。")
    ctx.ask_enter("确认现场安全、靶车/灯条已准备好后开始")


def run_snapshot(ctx: Context, cfg: dict[str, Any], tag: str) -> dict[str, Any] | None:
    snap_dir = ctx.session_dir / "snapshots"
    snap_dir.mkdir(parents=True, exist_ok=True)
    tmp_cfg = ctx.session_dir / "tmp_configs" / f"scan_{tag}.yaml"
    dump_yaml(
        cfg,
        tmp_cfg,
        header=[
            "自动生成的扫描临时配置（可删除）",
            f"tag={tag}",
        ],
    )
    cmd = [
        ROOT / "build/camera_snapshot_test",
        tmp_cfg,
        snap_dir,
        f"scan_{tag}",
        "--interval",
        "0.25",
        "--max",
        "1",
    ]
    log = ctx.session_dir / "logs" / f"snapshot_{tag}.log"
    rc, out = run_tool(ctx, cmd, log, timeout=20)
    exp = parse_exposure(out)
    images = sorted(snap_dir.glob(f"scan_{tag}_*.png"))
    img_stats = analyze_image(images[-1]) if images else None
    if exp is None or img_stats is None:
        warn(f"抓拍失败/未解析到曝光统计（{tag}，rc={rc}）；请看日志 {log}")
        if not images:
            return None
        exp = {"mean": img_stats["mean"], "p50": 0, "p90": 0, "p99": img_stats["p99"], "sat250": img_stats["sat250"]}
    row = {
        "tag": tag,
        "fps": int(cfg["camera"]["hikrobot"]["fps"]),
        "exposure_us": int(cfg["camera"]["hikrobot"]["exposure_us"]),
        "gain_db": float(cfg["camera"]["hikrobot"]["gain_db"]),
        "image": str(images[-1]) if images else "",
        **exp,
        **{k: img_stats[k] for k in ("blue180", "blue200", "blue220", "blue_dom")},
    }
    # 以 analyze_image 的均值/饱和占比为准（与 [exposure] 口径一致）。
    row["mean"] = img_stats["mean"]
    row["p99"] = img_stats["p99"]
    row["sat250"] = img_stats["sat250"]
    return row


def stage_camera_scan(ctx: Context) -> dict[str, Any]:
    banner("Step 1/6  相机 fps / 曝光扫描")
    args = ctx.args
    if args.apply_only:
        fps = args.fps or int(ctx.base_cfg["camera"]["hikrobot"].get("fps", 40))
        exp = int(args.exposure_ms * 1000) if args.exposure_ms else int(
            ctx.base_cfg["camera"]["hikrobot"].get("exposure_us", 16000)
        )
        gain = args.gain_db if args.gain_db is not None else float(
            ctx.base_cfg["camera"]["hikrobot"].get("gain_db", 12.0)
        )
        for w in validate_camera(fps, exp, gain):
            warn(w)
            ctx.artifacts["warnings"].append(w)
        print(f"--apply-only：跳过相机扫描，使用 fps={fps} exposure={exp}us gain={gain}dB")
        cam = {"fps": fps, "exposure_us": exp, "gain_db": gain}
        ctx.artifacts["selected"]["camera"] = cam
        return cam

    if args.fps and args.exposure_ms and not args.force_scan:
        fps = int(args.fps)
        exp = int(round(args.exposure_ms * 1000))
        gain = args.gain_db if args.gain_db is not None else float(
            ctx.base_cfg["camera"]["hikrobot"].get("gain_db", 12.0)
        )
        warns = validate_camera(fps, exp, gain)
        for w in warns:
            warn(w)
            ctx.artifacts["warnings"].append(w)
        print(f"已指定相机参数：fps={fps} exposure={exp}us gain={gain}dB（跳过扫描）")
        cam = {"fps": fps, "exposure_us": exp, "gain_db": gain}
        ctx.artifacts["selected"]["camera"] = cam
        return cam

    presets = CAMERA_PRESETS
    if args.presets:
        presets = []
        for item in args.presets.split(","):
            item = item.strip()
            if not item:
                continue
            m = re.match(r"^(\d+(?:\.\d+)?)/(\d+(?:\.\d+)?)$", item)
            if not m:
                raise ValueError(f"--presets 格式应为 fps/exposure_ms，例如 40/16,60/10；收到 {item}")
            fps = int(float(m.group(1)))
            exp = int(round(float(m.group(2)) * 1000))
            presets.append((f"{fps}fps/{m.group(2)}ms", fps, exp))
    gain = args.gain_db if args.gain_db is not None else float(
        ctx.base_cfg["camera"]["hikrobot"].get("gain_db", 12.0)
    )
    if args.gain_db is not None and args.gain_db > 12.0:
        warn("gain_db 超过相机上限 12 dB，将按 12 dB 使用。")
        gain = 12.0

    tip(
        "请把靶车放在画面中央约 2–3 m，灯条点亮，保持不动。脚本会依次切换 "
        + "、".join(x[0] for x in presets)
        + f" 抓拍各 1 帧，约 {len(presets) * 2 + 2} 秒；每档相机重启、画面短暂中断是正常的。"
    )
    tip(
        "选档逻辑：优先更高帧率；要求蓝灯过曝像素 ≥ 40fps/16ms 基线的 75%、画面均值 ≥ 基线 65%。"
        "若画面过曝（>=250 占比高）可提高帧率/缩短曝光；太暗则降低帧率/加曝光。"
        "gain 上限 12 dB，脚本不会超过。"
    )
    ctx.ask_enter("准备好后开始相机扫描")

    rows: list[dict[str, Any]] = []
    for label, fps, exp in presets:
        if args.dry_run:
            rows.append(
                {
                    "tag": label,
                    "fps": fps,
                    "exposure_us": exp,
                    "gain_db": gain,
                    "mean": 0.0,
                    "p99": 0,
                    "sat250": 0.0,
                    "blue180": 0,
                    "blue200": 0,
                    "blue220": 0,
                    "blue_dom": 0,
                    "image": "",
                    "dry_run": True,
                }
            )
            print(f"  [dry-run] {label}: 将抓拍 1 帧")
            continue
        cfg = build_camera_config(
            ctx.base_cfg, fps, exp, gain, args.armor_width, args.min_plate_z, not args.no_z_gate
        )
        for w in validate_camera(fps, exp, gain):
            if w not in ctx.artifacts["warnings"]:
                warn(w)
                ctx.artifacts["warnings"].append(w)
        row = run_snapshot(ctx, cfg, f"{fps}fps_{exp}us")
        if row is not None:
            rows.append(row)
            print(
                f"  {label:12s} mean={row['mean']:5.1f} p99={row['p99']:3d} "
                f"sat250={row['sat250']:4.1f}% blue>180={row['blue180']:5d} "
                f"blue>200={row['blue200']:5d}",
                flush=True,
            )

    ctx.artifacts["camera_scan"] = rows
    if not rows or all(r.get("dry_run") for r in rows):
        # dry-run/无相机时给默认选择
        fps = args.fps or 60
        exp = int(round(args.exposure_ms * 1000)) if args.exposure_ms else 10000
        print(f"\n未获得实拍数据，使用默认：fps={fps} exposure={exp}us")
        cam = {"fps": int(fps), "exposure_us": int(exp), "gain_db": gain}
        ctx.artifacts["selected"]["camera"] = cam
        return cam

    print("\n相机扫描结果：")
    print(
        f"{'#':>2}  {'配置':12s} {'fps':>4s} {'曝光us':>7s} {'mean':>6s} {'p99':>4s} "
        f"{'>=250%':>7s} {'blue180':>8s} {'blue200':>8s}"
    )
    for i, r in enumerate(rows):
        print(
            f"{i + 1:>2}  {r['tag']:12s} {r['fps']:>4d} {r['exposure_us']:>7d} "
            f"{r['mean']:>6.1f} {r['p99']:>4d} {r['sat250']:>6.1f}% "
            f"{r['blue180']:>8d} {r['blue200']:>8d}"
        )

    baseline = next((r for r in rows if r["fps"] == 40 and r["exposure_us"] == 16000), rows[0])
    target_like = baseline["blue180"] >= 200
    if not target_like:
        warn(
            "扫描时画面里蓝灯像素很少（baseline blue>180 < 200）：可能靶车没在画面内、"
            "灯条没亮，或环境太暗。蓝灯统计会偏低，本次推荐仅作亮度参考。"
        )
        ctx.artifacts["warnings"].append("相机扫描时未见明显蓝灯，蓝灯统计偏低")
    ok = []
    for r in rows:
        if target_like:
            if (
                r["blue180"] >= 0.75 * baseline["blue180"]
                and r["blue200"] >= 0.50 * baseline["blue200"]
                and r["mean"] >= 0.65 * baseline["mean"]
            ):
                ok.append(r)
        else:
            if r["mean"] >= 0.65 * baseline["mean"] and r["p99"] >= 0.75 * baseline["p99"]:
                ok.append(r)
    if ok:
        rec = max(ok, key=lambda r: (r["fps"], r["exposure_us"]))
    else:
        rec = baseline
    rec_idx = rows.index(rec)
    reason = (
        "满足“蓝灯/亮度不下滑”的最高帧率候选"
        if ok and target_like
        else ("亮度不下降的最高帧率候选" if ok else "没有候选满足亮度/蓝灯门槛，回退 40fps/16ms 基线")
    )
    print(f"\n脚本推荐：{rec['tag']}（{reason}）")
    if rec["fps"] >= 100:
        note("高帧率下画面均值会下降；请检查靶车灯条仍清晰、无严重拖影。")
    idx = ctx.ask_choice("选择相机参数", rec_idx, len(rows))
    sel = rows[idx]
    cam = {"fps": sel["fps"], "exposure_us": sel["exposure_us"], "gain_db": sel["gain_db"]}
    ctx.artifacts["selected"]["camera"] = cam
    ctx.artifacts["camera_baseline"] = baseline
    ctx.artifacts["camera_recommend"] = rec["tag"]
    return cam


def stage_record(ctx: Context, cam: dict[str, Any]) -> tuple[Path | None, int, int]:
    banner("Step 2/6  录制参考片段（2 秒）")
    args = ctx.args
    fps = int(cam["fps"])
    if args.clip_path:
        clip = Path(args.clip_path).resolve()
        if not clip.exists():
            raise FileNotFoundError(f"--clip-path 不存在：{clip}")
        cap = cv2.VideoCapture(str(clip))
        n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        cap.release()
        n = n if n > 0 else int(round(fps * args.clip_seconds))
        eval_frames = args.eval_frames or min(n, 120)
        print(f"使用已有片段：{clip}（{n} 帧），离线回放前 {min(n, eval_frames)} 帧。")
        return clip, n, min(n, eval_frames)

    if args.skip_record or args.skip_tune or args.apply_only:
        note("已跳过录制/扫参（--skip-record / --apply-only）。")
        return None, 0, 0

    clip_dir = ctx.session_dir / "clips"
    clip_dir.mkdir(parents=True, exist_ok=True)
    clip = clip_dir / f"ref_{fps}fps_{cam['exposure_us']}us.avi"
    max_frames = int(round(fps * args.clip_seconds))
    tip(
        f"接下来录制 {args.clip_seconds:.1f} 秒参考片段（{fps} fps，约 {max_frames} 帧）："
        "请让靶车保持在画面内、距离约 2–3 m；可缓慢左右移动/旋转 1 次，"
        "让跟踪器看到板间切换。录制期间不要挡住镜头。"
    )
    ctx.ask_enter("准备好后开始录制")
    if args.dry_run:
        note(f"[dry-run] 将录制 {clip}")
        return None, 0, 0
    cmd = [
        ROOT / "build/camera_record_test",
        ctx.session_dir / "tmp_configs" / "record.yaml",
        clip,
        str(max_frames),
        str(fps),
    ]
    # 写一份当前相机参数的临时配置给录制工具。
    cfg = build_camera_config(
        ctx.base_cfg,
        fps,
        int(cam["exposure_us"]),
        float(cam["gain_db"]),
        args.armor_width,
        args.min_plate_z,
        not args.no_z_gate,
    )
    dump_yaml(cfg, ctx.session_dir / "tmp_configs" / "record.yaml", header=["录制临时配置"])
    log = ctx.session_dir / "logs" / "record.log"
    rc, out = run_tool(ctx, cmd, log, timeout=max(20.0, args.clip_seconds + 12.0), echo=True)
    if rc != 0 or not clip.exists() or clip.stat().st_size == 0:
        warn(f"录制失败（rc={rc}）；请查看 {log}。后续将跳过扫参，使用命令行/默认检测参数。")
        ctx.artifacts["warnings"].append("参考片段录制失败，跳过检测扫参")
        return None, 0, 0
    cap = cv2.VideoCapture(str(clip))
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    cap.release()
    eval_frames = args.eval_frames or min(max(n, 1), 120)
    eval_frames = min(eval_frames, max(n, 1))
    print(f"已录制：{clip}（{n} 帧）；将用前 {eval_frames} 帧离线扫参。")
    return clip, n, eval_frames


def print_sweep_table(rows: list[dict[str, Any]], kind: str) -> None:
    print(f"\n{'#':>2}  {'参数':34s} {'目标率':>7s} {'检出率':>7s} {'tracking':>8s} "
          f"{'temp/lost':>9s} {'IDs':>4s} {'切换':>4s} {'reproj':>7s} {'建议分':>7s}")
    for i, r in enumerate(rows):
        if kind == "traditional":
            label = f"{r['channel']} th={r['threshold']:.0f} ratio={r['min_ratio']:.1f}-{r['max_ratio']:.1f}"
        else:
            label = f"YOLO score={r['score_threshold']:.2f} {r.get('yolo_size', '')}"
        print(
            f"{i + 1:>2}  {label:34s} {r['target_rate']:>6.1f}% {r['detection_rate']:>6.1f}% "
            f"{r['tracking']:>8d} {r['temp_lost']:>4d}/{r['lost']:<4d} {r['all_ids']:>4d} "
            f"{r['selected_changes']:>4d} {r['avg_reproj']:>6.2f} {r['score']:>7.1f}"
        )


def run_offline_eval(
    ctx: Context,
    cfg: dict[str, Any],
    clip: Path,
    frames: int,
    fps: int,
    tag: str,
    timeout: float = 45.0,
) -> dict[str, Any] | None:
    tmp_cfg = ctx.session_dir / "tmp_configs" / f"eval_{tag}.yaml"
    dump_yaml(cfg, tmp_cfg, header=["自动生成的离线回放临时配置"])
    cmd = [
        ROOT / "build/auto_aim_offline_test",
        tmp_cfg,
        clip,
        str(frames),
        f"--fixed-fps={fps}",
    ]
    log = ctx.session_dir / "logs" / f"eval_{tag}.log"
    rc, out = run_tool(ctx, cmd, log, timeout=timeout)
    metrics = parse_offline(out)
    if metrics is None:
        warn(f"离线回放失败/未解析（{tag}，rc={rc}）；日志：{log}")
        return None
    if metrics["fire"] > 0:
        warn("离线回放出现 fire>0，请检查配置；本脚本强制 auto_fire=false。")
    return metrics


def stage_tune(
    ctx: Context,
    cam: dict[str, Any],
    clip: Path | None,
    eval_frames: int,
) -> dict[str, Any]:
    banner("Step 3/6  检测参数扫参")
    args = ctx.args
    default = {
        "backend": args.backend or "traditional",
        "channel": args.channel or "enemy",
        "threshold": float(args.threshold) if args.threshold is not None else 180.0,
        "min_ratio": float(args.min_armor_ratio),
        "max_ratio": float(args.max_armor_ratio),
        "score_threshold": float(args.score_threshold) if args.score_threshold is not None else 0.35,
        "yolo_model": args.yolo_model
        or str(ROOT / "models/pretrain_rmcv_768/armor_obb_openvino.xml"),
        "yolo_size": int(args.yolo_size) if args.yolo_size else infer_yolo_size(args.yolo_model or "768"),
    }
    if default["backend"] == "yolo" and not args.yolo_model:
        # 没有显式指定模型时，优先 512（实时性最好），否则 768。
        for cand in ("512", "768", "640"):
            p = ROOT / f"models/pretrain_rmcv_{cand}/armor_obb_openvino.xml"
            if p.exists():
                default["yolo_model"] = str(p)
                default["yolo_size"] = int(cand)
                break
    fps = int(cam["fps"])

    if args.skip_tune or args.apply_only:
        print("跳过扫参：使用命令行/默认检测参数。")
        ctx.artifacts["selected"]["detector"] = default
        return default

    if clip is None or eval_frames <= 0:
        warn("没有可用参考片段，跳过扫参；使用默认检测参数。")
        ctx.artifacts["warnings"].append("无参考片段，跳过检测扫参")
        ctx.artifacts["selected"]["detector"] = default
        return default

    tip(
        f"将用参考片段离线回放 {eval_frames} 帧（{fps} fps，{eval_frames / max(1, fps):.1f} 秒）："
        "每次只改一个检测参数，统计目标率、tracking/temp_lost/lost、track ID/切换、重投影和距离。"
    )
    note(
        "指标含义：target_rate=有跟踪目标帧占比；tracking/temp_lost/lost=跟踪状态帧数；"
        "IDs/切换=轨迹数量与选中目标切换次数（越少越稳）；reproj=平均重投影误差（越小越好）；"
        "建议分只是启发式排序，最终请结合现场观察。"
    )
    if default["backend"] == "yolo":
        return tune_yolo(ctx, cam, clip, eval_frames, default)
    return tune_traditional(ctx, cam, clip, eval_frames, default)


def traditional_preference_score(row: dict[str, Any]) -> float:
    """bench 验证的蓝通道基线优先：enemy/阈值180/ratio1.5–3.6 小幅加分。

    现场短片段上 gray 与 enemy 可能指标接近；蓝通道在 2.5 m 未过曝场景更稳，
    因此对 enemy 和默认阈值/ratio 给小幅偏好；只有 gray 明显更好时才会压过。
    """
    bonus = 0.0
    if row.get("channel") == "enemy":
        bonus += 2.0
        bonus -= 0.02 * abs(float(row.get("threshold", 180.0)) - 180.0)
    if abs(float(row.get("min_ratio", 1.5)) - 1.5) < 1e-6 and abs(float(row.get("max_ratio", 3.6)) - 3.6) < 1e-6:
        bonus += 0.2
    return float(row.get("score", 0.0)) + bonus


def tune_traditional(
    ctx: Context,
    cam: dict[str, Any],
    clip: Path,
    eval_frames: int,
    default: dict[str, Any],
) -> dict[str, Any]:
    args = ctx.args
    channels = [c.strip() for c in (args.channels or ",".join(DEFAULT_CHANNELS)).split(",") if c.strip()]
    fixed_thresholds = args.thresholds
    ratio0 = (default["min_ratio"], default["max_ratio"])
    rows: list[dict[str, Any]] = []
    seen: set[tuple[Any, ...]] = set()
    if args.dry_run:
        for ch in channels:
            for th in (fixed_thresholds or DEFAULT_THRESHOLDS.get(ch, [180])):
                rows.append(
                    {
                        **default,
                        "channel": ch,
                        "threshold": float(th),
                        "min_ratio": ratio0[0],
                        "max_ratio": ratio0[1],
                        "target_rate": 0.0,
                        "detection_rate": 0.0,
                        "tracking": 0,
                        "temp_lost": 0,
                        "lost": 0,
                        "all_ids": 0,
                        "selected_changes": 0,
                        "avg_reproj": 0.0,
                        "score": 0.0,
                        "dry_run": True,
                    }
                )
        print("[dry-run] 将扫描传统通道/阈值候选：")
        for r in rows:
            print(f"  {r['channel']} threshold={r['threshold']:.0f}")
        ctx.artifacts["detector_sweep"] = rows
        ctx.artifacts["selected"]["detector"] = default
        return default

    print(f"\n第一轮：通道 × 阈值（ratio 固定 {ratio0[0]:.1f}–{ratio0[1]:.1f}）")
    for ch in channels:
        thresholds = fixed_thresholds or DEFAULT_THRESHOLDS.get(ch, [180])
        for th in thresholds:
            key = (ch, float(th), ratio0[0], ratio0[1])
            if key in seen:
                continue
            seen.add(key)
            cfg = build_eval_config(
                ctx.base_cfg,
                cam,
                ctx,
                "traditional",
                channel=ch,
                threshold=float(th),
                min_ratio=ratio0[0],
                max_ratio=ratio0[1],
            )
            m = run_offline_eval(ctx, cfg, clip, eval_frames, int(cam["fps"]), f"trad_{ch}_{th}_{ratio0[0]}_{ratio0[1]}")
            if m is None:
                continue
            row = {**default, **m, "channel": ch, "threshold": float(th),
                   "min_ratio": ratio0[0], "max_ratio": ratio0[1]}
            row["score"] = traditional_preference_score(row)
            rows.append(row)
            print(
                f"  {ch:5s} th={th:>3.0f}: target={m['target_rate']:5.1f}% "
                f"det={m['detection_rate']:5.1f}% track={m['tracking']} "
                f"temp/lost={m['temp_lost']}/{m['lost']} ids={m['all_ids']} chg={m['selected_changes']}",
                flush=True,
            )

    if not rows:
        warn("所有传统候选都回放失败，使用默认检测参数。")
        ctx.artifacts["selected"]["detector"] = default
        return default

    # 第二轮：在最佳通道/阈值上扫 ratio（按 bench 偏好后的分数）。
    best1 = max(rows, key=lambda r: r["score"])
    print(f"\n第二轮：在 {best1['channel']} th={best1['threshold']:.0f} 上扫 armor ratio")
    for mn, mx in DEFAULT_RATIOS:
        key = (best1["channel"], float(best1["threshold"]), float(mn), float(mx))
        if key in seen:
            continue
        seen.add(key)
        cfg = build_eval_config(
            ctx.base_cfg, cam, ctx, "traditional",
            channel=best1["channel"], threshold=float(best1["threshold"]),
            min_ratio=float(mn), max_ratio=float(mx),
        )
        m = run_offline_eval(ctx, cfg, clip, eval_frames, int(cam["fps"]), f"trad_ratio_{mn}_{mx}")
        if m is None:
            continue
        row = {**default, **m, "channel": best1["channel"], "threshold": float(best1["threshold"]),
               "min_ratio": float(mn), "max_ratio": float(mx)}
        row["score"] = traditional_preference_score(row)
        rows.append(row)
        print(
            f"  ratio={mn:.1f}-{mx:.1f}: target={m['target_rate']:5.1f}% "
            f"det={m['detection_rate']:5.1f}% track={m['tracking']} "
            f"temp/lost={m['temp_lost']}/{m['lost']} ids={m['all_ids']} chg={m['selected_changes']}",
            flush=True,
        )

    ctx.artifacts["detector_sweep"] = rows
    print_sweep_table(rows, "traditional")
    best = max(rows, key=lambda r: r["score"])
    if best["target_rate"] < 5.0:
        warn(
            "所有候选目标率都很低（<5%）：可能片段里没有靶车/灯条、曝光太暗/过曝，"
            "或检测参数不合适。请先检查画面与相机档位；"
            "此时回退到推荐默认 enemy 通道 / threshold=180 / ratio=1.5–3.6，"
            "建议回看扫描时的图片后再确认。"
        )
        ctx.artifacts["warnings"].append("检测扫参目标率极低，可能片段内无有效目标")
        safe = next(
            (
                r for r in rows
                if r["channel"] == "enemy"
                and abs(r["threshold"] - 180.0) < 1e-6
                and abs(r["min_ratio"] - 1.5) < 1e-6
                and abs(r["max_ratio"] - 3.6) < 1e-6
            ),
            None,
        )
        if safe is not None:
            best = safe
        else:
            # 没有恰好 180/1.5-3.6 的行时，按通道 enemy、阈值最接近 180 选。
            en = [r for r in rows if r["channel"] == "enemy"] or rows
            best = min(en, key=lambda r: abs(r["threshold"] - 180.0))
        print(f"\n脚本推荐（无有效目标，回退默认）：{best['channel']} 通道，"
              f"threshold={best['threshold']:.0f}，ratio={best['min_ratio']:.1f}–{best['max_ratio']:.1f}")
    else:
        print(f"\n脚本推荐：{best['channel']} 通道，threshold={best['threshold']:.0f}，"
              f"ratio={best['min_ratio']:.1f}–{best['max_ratio']:.1f}")
    idx = ctx.ask_choice("选择传统检测参数", rows.index(best), len(rows))
    sel = rows[idx]
    selected = {
        **default,
        "channel": sel["channel"],
        "threshold": float(sel["threshold"]),
        "min_ratio": float(sel["min_ratio"]),
        "max_ratio": float(sel["max_ratio"]),
    }
    ctx.artifacts["selected"]["detector"] = selected
    return selected


def tune_yolo(
    ctx: Context,
    cam: dict[str, Any],
    clip: Path,
    eval_frames: int,
    default: dict[str, Any],
) -> dict[str, Any]:
    args = ctx.args
    model = Path(default["yolo_model"])
    if not model.is_absolute():
        model = ROOT / model
    if not model.exists():
        warn(f"YOLO 模型不存在：{model}；回退到传统检测扫参。")
        ctx.artifacts["warnings"].append(f"YOLO 模型不存在，回退传统: {model}")
        return tune_traditional(ctx, cam, clip, eval_frames, {**default, "backend": "traditional"})
    thresholds = args.score_thresholds or DEFAULT_YOLO_THRESHOLDS
    if isinstance(thresholds, str):
        thresholds = [float(x) for x in thresholds.split(",") if x.strip()]
    yolo_frames = min(eval_frames, args.yolo_eval_frames)
    tip(
        f"YOLO 模式：将用 {model.name}（输入 {default['yolo_size']}）回放前 {yolo_frames} 帧，"
        "扫 score threshold。YOLO 建议 512 用于实时（约 59 fps 无录制）；768 精度高但约 27 fps。"
    )
    rows: list[dict[str, Any]] = []
    if args.dry_run:
        for th in thresholds:
            rows.append({**default, "score_threshold": float(th), "yolo_size": default["yolo_size"],
                         "target_rate": 0.0, "detection_rate": 0.0, "tracking": 0,
                         "temp_lost": 0, "lost": 0, "all_ids": 0, "selected_changes": 0,
                         "avg_reproj": 0.0, "score": 0.0, "dry_run": True})
        print("[dry-run] 将扫描 YOLO score: " + ", ".join(f"{x:.2f}" for x in thresholds))
        ctx.artifacts["detector_sweep"] = rows
        ctx.artifacts["selected"]["detector"] = default
        return default
    for th in thresholds:
        cfg = build_eval_config(
            ctx.base_cfg, cam, ctx, "yolo",
            yolo_model=str(model.relative_to(ROOT)) if model.is_relative_to(ROOT) else str(model),
            yolo_size=int(default["yolo_size"]),
            score_threshold=float(th),
        )
        m = run_offline_eval(
            ctx, cfg, clip, yolo_frames, int(cam["fps"]), f"yolo_{th}",
            timeout=max(45.0, yolo_frames * 0.12 + 25.0),
        )
        if m is None:
            continue
        row = {**default, **m, "score_threshold": float(th), "yolo_size": int(default["yolo_size"])}
        rows.append(row)
        print(
            f"  score={th:.2f}: target={m['target_rate']:5.1f}% det={m['detection_rate']:5.1f}% "
            f"track={m['tracking']} temp/lost={m['temp_lost']}/{m['lost']} "
            f"ids={m['all_ids']} chg={m['selected_changes']}",
            flush=True,
        )
    if not rows:
        warn("YOLO 候选全部回放失败，使用默认 score；请查看日志。")
        ctx.artifacts["selected"]["detector"] = default
        return default
    ctx.artifacts["detector_sweep"] = rows
    print_sweep_table(rows, "yolo")
    best = max(rows, key=lambda r: r["score"])
    if best["target_rate"] < 5.0:
        warn(
            "YOLO 所有候选目标率都很低（<5%）：片段内可能无有效目标、曝光不合适，或模型域差距大。"
            "回退到默认 score=0.35；建议检查画面后再确认。"
        )
        ctx.artifacts["warnings"].append("YOLO 扫参目标率极低")
        safe = next((r for r in rows if abs(r["score_threshold"] - 0.35) < 1e-6), None)
        if safe is not None:
            best = safe
        print(f"\n脚本推荐（无有效目标，回退默认）：YOLO score={best['score_threshold']:.2f}")
    else:
        print(f"\n脚本推荐：YOLO score={best['score_threshold']:.2f}")
    idx = ctx.ask_choice("选择 YOLO score", rows.index(best), len(rows))
    sel = rows[idx]
    selected = {**default, "score_threshold": float(sel["score_threshold"])}
    ctx.artifacts["selected"]["detector"] = selected
    return selected


def stage_generate(
    ctx: Context,
    cam: dict[str, Any],
    det: dict[str, Any],
) -> Path:
    banner("Step 4/6  生成赛场配置")
    args = ctx.args
    cfg = copy.deepcopy(ctx.base_cfg)
    apply_common(cfg, args.armor_width, args.min_plate_z, not args.no_z_gate)
    apply_camera(cfg, int(cam["fps"]), int(cam["exposure_us"]), float(cam["gain_db"]))
    backend = det.get("backend", "traditional")
    if backend == "yolo":
        model = det.get("yolo_model") or ""
        mpath = Path(model)
        if not mpath.is_absolute():
            mpath = ROOT / mpath
        if not mpath.exists():
            raise FileNotFoundError(f"选定的 YOLO 模型不存在：{mpath}")
        apply_yolo(cfg, model, int(det.get("yolo_size", infer_yolo_size(model))), float(det.get("score_threshold", 0.35)))
        # 切回传统时无需再补字段：保留一套推荐的传统参数，但 backend 仍为 yolo。
        td = cfg["detector"]
        td["threshold_channel"] = "enemy"
        td["threshold"] = 180.0
        td["min_armor_ratio"] = 1.5
        td["max_armor_ratio"] = 3.6
        td["suppress_reflections"] = True
    else:
        apply_traditional(
            cfg,
            str(det.get("channel", "enemy")),
            float(det.get("threshold", 180.0)),
            float(det.get("min_ratio", 1.5)),
            float(det.get("max_ratio", 3.6)),
        )
    # 再确认安全项（防止基础配置里是 true）。
    cfg["aimer"]["auto_fire"] = False
    cfg["fire_controller"]["keep_friction"] = False

    header = [
        f"YC_vision 赛场配置（自动生成）",
        f"生成时间: {datetime.now().isoformat(timespec='seconds')}",
        f"基础配置: {ctx.base_path}",
        f"相机: {cam['fps']} fps / {cam['exposure_us']} us / {cam['gain_db']} dB",
        f"检测: backend={backend} "
        + (
            f"channel={det.get('channel')} threshold={det.get('threshold')} "
            f"ratio={det.get('min_ratio')}-{det.get('max_ratio')}"
            if backend != "yolo"
            else f"model={det.get('yolo_model')} score={det.get('score_threshold')}"
        ),
        f"安全: auto_fire=false, keep_friction=false；armor_width={args.armor_width}",
        "注意: 本配置未开启自动开火；闭环前请人工确认安全与 SWA，手放在 SWA 上。",
        "回滚: 基础配置未被修改；删除本文件即可；或重新运行本脚本。",
    ]
    dump_yaml(cfg, ctx.out_config, header=header)
    # session 内留一份副本。
    sess_cfg = ctx.session_dir / "config_used.yaml"
    shutil.copy2(ctx.out_config, sess_cfg)
    ctx.artifacts["out_config"] = str(ctx.out_config)
    ctx.artifacts["session_config"] = str(sess_cfg)

    # 打印关键差异
    print("\n关键参数（基础配置 → 新配置）：")
    old_hik = ctx.base_cfg.get("camera", {}).get("hikrobot", {})
    rows = [
        ("camera.fps", old_hik.get("fps"), cfg["camera"]["hikrobot"]["fps"]),
        ("camera.exposure_us", old_hik.get("exposure_us"), cfg["camera"]["hikrobot"]["exposure_us"]),
        ("camera.gain_db", old_hik.get("gain_db"), cfg["camera"]["hikrobot"]["gain_db"]),
        ("detector.backend", ctx.base_cfg.get("detector", {}).get("backend", "traditional"),
         cfg["detector"].get("backend", "traditional")),
        ("detector.threshold", ctx.base_cfg.get("detector", {}).get("threshold"),
         cfg["detector"].get("threshold")),
        ("detector.threshold_channel", ctx.base_cfg.get("detector", {}).get("threshold_channel", "gray"),
         cfg["detector"].get("threshold_channel")),
        ("detector.min_armor_ratio", ctx.base_cfg.get("detector", {}).get("min_armor_ratio"),
         cfg["detector"].get("min_armor_ratio")),
        ("detector.max_armor_ratio", ctx.base_cfg.get("detector", {}).get("max_armor_ratio"),
         cfg["detector"].get("max_armor_ratio")),
        ("solver.small_armor_width", ctx.base_cfg.get("solver", {}).get("small_armor_width"),
         cfg["solver"].get("small_armor_width")),
        ("tracker.vehicle.min_plate_z_m", ctx.base_cfg.get("tracker", {}).get("vehicle", {}).get("min_plate_z_m"),
         cfg["tracker"]["vehicle"].get("min_plate_z_m")),
        ("aimer.auto_fire", ctx.base_cfg.get("aimer", {}).get("auto_fire"), cfg["aimer"].get("auto_fire")),
        ("fire_controller.keep_friction", ctx.base_cfg.get("fire_controller", {}).get("keep_friction"),
         cfg["fire_controller"].get("keep_friction")),
    ]
    for k, old, new in rows:
        if old != new:
            print(f"  {k:34s} {str(old):>16s} → {new}")
    if backend == "yolo":
        print(f"  detector.yolo.model                {cfg['detector']['yolo']['model']}")
        print(f"  detector.yolo.score_threshold      {cfg['detector']['yolo']['score_threshold']}")
    print(f"\n已写入新配置：{ctx.out_config}")
    print(f"会话副本：{sess_cfg}（原配置未修改）")
    return ctx.out_config


def stage_verify(ctx: Context, config_path: Path) -> dict[str, Any] | None:
    banner("Step 5/6  只读预览验证（8 秒，不发送控制）")
    args = ctx.args
    if args.skip_verify or args.apply_only:
        note("已跳过只读预览验证（--skip-verify / --apply-only）。")
        return None
    preview_bin = Path(args.preview_bin) if args.preview_bin else DEFAULT_PREVIEW_BIN
    if not preview_bin.exists():
        warn(f"未找到 preview_serial：{preview_bin}；跳过只读预览。")
        note("可手动用 camera_record_test + auto_aim_offline_test 验证，或指定 --preview-bin。")
        ctx.artifacts["warnings"].append("未找到 preview_serial，跳过只读预览")
        return None

    # 云台串口不在时，用 mock 云台做只读验证；最终配置保持不变。
    cfg = load_yaml(config_path)
    gimbal = cfg.get("gimbal", {})
    verify_cfg_path = config_path
    if not gimbal.get("mock", False):
        port = gimbal.get("port", "")
        if not port or not Path(str(port)).exists():
            verify_cfg = copy.deepcopy(cfg)
            verify_cfg["gimbal"]["mock"] = True
            verify_cfg["imu"]["name"] = "mock"
            verify_cfg_path = ctx.session_dir / "verify_config_mock.yaml"
            dump_yaml(
                verify_cfg,
                verify_cfg_path,
                header=[
                    "只读验证临时配置：真实云台串口不可用，改用 mock 云台",
                    "最终配置仍是真实云台；本文件仅用于只读预览验证",
                ],
            )
            ctx.artifacts["mock_verify"] = True
            msg = f"云台串口 {port} 不存在：本次只读验证改用 mock 云台；最终配置仍为真实云台。"
            warn(msg)
            ctx.artifacts["warnings"].append(msg)

    tip(
        f"将运行 {args.verify_seconds:.0f} 秒只读预览：不创建 send_enable、不传 --send、"
        "不发云台控制、不开火；只统计 armors/target/FPS/latency。"
        "预览期间请把靶车保持在画面内约 2–3 m，不要开火、不要遮挡镜头。"
    )
    ctx.ask_enter("确认安全后开始只读预览")
    if args.dry_run:
        note(f"[dry-run] 将运行：{preview_bin} {verify_cfg_path} --max-seconds {args.verify_seconds:.0f}")
        return None
    frames_dir = ctx.session_dir / "frames"
    frames_dir.mkdir(parents=True, exist_ok=True)
    cmd = [
        preview_bin,
        verify_cfg_path,
        "--out",
        frames_dir,
        "--max-seconds",
        str(args.verify_seconds),
        "--preview-fps",
        "10",
        "--jpeg-quality",
        "80",
    ]
    log = ctx.session_dir / "logs" / "live_verify.log"
    rc, out = run_tool(ctx, cmd, log, timeout=args.verify_seconds + 12, echo=False)
    summary = parse_live(out)
    summary["rc"] = rc
    summary["log"] = str(log)
    summary["mock_gimbal"] = ctx.artifacts.get("mock_verify", False)
    print(
        f"\n只读预览：rc={rc} fps≈{summary['fps_mean']} latency≈{summary['latency_mean']}ms "
        f"armors={summary['armors']} states={summary['states']}"
    )
    print(f"安全校验：send=1 出现={summary['send_any']}  fire=true 出现={summary['fire_any']}")
    if summary["send_any"] or summary["fire_any"]:
        warn("检测到发送/开火标志！这不应发生：请立即停止并检查配置；本脚本从未创建 send_enable。")
        ctx.artifacts["warnings"].append("只读预览出现 send/fire 标志")
    elif rc != 0 and not summary["log_lines"]:
        warn(f"预览失败（rc={rc}）；请查看日志：{log}")
        ctx.artifacts["warnings"].append("只读预览失败")
    else:
        note("预览未启用发送/开火；如要闭环，需另行人工确认安全并手动启用发送。")
    if summary["armors"] and all(int(k) == 0 for k in summary["armors"]):
        warn("只读预览 armors 全为 0：靶车可能不在画面内、灯条未亮，或检测参数需复查。")
    ctx.artifacts["verify"] = summary
    return summary


# ---------------------------------------------------------------------------
# 报告
# ---------------------------------------------------------------------------
def md_table(headers: list[str], rows: list[list[Any]]) -> str:
    out = ["| " + " | ".join(headers) + " |",
           "|" + "|".join(["---"] * len(headers)) + "|"]
    for row in rows:
        out.append("| " + " | ".join(str(x) for x in row) + " |")
    return "\n".join(out)


def write_report(ctx: Context) -> Path:
    a = ctx.artifacts
    report_dir = ctx.session_dir / "reports"
    report_dir.mkdir(parents=True, exist_ok=True)
    report = report_dir / "venue_camera_setup_report.md"
    lines: list[str] = []
    lines.append(f"# 赛场相机参数调整报告（{ctx.timestamp}）\n")
    lines.append(f"- 基础配置：`{ctx.base_path}`")
    lines.append(f"- 新配置：`{ctx.out_config}`")
    lines.append(f"- 会话目录：`{ctx.session_dir}`")
    lines.append("- 安全边界：未发送云台控制、未开启自动开火；生成配置 `auto_fire=false`、`keep_friction=false`。\n")
    sel_cam = a.get("selected", {}).get("camera", {})
    sel_det = a.get("selected", {}).get("detector", {})
    lines.append("## 1. 最终选择\n")
    lines.append(md_table(
        ["项目", "值"],
        [
            ["相机 fps", sel_cam.get("fps")],
            ["曝光 (us)", sel_cam.get("exposure_us")],
            ["曝光 (ms)", round(sel_cam.get("exposure_us", 0) / 1000.0, 2)],
            ["gain (dB)", sel_cam.get("gain_db")],
            ["检测后端", sel_det.get("backend")],
            ["传统通道", sel_det.get("channel", "-")],
            ["传统阈值", sel_det.get("threshold", "-")],
            ["armor ratio", f"{sel_det.get('min_ratio', '-')}–{sel_det.get('max_ratio', '-')}"],
            ["YOLO 模型", sel_det.get("yolo_model", "-") if sel_det.get("backend") == "yolo" else "-"],
            ["YOLO score", sel_det.get("score_threshold", "-") if sel_det.get("backend") == "yolo" else "-"],
            ["small_armor_width", ctx.args.armor_width],
            ["min_plate_z_m", "off" if ctx.args.no_z_gate else (ctx.args.min_plate_z if ctx.args.min_plate_z is not None else DEFAULT_MIN_PLATE_Z)],
        ],
    ))
    lines.append("\n## 2. 相机扫描（fps × 曝光）\n")
    scan = a.get("camera_scan", [])
    if scan:
        lines.append(md_table(
            ["#", "配置", "fps", "曝光 us", "mean", "p99", ">=250%", "blue>180", "blue>200", "图像"],
            [
                [
                    i + 1, r["tag"], r["fps"], r["exposure_us"], r["mean"], r["p99"],
                    r["sat250"], r["blue180"], r["blue200"],
                    Path(r["image"]).name if r.get("image") else "dry-run/无",
                ]
                for i, r in enumerate(scan)
            ],
        ))
        base = a.get("camera_baseline")
        if base:
            lines.append(f"\n基线：{base['tag']}；脚本推荐：{a.get('camera_recommend', '-')}；最终选择：{sel_cam.get('fps')} fps / {sel_cam.get('exposure_us')} us。")
    else:
        lines.append("本次跳过相机扫描（--apply-only / 指定参数 / dry-run）。")
    lines.append("\n选择逻辑：优先更高帧率；蓝灯过曝像素 ≥ 基线 75%、画面均值 ≥ 基线 65%；gain 上限 12 dB。若扫描时靶车不在画面内，蓝灯统计偏低，需结合现场确认。\n")

    lines.append("## 3. 检测参数扫参\n")
    sweep = a.get("detector_sweep", [])
    if sweep:
        if sel_det.get("backend") == "yolo":
            lines.append(md_table(
                ["#", "score", "目标率", "检出率", "tracking", "temp/lost", "IDs", "切换", "reproj", "建议分"],
                [
                    [i + 1, f"{r['score_threshold']:.2f}", f"{r['target_rate']:.1f}%",
                     f"{r['detection_rate']:.1f}%", r["tracking"],
                     f"{r['temp_lost']}/{r['lost']}", r["all_ids"], r["selected_changes"],
                     f"{r['avg_reproj']:.2f}", f"{r['score']:.1f}"]
                    for i, r in enumerate(sweep)
                ],
            ))
        else:
            lines.append(md_table(
                ["#", "通道", "threshold", "ratio", "目标率", "检出率", "tracking", "temp/lost", "IDs", "切换", "reproj", "建议分"],
                [
                    [i + 1, r["channel"], f"{r['threshold']:.0f}",
                     f"{r['min_ratio']:.1f}-{r['max_ratio']:.1f}", f"{r['target_rate']:.1f}%",
                     f"{r['detection_rate']:.1f}%", r["tracking"],
                     f"{r['temp_lost']}/{r['lost']}", r["all_ids"], r["selected_changes"],
                     f"{r['avg_reproj']:.2f}", f"{r['score']:.1f}"]
                    for i, r in enumerate(sweep)
                ],
            ))
        lines.append("\n指标说明：target_rate=有跟踪目标帧占比；tracking/temp_lost/lost=跟踪状态帧数；"
                     "IDs/切换越少越稳；reproj 越小越好；建议分为启发式排序，需结合现场观察。\n")
    else:
        lines.append("本次未进行检测扫参（--skip-tune / 无片段 / --apply-only）。\n")

    lines.append("## 4. 只读预览验证\n")
    ver = a.get("verify")
    if ver:
        lines.append(md_table(
            ["项目", "结果"],
            [
                ["rc", ver.get("rc")],
                ["fps（末 8 秒均值）", ver.get("fps_mean")],
                ["latency (ms)", ver.get("latency_mean")],
                ["armors 分布", ver.get("armors")],
                ["target 状态", ver.get("states")],
                ["send=1 出现", ver.get("send_any")],
                ["fire=true 出现", ver.get("fire_any")],
                ["使用 mock 云台", ver.get("mock_gimbal")],
                ["日志", ver.get("log")],
            ],
        ))
        lines.append("\n只读预览不创建 `send_enable`、不发送云台控制。\n")
    else:
        lines.append("本次跳过只读预览（--skip-verify / --apply-only / 无 preview_serial / dry-run）。\n")

    if a.get("warnings"):
        lines.append("## 5. 警告与待确认项\n")
        for w in a["warnings"]:
            lines.append(f"- {w}")
        lines.append("")

    lines.append("## 6. 现场复核清单\n")
    lines.append("1. 相机档位：确认画面里灯条清晰、无严重拖影；帧率与曝光与最终选择一致。")
    lines.append("2. 检测参数：确认无跨板灯条误配、无地板反光被当成装甲板；黄框/绿框位置合理。")
    lines.append("3. 安全：`auto_fire=false`、`keep_friction=false`；脚本未发送控制；闭环前手放 SWA、确认周围安全。")
    lines.append("4. 上实车：先用 `sentry_main <新配置>` 或只读预览确认 armors/target/FPS；再按安全流程人工切 AUTO_AIM。")
    lines.append("5. 回滚：原基础配置未改动；删除新配置或重新运行本脚本即可。")
    lines.append("\n## 7. 产物\n")
    lines.append(f"- 新配置：`{ctx.out_config}`")
    lines.append(f"- 会话配置副本：`{ctx.session_dir / 'config_used.yaml'}`")
    lines.append(f"- 抓拍图：`{ctx.session_dir / 'snapshots'}`")
    lines.append(f"- 参考片段：`{ctx.session_dir / 'clips'}`")
    lines.append(f"- 日志：`{ctx.session_dir / 'logs'}`")
    lines.append(f"- 逐项 JSON：`{ctx.session_dir / 'summary.json'}`")
    report.write_text("\n".join(lines) + "\n", encoding="utf-8")

    # 机器可读摘要
    summary = dict(a)
    summary["args"] = vars(ctx.args)
    (ctx.session_dir / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2, default=str), encoding="utf-8"
    )
    # 扫描/扫参 CSV 便于表格查看
    if scan:
        with open(ctx.session_dir / "reports" / "camera_scan.csv", "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(scan[0].keys()))
            writer.writeheader()
            writer.writerows(scan)
    if sweep:
        keys = sorted({k for r in sweep for k in r.keys()})
        with open(ctx.session_dir / "reports" / "detector_sweep.csv", "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=keys)
            writer.writeheader()
            writer.writerows(sweep)
    return report


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------
def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="YC_vision 赛场相机参数快速调整流水线（只读，不发送云台控制/不开火）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "典型流程：\n"
            "  1) 到场地先运行交互式：python3 scripts/venue_camera_setup.py\n"
            "  2) 按提示把靶车放到画面中央 2–3m；脚本抓拍多档 fps/曝光，选最高可用帧率\n"
            "  3) 录 2 秒参考片段；脚本扫传统阈值/通道/ratio（或 YOLO score）\n"
            "  4) 生成 configs/venue_<时间戳>.yaml（不改原配置）\n"
            "  5) 8 秒只读预览验证（不创建 send_enable、不发控制、不开火）\n"
            "  6) 输出报告与回滚说明\n"
            "\n"
            "快速直接生成配置（不碰相机）：\n"
            "  python3 scripts/venue_camera_setup.py --apply-only --fps 100 --exposure-ms 8 \\\n"
            "      --threshold 180 --channel enemy --yes\n"
            "\n"
            "只跳过扫描/录制、直接指定参数但仍做只读验证：\n"
            "  python3 scripts/venue_camera_setup.py --fast --fps 100 --exposure-ms 8 --yes\n"
            "\n"
            "详细说明见 docs/赛场相机参数快速调整.md。\n"
        ),
    )
    p.add_argument("--base", default=str(DEFAULT_BASE), help="基础配置（默认 configs/sentry_test.yaml；不会被修改）")
    p.add_argument("--out-config", default="", help="新配置输出路径（默认 configs/venue_<时间戳>.yaml）")
    p.add_argument("--session-dir", default="", help="本次抓拍/片段/日志/报告目录")
    p.add_argument("--fps", type=int, default=None, help="指定相机 fps（不指定则扫描/沿用基础配置）")
    p.add_argument("--exposure-ms", type=float, default=None, help="指定曝光 ms（不指定则扫描/沿用基础配置）")
    p.add_argument("--gain-db", type=float, default=None, help="相机 gain dB（默认沿用基础配置；上限 12）")
    p.add_argument("--armor-width", type=float, default=0.135, help="small_armor_width（正式板 0.135；自制板约 0.130）")
    p.add_argument("--min-plate-z", type=float, default=None, help="反光 z 门下限（默认 -0.50；需按云台高度标定）")
    p.add_argument("--no-z-gate", action="store_true", help="关闭反光 z 门（min_plate_z_m=-1e9）")
    p.add_argument("--backend", choices=["traditional", "yolo"], default=None, help="检测后端（默认 traditional）")
    p.add_argument("--channel", default=None, help="传统通道：enemy|blue|red|gray|max（默认 enemy）")
    p.add_argument("--threshold", type=float, default=None, help="传统阈值（默认 180）")
    p.add_argument("--min-armor-ratio", type=float, default=1.5, help="传统 min_armor_ratio（默认 1.5）")
    p.add_argument("--max-armor-ratio", type=float, default=3.6, help="传统 max_armor_ratio（默认 3.6）")
    p.add_argument("--channels", default="", help="传统扫参通道列表，如 enemy,gray")
    p.add_argument("--thresholds", default="", help="传统扫参阈值列表，如 140,160,180,200,220")
    p.add_argument("--yolo-model", default="", help="YOLO 模型路径（默认按 512/768 预训练权重自动选）")
    p.add_argument("--yolo-size", type=int, default=None, help="YOLO 输入尺寸（默认从模型名推断）")
    p.add_argument("--score-threshold", type=float, default=None, help="YOLO 默认 score（默认 0.35）")
    p.add_argument("--score-thresholds", default="", help="YOLO 扫参 score 列表，如 0.25,0.30,0.35")
    p.add_argument("--clip-seconds", type=float, default=2.0, help="参考片段长度秒（默认 2.0）")
    p.add_argument("--clip-path", default="", help="使用已有视频做扫参（跳过录制）")
    p.add_argument("--eval-frames", type=int, default=0, help="离线扫参最多帧数（默认 min(片段帧数,120)）")
    p.add_argument("--yolo-eval-frames", type=int, default=60, help="YOLO 扫参最多帧数（默认 60）")
    p.add_argument("--presets", default="", help="相机扫描候选，格式 40/16,60/10,80/8,100/8,120/6,120/4")
    p.add_argument("--force-scan", action="store_true", help="即使指定了 --fps/--exposure-ms 也做相机扫描")
    p.add_argument("--preview-bin", default="", help="preview_serial 路径（默认 /home/saobing/yc_live_bench/preview_serial）")
    p.add_argument("--verify-seconds", type=float, default=8.0, help="只读预览秒数（默认 8）")
    p.add_argument("--skip-camera-scan", action="store_true", help="跳过相机扫描")
    p.add_argument("--skip-record", action="store_true", help="跳过参考片段录制")
    p.add_argument("--skip-tune", action="store_true", help="跳过检测扫参，使用命令行/默认参数")
    p.add_argument("--skip-verify", action="store_true", help="跳过只读预览验证")
    p.add_argument("--apply-only", action="store_true", help="只生成配置/报告：不碰相机、不录制、不扫参、不验证")
    p.add_argument("--fast", action="store_true", help="快速模式：跳过相机扫描与检测扫参（需 --fps/--exposure-ms），仍做只读验证")
    p.add_argument("--dry-run", action="store_true", help="不打开相机/不运行外部工具；只生成配置/报告/命令清单")
    p.add_argument("--yes", "-y", action="store_true", help="非交互：所有选择接受脚本推荐")
    args = p.parse_args(argv)
    if args.fast:
        args.skip_camera_scan = True
        args.skip_record = True
        args.skip_tune = True
    if args.skip_camera_scan and not (args.fps and args.exposure_ms) and not args.apply_only:
        # 用基础配置的相机参数
        pass
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        ctx = Context(args)
        ctx.session_dir.mkdir(parents=True, exist_ok=True)
        for sub in ("snapshots", "clips", "logs", "frames", "tmp_configs", "reports"):
            (ctx.session_dir / sub).mkdir(parents=True, exist_ok=True)

        preflight(ctx)
        if args.fast and not (args.fps and args.exposure_ms):
            raise ValueError("--fast 需要同时提供 --fps 和 --exposure-ms（例如 --fps 100 --exposure-ms 8）")

        # 1) 相机参数
        if args.skip_camera_scan:
            fps = args.fps or int(ctx.base_cfg["camera"]["hikrobot"].get("fps", 40))
            exp = int(round(args.exposure_ms * 1000)) if args.exposure_ms else int(
                ctx.base_cfg["camera"]["hikrobot"].get("exposure_us", 16000)
            )
            gain = args.gain_db if args.gain_db is not None else float(
                ctx.base_cfg["camera"]["hikrobot"].get("gain_db", 12.0)
            )
            for w in validate_camera(fps, exp, gain):
                warn(w)
                ctx.artifacts["warnings"].append(w)
            cam = {"fps": int(fps), "exposure_us": int(exp), "gain_db": float(gain)}
            ctx.artifacts["selected"]["camera"] = cam
            print(f"跳过相机扫描，使用：fps={fps} exposure={exp}us gain={gain}dB")
        else:
            cam = stage_camera_scan(ctx)

        # 2) 参考片段
        clip, n_frames, eval_frames = stage_record(ctx, cam)

        # 3) 检测扫参
        det = stage_tune(ctx, cam, clip, eval_frames)

        # 4) 生成配置
        config_path = stage_generate(ctx, cam, det)

        # 5) 只读验证
        stage_verify(ctx, config_path)

        # 6) 报告
        report = write_report(ctx)
        banner("Step 6/6  完成")
        print(f"新配置：{config_path}")
        print(f"报告：{report}")
        print(f"会话目录：{ctx.session_dir}")
        print("\n现场 60 秒复核：")
        print("  1) 只读预览/预览窗口里灯条清晰、无跨板误配、无反光被锁；")
        print("  2) 确认 auto_fire=false、keep_friction=false；")
        print("  3) 上实车闭环前：手放 SWA、确认周围安全，先只读再人工切 AUTO_AIM；")
        print("  4) 本脚本未发送云台控制、未开启自动开火、未创建 send_enable。")
        print("  5) 回滚：原配置未改；删除新配置或重新运行本脚本。")
        if ctx.artifacts.get("warnings"):
            print("\n提醒（详见报告）：")
            for w in ctx.artifacts["warnings"]:
                print(f"  - {w}")
        return 0
    except KeyboardInterrupt:
        print("\n已取消（Ctrl-C）。未发送任何云台控制/未开火。")
        return 130
    except Exception as exc:
        print(f"\n[错误] {exc}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
