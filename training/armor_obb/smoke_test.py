#!/usr/bin/env python3
"""End-to-end smoke test for the MobileNetV3-Small + YOLOv8-OBB kit (CPU).

Runs, without any network access or real data:
  1. MobileNetV3-Small tap/stride self-test and custom model construction at 960;
  2. eval-mode forward and the output contract [1, 9, 18900];
  3. ImageNet-weight injection path using a local torchvision state-dict file
     (simulating the GPU machine's --backbone-weights config, no download);
  4. a 1-epoch tiny synthetic OBB training run (8 train / 4 val images) that
     exercises the real OBB loss (box/cls/dfl/angle), checkpoint save + load;
  5. structural ONNX export from the random-weight YAML at 960, ONNX Runtime
     verification, OpenVINO conversion and a 2-thread CPU latency benchmark;
  6. export of the trained checkpoint as a second ONNX (checkpoint -> ONNX path);
  7. a machine-readable ``smoke_summary.json``.

Everything is written under ``--out-dir`` (default ``/tmp/yc_obb_smoke``) so no
large binaries enter the repository.  Typical runtime on a laptop CPU: ~15-25 s.

Example::

    /home/saobing/yc_vision_deps/venv/bin/python training/armor_obb/smoke_test.py
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import shutil
import sys
import time
from pathlib import Path
from typing import Any, Sequence

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent.parent
sys.path.insert(0, str(SCRIPT_DIR))

os.environ.setdefault("YOLO_OFFLINE", "1")

from ultralytics_compat import configure_ultralytics_runtime  # noqa: E402

configure_ultralytics_runtime(verbose=True)

from mnv3_backbone import (  # noqa: E402
    CLASS_NAMES,
    NUM_CLASSES,
    OUTPUT_CHANNELS,
    OUTPUT_LAYOUT,
    TAP_CHANNELS,
    TAP_INDICES,
    TARGET_IMGSZ,
    anchor_counts,
    enforce_class_names,
    load_backbone_weights,
    num_anchors,
    register_mnv3_modules,
    self_test,
)

register_mnv3_modules()

import torch  # noqa: E402

import check_dataset  # noqa: E402
import export_onnx  # noqa: E402
import train as train_module  # noqa: E402

MODEL_YAML = SCRIPT_DIR / "yolov8-obb-mnv3s.yaml"


def _fmt_latency(stats: dict[str, Any]) -> str:
    return (
        f"mean={stats['mean_ms']:.1f} ms, median={stats['median_ms']:.1f} ms, "
        f"min={stats['min_ms']:.1f} ms, p90={stats['p90_ms']:.1f} ms "
        f"({stats['threads']} threads, {stats['measured_runs']} runs)"
    )


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="CPU smoke test for the MNV3S YOLOv8-OBB training kit.")
    parser.add_argument("--out-dir", default="/tmp/yc_obb_smoke", help="directory for all smoke artifacts")
    parser.add_argument("--imgsz", type=int, default=TARGET_IMGSZ)
    parser.add_argument("--threads", type=int, default=2, help="CPU threads for verification and benchmark")
    parser.add_argument("--bench-iters", type=int, default=20)
    parser.add_argument("--seed", type=int, default=123)
    parser.add_argument("--skip-train", action="store_true", help="skip the tiny 1-epoch OBB-loss training run")
    parser.add_argument("--skip-benchmark", action="store_true", help="skip the OpenVINO conversion + latency benchmark")
    args = parser.parse_args(argv)

    t_start = time.time()
    out_dir = Path(args.out_dir).expanduser().resolve()
    if out_dir == REPO_ROOT or REPO_ROOT in out_dir.parents:
        print(f"WARNING: --out-dir {out_dir} is inside the repository; smoke binaries should live under /tmp.")
    out_dir.mkdir(parents=True, exist_ok=True)
    summary: dict[str, Any] = {
        "out_dir": str(out_dir),
        "python": sys.version.split()[0],
        "torch": torch.__version__,
        "imgsz": args.imgsz,
        "threads": args.threads,
        "steps": {},
    }

    # ------------------------------------------------------------------
    # 1. Backbone tap self-test + custom model construction at 960
    # ------------------------------------------------------------------
    print("=" * 78)
    print("STEP 1: MobileNetV3-Small taps / custom model construction")
    print("=" * 78)
    tap_info = self_test(imgsz=256)
    print(f"taps: indices={TAP_INDICES} raw_channels={TAP_CHANNELS} -> adapters (64, 128, 256)")
    print(f"tap check @256: {tap_info['taps']}")
    assert TAP_INDICES == (3, 8, 12), f"unexpected tap indices {TAP_INDICES}"
    assert TAP_CHANNELS == (24, 48, 576), f"unexpected tap channels {TAP_CHANNELS}"

    from ultralytics.nn.tasks import OBBModel, load_checkpoint

    model = OBBModel(str(MODEL_YAML), ch=3, nc=NUM_CLASSES, verbose=False)
    enforce_class_names(model, strict=False, verbose=False)
    n_params = sum(p.numel() for p in model.parameters())
    n_backbone = sum(p.numel() for p in model.model[0].parameters())
    print(f"model: OBBModel, nc={model.model[-1].nc}, stride={model.stride.tolist()}, params={n_params:,} (backbone {n_backbone:,})")
    print(f"backbone module path: {type(model.model[0]).__module__}.{type(model.model[0]).__name__}")
    assert model.stride.tolist() == [8.0, 16.0, 32.0]
    summary["steps"]["model"] = {
        "params": n_params,
        "backbone_params": n_backbone,
        "stride": model.stride.tolist(),
        "taps": {"indices": list(TAP_INDICES), "raw_channels": list(TAP_CHANNELS)},
        "adapters": [64, 128, 256],
        "backbone_pickle_path": f"{type(model.model[0]).__module__}.{type(model.model[0]).__name__}",
    }

    # ------------------------------------------------------------------
    # 2. Eval-mode forward + output contract
    # ------------------------------------------------------------------
    print("=" * 78)
    print(f"STEP 2: eval-mode forward at {args.imgsz}x{args.imgsz} (weights=None)")
    print("=" * 78)
    model.eval()
    x = torch.rand(1, 3, args.imgsz, args.imgsz)
    with torch.no_grad():
        t0 = time.perf_counter()
        y = model(x)
        fwd_s = time.perf_counter() - t0
    pred = y[0] if isinstance(y, tuple) else y
    expected_shape = (1, OUTPUT_CHANNELS, num_anchors(args.imgsz))
    anchors = num_anchors(args.imgsz)
    print(f"inference-mode forward -> {tuple(pred.shape)} in {fwd_s * 1000:.0f} ms (tuple={isinstance(y, tuple)})")
    print(f"expected channels = nc+5 = {NUM_CLASSES}+5 = {OUTPUT_CHANNELS}; anchors = {anchors} {anchor_counts(args.imgsz)}")
    assert tuple(pred.shape) == expected_shape, f"shape {tuple(pred.shape)} != {expected_shape}"
    score_min = float(pred[0, 4 : 4 + NUM_CLASSES].min())
    score_max = float(pred[0, 4 : 4 + NUM_CLASSES].max())
    angle_min = float(pred[0, 4 + NUM_CLASSES].min())
    angle_max = float(pred[0, 4 + NUM_CLASSES].max())
    w_min = float(pred[0, 2].min())
    print(f"channel layout: {OUTPUT_LAYOUT}")
    print(f"ch4-7 class sigmoid range: [{score_min:.6f}, {score_max:.6f}]")
    print(f"ch8 angle rad: [{angle_min:.4f}, {angle_max:.4f}] (allowed [-pi/4={-0.7854:.4f}, 3pi/4={2.3562:.4f}])")
    assert 0.0 <= score_min <= score_max <= 1.0
    assert -0.7854 <= angle_min <= angle_max <= 2.3562
    assert w_min > 0
    summary["steps"]["eval_forward"] = {
        "shape": list(pred.shape),
        "forward_ms": round(fwd_s * 1000, 2),
        "channels": list(OUTPUT_LAYOUT),
        "class_score_range": [score_min, score_max],
        "angle_range_rad": [angle_min, angle_max],
        "anchors": anchors,
        "anchor_counts": {str(k): v for k, v in anchor_counts(args.imgsz).items()},
    }

    # ------------------------------------------------------------------
    # 3. ImageNet-weight injection path (local state dict, no download)
    # ------------------------------------------------------------------
    print("=" * 78)
    print("STEP 3: backbone weight injection via a local torchvision state dict")
    print("=" * 78)
    from torchvision.models import MobileNet_V3_Small_Weights, mobilenet_v3_small

    # Save a state dict that has the same layout as torchvision's ImageNet .pth;
    # this exercises the offline GPU-machine path without touching the network.
    fake_weights = out_dir / "mobilenet_v3_small_local_state_dict.pth"
    torch.save(mobilenet_v3_small(weights=None).state_dict(), fake_weights)
    before = model.model[0].features[0][0].weight.detach().clone()
    load_backbone_weights(model, str(fake_weights))
    after = model.model[0].features[0][0].weight.detach().clone()
    changed = bool((before - after).abs().max() > 0)
    print(f"loaded local state dict {fake_weights} -> features.0.0.weight changed: {changed}")
    assert changed
    print(
        "ImageNet source resolution: 'imagenet' -> torchvision "
        f"{MobileNet_V3_Small_Weights.IMAGENET1K_V1.name} ({MobileNet_V3_Small_Weights.IMAGENET1K_V1.url}); "
        "path source -> local state dict. No network used in this smoke test."
    )
    summary["steps"]["weight_injection"] = {
        "local_state_dict": str(fake_weights),
        "features_changed": changed,
        "imagenet_url": MobileNet_V3_Small_Weights.IMAGENET1K_V1.url,
    }

    # ------------------------------------------------------------------
    # 4. Tiny synthetic OBB training (real v8OBBLoss path)
    # ------------------------------------------------------------------
    train_ok = False
    best_pt: Path | None = None
    best_export_onnx: Path | None = None
    if not args.skip_train:
        print("=" * 78)
        print("STEP 4: 1-epoch synthetic OBB training (8 train / 4 val, 960x960, CPU)")
        print("=" * 78)
        ds_yaml = check_dataset.make_synthetic_dataset(
            out_dir / "dataset", num_train=8, num_val=4, seed=args.seed, image_size=(640, 480)
        )
        report = check_dataset.validate_dataset(ds_yaml, verbose=False)
        if not report.ok:
            raise RuntimeError(f"synthetic dataset failed validation: {report.errors}")
        print(f"synthetic dataset: {ds_yaml} ({report.splits['train']['objects']} train objects, {report.splits['val']['objects']} val objects)")

        run_root = out_dir / "train_runs"
        train_args = [
            "--data", str(ds_yaml),
            "--model", str(MODEL_YAML),
            "--backbone-weights", "none",
            "--epochs", "1",
            "--imgsz", str(args.imgsz),
            "--batch", "2",
            "--device", "cpu",
            "--workers", "0",
            "--project", str(run_root),
            "--name", "smoke",
            "--seed", str(args.seed),
            "--exist-ok",
            "--no-plots",
            "--no-amp",
            "--deterministic",
            "--close-mosaic", "0",
            "--set", "mosaic=0",
            "--set", "mixup=0",
            "--set", "cutmix=0",
            "--set", "copy_paste=0",
            "--set", "degrees=0",
            "--set", "translate=0",
            "--set", "scale=0",
            "--set", "shear=0",
            "--set", "perspective=0",
            "--set", "fliplr=0",
            "--set", "flipud=0",
            "--set", "hsv_h=0",
            "--set", "hsv_s=0",
            "--set", "hsv_v=0",
            "--set", "erasing=0",
            "--set", "nbs=8",
        ]
        rc = train_module.main(train_args)
        if rc != 0:
            raise RuntimeError(f"train.py returned {rc}")
        run_dir = run_root / "smoke"
        best_pt = run_dir / "weights" / "best.pt"
        last_pt = run_dir / "weights" / "last.pt"
        results_csv = run_dir / "results.csv"
        if not best_pt.is_file():
            raise RuntimeError(f"training did not produce {best_pt}")
        print(f"training artifacts: {best_pt} ({best_pt.stat().st_size / 1e6:.1f} MB), last.pt exists={last_pt.is_file()}")

        losses: dict[str, Any] = {}
        if results_csv.is_file():
            rows = list(csv.DictReader(results_csv.open(encoding="utf-8")))
            if rows:
                last = {k.strip(): v.strip() for k, v in rows[-1].items()}
                losses = {k: v for k, v in last.items() if "loss" in k}
        print(f"final training losses (from results.csv): {losses}")
        for key in ("train/box_loss", "train/cls_loss", "train/dfl_loss", "train/angle_loss"):
            matches = [k for k in losses if k.replace(" ", "") == key]
            if matches:
                val = float(losses[matches[0]])
                assert val == val and abs(val) < 1e6, f"invalid {key}={val}"
        if not any("angle_loss" in k for k in losses):
            raise RuntimeError(f"v8OBBLoss angle_loss missing from {results_csv}: {losses}")

        # Checkpoint load + class order (this is the documented registration path).
        loaded, _ckpt = load_checkpoint(str(best_pt))
        enforce_class_names(loaded, strict=True, verbose=False)
        loaded_names = [loaded.names[i] for i in range(NUM_CLASSES)]
        print(f"checkpoint reloaded: {type(loaded).__name__}, nc={loaded.model[-1].nc}, names={loaded_names}")
        assert loaded_names == list(CLASS_NAMES)
        train_ok = True
        summary["steps"]["train"] = {
            "train_ok": True,
            "dataset_yaml": str(ds_yaml),
            "best_pt": str(best_pt),
            "last_pt": str(last_pt),
            "best_pt_bytes": best_pt.stat().st_size,
            "losses": losses,
            "checkpoint_reload_ok": True,
            "checkpoint_names": loaded_names,
        }

    # ------------------------------------------------------------------
    # 5. Structural ONNX export from YAML at 960 + OpenVINO + benchmark
    # ------------------------------------------------------------------
    print("=" * 78)
    print("STEP 5: structural ONNX export (YAML, weights=None), ORT verify, OpenVINO, latency")
    print("=" * 78)
    structural_onnx = out_dir / "mnv3s_obb_960.onnx"
    structural_args = [
        "--model", str(MODEL_YAML),
        "--out", str(structural_onnx),
        "--imgsz", str(args.imgsz),
        "--opset", "12",
        "--threads", str(args.threads),
        "--bench-iters", str(args.bench_iters),
    ]
    if not args.skip_benchmark:
        structural_args += ["--openvino", "--benchmark"]
    rc = export_onnx.main(structural_args)
    if rc != 0:
        raise RuntimeError(f"export_onnx.py (YAML) returned {rc}")
    manifest_path = structural_onnx.with_suffix(".manifest.json")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    assert manifest["output"]["shape"] == [1, OUTPUT_CHANNELS, num_anchors(args.imgsz)]
    assert manifest["input"]["shape"] == [1, 3, args.imgsz, args.imgsz]
    assert manifest["classes"] == list(CLASS_NAMES)
    assert manifest["verification"]["performed"] and not manifest["verification"]["errors"]
    assert all(manifest["verification"]["checks"].values()), manifest["verification"]["checks"]
    print(
        f"structural ONNX: input {manifest['input']['name']} {manifest['input']['shape']} -> "
        f"output {manifest['output']['name']} {manifest['output']['shape']}; "
        f"opset={manifest['export']['opset']}; sha256={manifest['files']['onnx'].get('sha256')}"
    )
    if "openvino" in manifest and manifest["openvino"]:
        ov = manifest["openvino"]
        print(
            f"OpenVINO: xml={ov['files']['xml']} bin={ov['files']['bin']} "
            f"input {ov['input']['shape']} -> output {ov['output']['shape']}"
        )
    benchmarks = manifest.get("benchmarks") or {}
    for backend, stats in benchmarks.items():
        print(f"latency {backend}: {_fmt_latency(stats)}")
    summary["steps"]["export_yaml"] = {
        "onnx": str(structural_onnx),
        "manifest": str(manifest_path),
        "binary_bytes": structural_onnx.stat().st_size,
        "input": manifest["input"]["name"],
        "input_shape": manifest["input"]["shape"],
        "output": manifest["output"]["name"],
        "output_shape": manifest["output"]["shape"],
        "opset": manifest["export"]["opset"],
        "onnx_sha256": manifest["files"]["onnx"].get("sha256"),
        "pytorch_vs_onnx_max_abs_diff": manifest["verification"]["numeric"]["pytorch_vs_onnx_max_abs_diff"],
        "angle_range_rad": [
            manifest["verification"]["output_stats"]["angle_min"],
            manifest["verification"]["output_stats"]["angle_max"],
        ],
        "class_score_range": [
            manifest["verification"]["output_stats"]["class_score_min"],
            manifest["verification"]["output_stats"]["class_score_max"],
        ],
        "openvino": manifest.get("openvino"),
        "benchmarks": benchmarks,
    }

    # ------------------------------------------------------------------
    # 6. Export trained checkpoint -> ONNX (checkpoint load + export path)
    # ------------------------------------------------------------------
    if best_pt is not None:
        print("=" * 78)
        print("STEP 6: export trained checkpoint -> ONNX (checkpoint load/export path)")
        print("=" * 78)
        trained_onnx = out_dir / "mnv3s_obb_960_trained.onnx"
        rc = export_onnx.main(
            [
                "--model", str(best_pt),
                "--out", str(trained_onnx),
                "--imgsz", str(args.imgsz),
                "--opset", "12",
                "--threads", str(args.threads),
            ]
        )
        if rc != 0:
            raise RuntimeError(f"export_onnx.py (trained checkpoint) returned {rc}")
        trained_manifest_path = trained_onnx.with_suffix(".manifest.json")
        trained_manifest = json.loads(trained_manifest_path.read_text(encoding="utf-8"))
        assert trained_manifest["verification"]["performed"] and not trained_manifest["verification"]["errors"]
        assert all(trained_manifest["verification"]["checks"].values())
        best_export_onnx = trained_onnx
        print(
            f"trained ONNX: {trained_onnx} ({trained_onnx.stat().st_size / 1e6:.2f} MB); "
            f"sha256={trained_manifest['files']['onnx'].get('sha256')}; "
            f"max|ONNX-PyTorch|={trained_manifest['verification']['numeric']['pytorch_vs_onnx_max_abs_diff']:.3g}"
        )
        summary["steps"]["export_trained"] = {
            "onnx": str(trained_onnx),
            "manifest": str(trained_manifest_path),
            "binary_bytes": trained_onnx.stat().st_size,
            "input_shape": trained_manifest["input"]["shape"],
            "output_shape": trained_manifest["output"]["shape"],
            "onnx_sha256": trained_manifest["files"]["onnx"].get("sha256"),
            "pytorch_vs_onnx_max_abs_diff": trained_manifest["verification"]["numeric"]["pytorch_vs_onnx_max_abs_diff"],
        }

    # ------------------------------------------------------------------
    # 7. Summary
    # ------------------------------------------------------------------
    summary["elapsed_s"] = round(time.time() - t_start, 2)
    summary["train_ok"] = train_ok
    summary_path = out_dir / "smoke_summary.json"
    summary_path.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print("=" * 78)
    print("SMOKE TEST PASSED")
    print("=" * 78)
    print(f"summary: {summary_path}")
    print(f"artifacts under: {out_dir}")
    print(f"elapsed: {summary['elapsed_s']} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
