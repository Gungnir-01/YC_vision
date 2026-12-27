#!/usr/bin/env python3
"""Validate a trained MNV3S YOLOv8-OBB checkpoint on an OBB val split.

Example::

    python training/armor_obb/validate.py \
        --model runs/armor_obb/mnv3s_obb_960/weights/best.pt \
        --data /data/armor_obb/dataset.yaml \
        --imgsz 960 --batch 8 --device 0 --workers 8

Notes
-----
* The checkpoint must have been produced by this kit (its custom backbone class
  is pickled under ``ultralytics.nn.modules.mnv3_backbone``); this script calls
  ``register_mnv3_modules()`` before loading.
* ``--model`` may also be ``yolov8-obb-mnv3s.yaml`` for a structural validation
  run with random weights (metrics are meaningless; useful only to test the
  pipeline).
* Metrics are OBB mAP (rotated IoU) computed by Ultralytics' OBBValidator.
  A freshly initialized / smoke-trained model is expected to score ~0 mAP.
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path
from typing import Any, Sequence

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

os.environ.setdefault("YOLO_OFFLINE", "1")

from ultralytics_compat import configure_ultralytics_runtime, serial_pool_active  # noqa: E402

configure_ultralytics_runtime(verbose=True)

from mnv3_backbone import (  # noqa: E402
    CLASS_NAMES,
    NUM_CLASSES,
    TARGET_IMGSZ,
    enforce_class_names,
    register_mnv3_modules,
)

register_mnv3_modules()

import yaml  # noqa: E402

from ultralytics import YOLO  # noqa: E402


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Validate MNV3S YOLOv8-OBB on an OBB dataset (nc=4).",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--model", required=True, help="trained .pt checkpoint (or model .yaml for a structural run)")
    parser.add_argument("--data", required=True, help="dataset YAML (same file used for training)")
    parser.add_argument("--imgsz", type=int, default=TARGET_IMGSZ)
    parser.add_argument("--batch", type=int, default=8)
    parser.add_argument("--device", default=None, help="e.g. '0' for CUDA GPU 0, 'cpu', or omit for auto")
    parser.add_argument("--workers", type=int, default=0, help="dataloader workers (use 8 on a GPU machine)")
    parser.add_argument("--conf", type=float, default=None, help="confidence threshold (omit for Ultralytics val default)")
    parser.add_argument("--iou", type=float, default=None, help="NMS IoU threshold (omit for Ultralytics val default)")
    parser.add_argument("--plots", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--save-json", action="store_true", help="write OBB predictions as COCO-style JSON")
    parser.add_argument("--save-txt", action="store_true", help="write OBB predictions as YOLO txt")
    parser.add_argument("--project", default="runs/armor_obb", help="output root directory")
    parser.add_argument("--name", default="val", help="run name under --project")
    parser.add_argument("--exist-ok", action="store_true")
    parser.add_argument("--strict-names", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", help="extra Ultralytics val override")
    return parser


def _parse_extra(items: list[str]) -> dict[str, Any]:
    extra: dict[str, Any] = {}
    for item in items:
        if "=" not in item:
            raise SystemExit(f"--set expects KEY=VALUE, got {item!r}")
        key, value = item.split("=", 1)
        try:
            extra[key.strip()] = yaml.safe_load(value)
        except Exception:
            extra[key.strip()] = value
    return extra


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    model_path = Path(args.model).expanduser().resolve()
    data_path = Path(args.data).expanduser().resolve()
    if not model_path.is_file():
        parser.error(f"model not found: {model_path}")
    if not data_path.is_file():
        parser.error(f"dataset YAML not found: {data_path}")
    if args.imgsz != TARGET_IMGSZ:
        print(f"NOTE: --imgsz {args.imgsz} != kit default {TARGET_IMGSZ}. The NUC deployment profile uses 768; validate at the size you will deploy.")

    is_yaml = model_path.suffix.lower() in {".yaml", ".yml"}
    if is_yaml:
        print("[validate] NOTE: validating a YAML model (random weights); metrics are structural only.")
    elif model_path.suffix.lower() != ".pt":
        parser.error("--model must be a .pt checkpoint or a .yaml model config")

    # Check dataset class order up front (cheap YAML read) so a mismatch gives a
    # clear error before building the model/dataloader.
    data = yaml.safe_load(data_path.read_text(encoding="utf-8"))
    names = data.get("names")
    got = [names.get(i) for i in range(NUM_CLASSES)] if isinstance(names, dict) else list(names or [])
    if [str(x) for x in got] != list(CLASS_NAMES):
        raise SystemExit(
            f"ERROR: dataset class order {got} != fixed {list(CLASS_NAMES)}. "
            f"Fix the dataset YAML (0 blue_small, 1 blue_big, 2 red_small, 3 red_big)."
        )

    model = YOLO(str(model_path))
    enforce_class_names(model.model, strict=args.strict_names and not is_yaml)

    val_overrides: dict[str, Any] = {
        "data": str(data_path),
        "imgsz": args.imgsz,
        "batch": args.batch,
        "workers": args.workers,
        "plots": args.plots,
        "save_json": args.save_json,
        "save_txt": args.save_txt,
        "project": args.project,
        "name": args.name,
        "exist_ok": args.exist_ok,
        "task": "obb",
    }
    if args.device is not None:
        val_overrides["device"] = args.device
    if args.conf is not None:
        val_overrides["conf"] = args.conf
    if args.iou is not None:
        val_overrides["iou"] = args.iou
    val_overrides.update(_parse_extra(args.set))

    if serial_pool_active() and val_overrides.get("workers", 0) != 0:
        print(f"[validate] WARNING: forcing workers=0 (serial dataset-scan fallback active, got workers={val_overrides['workers']})")
        val_overrides["workers"] = 0
    if str(val_overrides.get("device", "")).lower() == "cpu" and val_overrides.get("workers", 0) != 0:
        print(f"[validate] WARNING: forcing workers=0 on CPU (got workers={val_overrides['workers']})")
        val_overrides["workers"] = 0

    metrics = model.val(**val_overrides)
    box = getattr(metrics, "box", None)
    if box is not None:
        print(
            f"[validate] OBB metrics: mAP50-95={box.map:.4f}, mAP50={box.map50:.4f}, "
            f"mAP75={getattr(box, 'map75', float('nan')):.4f}"
        )
        names_out = getattr(metrics, "names", None) or {i: n for i, n in enumerate(CLASS_NAMES)}
        try:
            maps = box.maps
            per_class = ", ".join(
                f"{names_out.get(i, i)}={float(maps[i]):.4f}" for i in range(min(len(maps), NUM_CLASSES))
            )
            print(f"[validate] per-class mAP50-95: {per_class}")
        except Exception:
            pass
    save_dir = Path(args.project) / args.name
    if save_dir.exists():
        print(f"[validate] results saved under: {save_dir.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
