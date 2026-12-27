#!/usr/bin/env python3
"""Train the MobileNetV3-Small + YOLOv8-OBB armor detector (4 classes).

This script is the supported way to train ``yolov8-obb-mnv3s.yaml`` because it
registers the custom backbone with Ultralytics before the model is built and
can inject torchvision ImageNet weights into the MobileNetV3-Small features.

Typical GPU-machine run::

    python training/armor_obb/train.py \
        --data /data/armor_obb/dataset.yaml \
        --backbone-weights imagenet \
        --epochs 100 --imgsz 960 --batch 16 --device 0 --workers 8 \
        --project runs/armor_obb --name mnv3s_obb_960

Offline / from scratch::

    python training/armor_obb/train.py --data ... --backbone-weights none ...

Offline with a pre-downloaded torchvision state dict::

    python training/armor_obb/train.py --data ... \
        --backbone-weights /data/weights/mobilenet_v3_small-047dcff4.pth ...

Fine-tune / resume from a checkpoint produced by this kit::

    python training/armor_obb/train.py --data ... --init-weights runs/armor_obb/mnv3s_obb_960/weights/best.pt
    python training/armor_obb/train.py --data ... --resume runs/armor_obb/mnv3s_obb_960/weights/last.pt

Notes
-----
* ``imgsz`` defaults to 960 (the kit default).  The NUC deployment profile uses
  768 after benchmarking; train at 768 directly, or train at 960 and export at
  768.  The exported IR input size must match the C++ config.
* The custom backbone class is pickled into checkpoints under the stable path
  ``ultralytics.nn.modules.mnv3_backbone``; this script registers that path at
  import time.  Any other tool loading a ``.pt`` must call
  ``mnv3_backbone.register_mnv3_modules()`` first (see README).
* ``--backbone-weights imagenet`` asks torchvision to load IMAGENET1K_V1
  (downloading ``mobilenet_v3_small-047dcff4.pth`` once if it is not cached).
  It cannot be combined with ``--init-weights``/``--resume`` (those already
  contain backbone weights).
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path
from typing import Any

# Sibling imports work from any cwd.
SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

# Offline by default (no Ultralytics pip auto-updates / downloads).
os.environ.setdefault("YOLO_OFFLINE", "1")

from ultralytics_compat import configure_ultralytics_runtime  # noqa: E402

configure_ultralytics_runtime(verbose=True)

from mnv3_backbone import (  # noqa: E402
    CLASS_NAMES,
    NUM_CLASSES,
    TARGET_IMGSZ,
    load_backbone_weights,
    register_mnv3_modules,
    set_backbone_frozen,
)

register_mnv3_modules()

import yaml  # noqa: E402

from ultralytics.models.yolo.obb import OBBTrainer  # noqa: E402
from ultralytics.utils import DEFAULT_CFG  # noqa: E402


class MNV3OBBTrainer(OBBTrainer):
    """OBB trainer that can inject MobileNetV3-Small ImageNet weights.

    ``OBBTrainer.get_model`` builds a fresh model from the YAML/dataset; this
    subclass loads torchvision ImageNet weights into the feature extractor
    afterwards (only when starting from the model YAML, not when transferring a
    full checkpoint) and optionally freezes the feature extractor.
    """

    def __init__(
        self,
        cfg=DEFAULT_CFG,
        overrides: dict[str, Any] | None = None,
        _callbacks: dict | None = None,
        backbone_weights: str = "none",
        freeze_backbone: bool = False,
    ) -> None:
        self.backbone_weights = backbone_weights
        self.freeze_backbone = bool(freeze_backbone)
        super().__init__(cfg, overrides, _callbacks)

    def get_model(self, cfg=None, weights=None, verbose=True):
        model = super().get_model(cfg=cfg, weights=weights, verbose=verbose)
        if weights is None and str(self.backbone_weights).strip().lower() not in {"", "none", "null", "false", "0"}:
            if verbose:
                print(f"[train] loading MobileNetV3-Small backbone weights from: {self.backbone_weights}")
            load_backbone_weights(model, self.backbone_weights)
        if self.freeze_backbone:
            set_backbone_frozen(model, True)
            if verbose:
                print("[train] MobileNetV3-Small features frozen (1x1 adapters + neck + head remain trainable)")
        return model


def _parse_extra_overrides(items: list[str]) -> dict[str, Any]:
    """Parse ``--set key=value`` items with YAML typing (e.g. ``--set freeze=1``)."""
    extra: dict[str, Any] = {}
    for item in items:
        if "=" not in item:
            raise SystemExit(f"--set expects KEY=VALUE, got {item!r}")
        key, value = item.split("=", 1)
        key = key.strip()
        if not key:
            raise SystemExit(f"--set expects KEY=VALUE, got {item!r}")
        try:
            parsed = yaml.safe_load(value)
        except Exception:
            parsed = value
        extra[key] = parsed
    return extra


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Train MobileNetV3-Small + YOLOv8-OBB armor detector (nc=4, 960x960).",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--data", required=True, help="dataset YAML (see dataset.example.yaml)")
    parser.add_argument("--model", default=str(SCRIPT_DIR / "yolov8-obb-mnv3s.yaml"), help="model YAML")
    parser.add_argument("--init-weights", help="start a NEW run from a .pt checkpoint (optimizer reset)")
    parser.add_argument("--resume", help="resume an interrupted run from last.pt (optimizer restored)")
    parser.add_argument(
        "--backbone-weights",
        default="none",
        help="MobileNetV3-Small init: 'none' (scratch), 'imagenet' (torchvision IMAGENET1K_V1), or a local .pth state-dict path",
    )
    parser.add_argument(
        "--freeze-backbone",
        action="store_true",
        help="freeze MobileNetV3-Small features and their BN stats; adapters/neck/head stay trainable",
    )
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--imgsz", type=int, default=TARGET_IMGSZ, help="training input size (kit default 960; NUC deployment profile uses 768)")
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--device", default=None, help="e.g. '0' for CUDA GPU 0, 'cpu', or omit for auto")
    parser.add_argument("--workers", type=int, default=0, help="dataloader workers (use 8 on a GPU machine)")
    parser.add_argument("--project", default="runs/armor_obb", help="output root directory")
    parser.add_argument("--name", default="mnv3s_obb_960", help="run name under --project")
    parser.add_argument("--seed", type=int, default=None)
    parser.add_argument("--patience", type=int, default=None, help="early-stopping patience (epochs)")
    parser.add_argument("--optimizer", default=None, help="'auto' (AdamW), 'SGD', 'AdamW', ...")
    parser.add_argument("--lr0", type=float, default=None, help="initial LR (omit for optimizer=auto)")
    parser.add_argument("--lrf", type=float, default=None, help="final LR fraction")
    parser.add_argument("--close-mosaic", type=int, default=None, help="disable mosaic for the last N epochs")
    parser.add_argument("--cache", default=None, help="'ram', 'disk', or false")
    parser.add_argument("--cos-lr", action=argparse.BooleanOptionalAction, default=None, help="cosine LR schedule")
    parser.add_argument("--plots", action=argparse.BooleanOptionalAction, default=None, help="save training plots")
    parser.add_argument("--amp", action=argparse.BooleanOptionalAction, default=None, help="automatic mixed precision")
    parser.add_argument("--val", action=argparse.BooleanOptionalAction, default=None, help="run validation each epoch")
    parser.add_argument("--deterministic", action=argparse.BooleanOptionalAction, default=None)
    parser.add_argument("--exist-ok", action="store_true", help="overwrite an existing run directory")
    parser.add_argument(
        "--set",
        action="append",
        default=[],
        metavar="KEY=VALUE",
        help="extra Ultralytics trainer override, repeatable (e.g. --set freeze=1 --set box=7.5)",
    )
    return parser


def _validate_dataset_names(trainer: MNV3OBBTrainer) -> None:
    """Fail fast if the dataset's class order differs from the fixed contract."""
    names = trainer.data.get("names")
    if isinstance(names, dict):
        got = [names.get(i) for i in range(NUM_CLASSES)]
    elif isinstance(names, (list, tuple)):
        got = list(names)
    else:
        got = None
    expected = list(CLASS_NAMES)
    if got != expected:
        raise SystemExit(
            f"ERROR: dataset class order {got} does not match the fixed order {expected}. "
            f"Fix the dataset YAML names: 0 blue_small, 1 blue_big, 2 red_small, 3 red_big."
        )


def main(argv: list[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    if args.resume and args.init_weights:
        parser.error("--resume and --init-weights are mutually exclusive")
    if args.resume and str(args.backbone_weights).strip().lower() not in {"", "none", "null", "false", "0"}:
        parser.error("--backbone-weights cannot be combined with --resume (checkpoint already has backbone weights)")
    if args.init_weights and str(args.backbone_weights).strip().lower() not in {"", "none", "null", "false", "0"}:
        parser.error("--backbone-weights cannot be combined with --init-weights (checkpoint already has backbone weights)")

    if args.imgsz != TARGET_IMGSZ:
        print(
            f"[train] NOTE: --imgsz {args.imgsz} != kit default {TARGET_IMGSZ}. "
            f"The NUC deployment profile uses 768; make sure export and C++ config match the final size."
        )

    overrides: dict[str, Any] = {
        "data": str(Path(args.data).expanduser()),
        "epochs": args.epochs,
        "imgsz": args.imgsz,
        "batch": args.batch,
        "workers": args.workers,
        "project": args.project,
        "name": args.name,
    }
    optional = {
        "device": args.device,
        "seed": args.seed,
        "patience": args.patience,
        "optimizer": args.optimizer,
        "lr0": args.lr0,
        "lrf": args.lrf,
        "close_mosaic": args.close_mosaic,
        "cache": args.cache,
        "cos_lr": args.cos_lr,
        "plots": args.plots,
        "amp": args.amp,
        "val": args.val,
        "deterministic": args.deterministic,
    }
    overrides.update({k: v for k, v in optional.items() if v is not None})
    if args.exist_ok:
        overrides["exist_ok"] = True

    if args.resume:
        overrides["model"] = str(Path(args.resume).expanduser())
        overrides["resume"] = True
    elif args.init_weights:
        overrides["model"] = str(Path(args.init_weights).expanduser())
    else:
        overrides["model"] = str(Path(args.model).expanduser())

    overrides.update(_parse_extra_overrides(args.set))

    # If semaphores are unavailable, DataLoader workers would fail; force 0.
    from ultralytics_compat import serial_pool_active

    if serial_pool_active() and overrides.get("workers", 0) != 0:
        print(f"[train] WARNING: forcing workers=0 (serial dataset-scan fallback active, got workers={overrides['workers']})")
        overrides["workers"] = 0
    if str(overrides.get("device", "")).lower() == "cpu" and overrides.get("workers", 0) != 0:
        print(f"[train] WARNING: forcing workers=0 on CPU (got workers={overrides['workers']})")
        overrides["workers"] = 0

    print(f"[train] model            : {overrides['model']}")
    print(f"[train] data             : {overrides['data']}")
    print(f"[train] backbone weights : {args.backbone_weights}")
    print(f"[train] freeze backbone  : {args.freeze_backbone}")
    print(f"[train] imgsz/batch/epochs: {args.imgsz}/{args.batch}/{args.epochs}")

    trainer = MNV3OBBTrainer(
        overrides=overrides,
        backbone_weights=args.backbone_weights,
        freeze_backbone=args.freeze_backbone,
    )
    _validate_dataset_names(trainer)

    trainer.train()
    best = trainer.best if trainer.best.exists() else trainer.last
    print(f"[train] done. best/last checkpoint: {best}")
    print(f"[train] next: python training/armor_obb/export_onnx.py --model {best} --out exports/mnv3s_obb_960.onnx --openvino --benchmark (or --imgsz 768 for the NUC profile)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
