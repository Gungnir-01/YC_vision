"""MobileNetV3-Small backbone for the RoboMaster armor YOLOv8-OBB detector.

This module is the single source of truth for the custom backbone used by
``yolov8-obb-mnv3s.yaml``.  It is intentionally self-contained so that it can
be imported by every script in ``training/armor_obb/`` (train / validate /
export / smoke) and by any other tool that needs to load a trained checkpoint.

Design
------
* Backbone: ``torchvision.models.mobilenet_v3_small(weights=...).features``
  (ImageNet-pretrained weights optional, see :func:`resolve_weights_source`).
* Taps: strides 8 / 16 / 32 from the torchvision feature extractor:

  ==========  ================  ==============  =============================
  output      torchvision tap   raw channels    adapter output
  ==========  ================  ==============  =============================
  P3 (s=8)    ``features.3``    24              64
  P4 (s=16)   ``features.8``    48              128
  P5 (s=32)   ``features.12``   576             256
  ==========  ================  ==============  =============================

  These are the **last** feature block of each stage: ``features.3`` is the
  last stride-8 block (after the 24-channel down-sampling block), ``features.8``
  is the last stride-16 block (after the 48-channel block), and ``features.12``
  is the final 1x1 expansion of MobileNetV3-Small (the most semantic stride-32
  map).  Because the whole backbone runs up to index 12 anyway, tapping the
  last block of each stage costs no extra backbone compute and gives P3/P4 more
  semantic capacity than tapping the first block (features.2 / features.4).
  The P5 adapter (576 -> 256) is still only one 1x1 conv + BN + SiLU (~148k
  params).
* Adapters: 1x1 Conv + BatchNorm2d + SiLU to the channel widths expected by the
  standard YOLOv8-OBB neck at the ``n`` scale (64 / 128 / 256).
* ImageNet normalisation is **baked into the backbone** as buffers.  The
  external preprocessing contract therefore stays the standard Ultralytics one:
  letterboxed RGB uint8 -> float32 / 255 in [0, 1], NCHW.  Do NOT subtract
  ImageNet mean / divide by std in C++ (or OpenVINO) preprocessing; the ONNX /
  OpenVINO graph does it.  This keeps ImageNet-pretrained features in
  distribution without changing the deployment interface.
* The forward returns a Python list ``[P3, P4, P5]``.  In the model YAML the
  backbone layer is followed by three Ultralytics ``Index`` layers that select
  one tensor each, so the standard ``C2f``/``Concat``/``OBB`` neck and head are
  used unchanged.

Checkpoint / pickle portability
-------------------------------
Ultralytics checkpoints pickle the *whole* ``OBBModel`` object, including this
custom class.  Before saving a model this module rewrites
``MNV3SBackbone.__module__`` to the stable pseudo-module path
``ultralytics.nn.modules.mnv3_backbone`` and installs both a ``sys.modules``
alias and attributes on ``ultralytics.nn.modules`` / ``ultralytics.nn.tasks``.
Call :func:`register_mnv3_modules` **before** constructing a model or loading a
``.pt`` checkpoint (all scripts in this directory do this at import time).
"""

from __future__ import annotations

import sys
import types
from pathlib import Path
from typing import Any, Sequence

import torch
import torch.nn as nn
from torchvision.models import MobileNet_V3_Small_Weights, mobilenet_v3_small

# ---------------------------------------------------------------------------
# Fixed project contract (shared by train / validate / export / C++ decoder)
# ---------------------------------------------------------------------------
#: Class id order is frozen.  Dataset YAML, checkpoint and ONNX must agree.
#: 0 blue_small, 1 blue_big, 2 red_small, 3 red_big -- do not reorder.
CLASS_NAMES: tuple[str, ...] = ("blue_small", "blue_big", "red_small", "red_big")
NUM_CLASSES: int = len(CLASS_NAMES)

#: Deployment input size.  The exported model has a fixed [1, 3, 960, 960] input.
TARGET_IMGSZ: int = 960

#: Feature-map strides produced by the backbone and consumed by the OBB head.
STRIDES: tuple[int, int, int] = (8, 16, 32)

#: torchvision MobileNetV3-Small ``features`` indices used as P3 / P4 / P5.
#: Last block of each stage: features.3 (s=8), features.8 (s=16), features.12 (s=32).
TAP_INDICES: tuple[int, int, int] = (3, 8, 12)
#: Channel counts of those taps (asserted by :func:`self_test`).
TAP_CHANNELS: tuple[int, int, int] = (24, 48, 576)
#: Neck-compatible channel counts produced by the 1x1 adapters.
PROJ_CHANNELS: tuple[int, int, int] = (64, 128, 256)

IMAGENET_MEAN: tuple[float, float, float] = (0.485, 0.456, 0.406)
IMAGENET_STD: tuple[float, float, float] = (0.229, 0.224, 0.225)
IMAGENET_WEIGHTS_FILENAME: str = "mobilenet_v3_small-047dcff4.pth"

#: Output channels of the exported OBB tensor: 4 (xywh) + nc (scores) + 1 (angle).
OUTPUT_CHANNELS: int = NUM_CLASSES + 5  # == 9
#: Channel semantics for row ``[0, :, anchor]`` of the exported ``output0``.
OUTPUT_LAYOUT: tuple[str, ...] = ("cx", "cy", "w", "h", *CLASS_NAMES, "angle")


def num_anchors(imgsz: int = TARGET_IMGSZ) -> int:
    """Number of OBB anchors for a square ``imgsz`` input: sum((imgsz/s)**2).

    At 960: 120*120 + 60*60 + 30*30 = 14400 + 3600 + 900 = 18900.
    At 640 (for comparison with stock YOLOv8-OBB): 80*80 + 40*40 + 20*20 = 8400.
    """
    return sum((int(imgsz) // s) ** 2 for s in STRIDES)


def anchor_counts(imgsz: int = TARGET_IMGSZ) -> dict[int, int]:
    """Per-stride anchor counts, e.g. ``{8: 14400, 16: 3600, 32: 900}`` at 960."""
    return {s: (int(imgsz) // s) ** 2 for s in STRIDES}


# ---------------------------------------------------------------------------
# Weight loading
# ---------------------------------------------------------------------------
_SCRATCH_TOKENS = {"", "none", "null", "false", "0", "scratch", "random"}
_IMAGENET_TOKENS = {
    "imagenet",
    "imagenet1k",
    "imagenet1k_v1",
    "imagenet_v1",
    "default",
    "torchvision",
    "auto",
}


def resolve_weights_source(source: Any) -> tuple[MobileNet_V3_Small_Weights | None, Path | None]:
    """Parse a weight source into a torchvision enum or a local state-dict path.

    Accepted values for ``source``:

    * ``None`` / ``"none"`` / ``""`` / ``"scratch"`` -> train from scratch.
    * ``"imagenet"`` / ``"IMAGENET1K_V1"`` / ``"torchvision"`` -> use
      ``torchvision.models.MobileNet_V3_Small_Weights.IMAGENET1K_V1``.  On a
      machine with a populated torch hub cache this is offline; otherwise
      torchvision downloads ``mobilenet_v3_small-047dcff4.pth`` once.
    * A path to a local torchvision ``.pth`` state dict (for air-gapped training
      machines), e.g. ``/data/weights/mobilenet_v3_small-047dcff4.pth``.
    * A ``MobileNet_V3_Small_Weights`` enum member.

    Returns:
        ``(enum, path)``: exactly one is not ``None`` (both ``None`` = scratch).
    """
    if source is None:
        return None, None
    if isinstance(source, MobileNet_V3_Small_Weights):
        return source, None
    text = str(source).strip()
    if text.lower() in _SCRATCH_TOKENS:
        return None, None
    if text.lower() in _IMAGENET_TOKENS:
        return MobileNet_V3_Small_Weights.IMAGENET1K_V1, None
    path = Path(text).expanduser()
    if path.is_file():
        return None, path
    raise FileNotFoundError(
        f"Unknown MobileNetV3-Small weight source {source!r}. Use 'none', 'imagenet', "
        f"or a local torchvision state-dict path (expected e.g. {IMAGENET_WEIGHTS_FILENAME})."
    )


def _strip_module_prefix(state_dict: dict[str, torch.Tensor]) -> dict[str, torch.Tensor]:
    """Drop a DDP/DataParallel ``module.`` prefix if present."""
    if state_dict and all(k.startswith("module.") for k in state_dict):
        return {k[len("module.") :]: v for k, v in state_dict.items()}
    return state_dict


def _load_state_dict_file(path: Path) -> dict[str, torch.Tensor]:
    """Load a torchvision state dict from disk (tensor-only first)."""
    try:
        obj = torch.load(path, map_location="cpu", weights_only=True)
    except Exception:
        # Some state dicts contain non-tensor metadata (e.g. OrderedDict pickles
        # written by older torch).  Only local, user-supplied files reach here.
        obj = torch.load(path, map_location="cpu", weights_only=False)
    if isinstance(obj, dict):
        for key in ("state_dict", "model_state_dict"):
            if isinstance(obj.get(key), dict):
                obj = obj[key]
                break
    if not isinstance(obj, dict) or not all(isinstance(k, str) for k in obj):
        raise TypeError(
            f"{path} does not look like a torchvision state dict. Expected the output of "
            f"torchvision.models.mobilenet_v3_small(weights=...).state_dict()."
        )
    return _strip_module_prefix(obj)


def _build_torchvision_model(source: Any) -> nn.Module:
    """Build ``torchvision.models.mobilenet_v3_small`` with optional ImageNet weights."""
    enum, path = resolve_weights_source(source)
    if enum is not None:
        try:
            return mobilenet_v3_small(weights=enum)
        except Exception as exc:  # offline machine without cached weights, bad checksum, ...
            raise RuntimeError(
                f"Could not load torchvision ImageNet weights for MobileNetV3-Small ({exc}).\n"
                f"On an offline training machine, download {IMAGENET_WEIGHTS_FILENAME} from "
                f"{enum.url} on a connected machine and pass its path via --backbone-weights, "
                f"or place it in the torch hub cache ({torch.hub.get_dir()}/checkpoints/) "
                f"and select --backbone-weights imagenet. Use --backbone-weights none to train "
                f"from scratch."
            ) from exc
    model = mobilenet_v3_small(weights=None)
    if path is not None:
        state_dict = _load_state_dict_file(path)
        feature_keys = {k for k in model.state_dict() if k.startswith("features.")}
        try:
            if state_dict and set(state_dict) <= feature_keys:
                model.features.load_state_dict(state_dict, strict=True)
            else:
                model.load_state_dict(state_dict, strict=True)
        except RuntimeError as exc:
            raise RuntimeError(
                f"{path} is not a compatible MobileNetV3-Small state dict: {exc}"
            ) from exc
    return model


# ---------------------------------------------------------------------------
# Backbone module
# ---------------------------------------------------------------------------
class MNV3SBackbone(nn.Module):
    """MobileNetV3-Small feature extractor + 1x1 adapters for YOLOv8-OBB.

    Args:
        out_channels: Three output widths for P3/P4/P5.  The standard YOLOv8-OBB
            ``n`` neck expects ``(64, 128, 256)``; these are the defaults and
            what the shipped YAML uses.
        weights: ``"none"`` (default, offline/from scratch), ``"imagenet"``
            (torchvision IMAGENET1K_V1), or a path to a local torchvision
            MobileNetV3-Small state dict.  See :func:`resolve_weights_source`.
        freeze_backbone: If True, freeze all ImageNet feature parameters and
            keep their BatchNorm layers in eval mode.  The 1x1 adapters remain
            trainable.  Can also be toggled later with
            :func:`set_backbone_frozen`.

    Input:  float32 tensor ``[B, 3, H, W]`` in **RGB, 0..1** (Ultralytics
            preprocessing).  ImageNet normalisation happens inside forward.
    Output: ``[P3, P4, P5]`` list of ``[B, 64/128/256, H/8, H/16, H/32]``.
    """

    def __init__(
        self,
        out_channels: Sequence[int] = PROJ_CHANNELS,
        weights: str | None = "none",
        freeze_backbone: bool = False,
    ) -> None:
        super().__init__()
        if isinstance(out_channels, int):
            out_channels = (out_channels,)
        out_channels = tuple(int(c) for c in out_channels)
        if len(out_channels) != len(TAP_INDICES):
            raise ValueError(
                f"out_channels must have {len(TAP_INDICES)} values (P3, P4, P5), got {out_channels}"
            )
        if any(c <= 0 for c in out_channels):
            raise ValueError(f"out_channels must be positive, got {out_channels}")
        self.out_channels = out_channels

        base = _build_torchvision_model(weights)
        # Keep only the feature extractor; avgpool + classifier are unused.
        # (A plain nn.Sequential is used instead of a torch.fx GraphModule so
        # that the module is trivially picklable inside Ultralytics checkpoints.)
        self.features: nn.Sequential = base.features
        self.tap_indices = TAP_INDICES

        # ImageNet normalisation as buffers -> part of the exported graph.
        self.register_buffer("mean", torch.tensor(IMAGENET_MEAN, dtype=torch.float32).view(1, 3, 1, 1))
        self.register_buffer("std", torch.tensor(IMAGENET_STD, dtype=torch.float32).view(1, 3, 1, 1))

        # Lightweight 1x1 projection adapters to the neck channel widths.
        self.proj = nn.ModuleList(
            nn.Sequential(
                nn.Conv2d(c_in, c_out, kernel_size=1, stride=1, padding=0, bias=False),
                nn.BatchNorm2d(c_out),
                nn.SiLU(inplace=True),
            )
            for c_in, c_out in zip(TAP_CHANNELS, out_channels)
        )
        self.freeze_backbone = bool(freeze_backbone)
        if self.freeze_backbone:
            self.set_frozen(True)

    def forward(self, x: torch.Tensor) -> list[torch.Tensor]:
        """Run RGB [0,1] input through MobileNetV3-Small and return [P3, P4, P5]."""
        x = (x - self.mean) / self.std
        taps: list[torch.Tensor] = []
        for i, layer in enumerate(self.features):
            x = layer(x)
            if i in self.tap_indices:
                taps.append(x)
        if len(taps) != len(self.proj):
            raise RuntimeError(
                f"Expected {len(self.proj)} feature taps at indices {self.tap_indices}, got {len(taps)}. "
                f"Torchvision MobileNetV3-Small layout changed?"
            )
        return [proj(feat) for proj, feat in zip(self.proj, taps)]

    def train(self, mode: bool = True) -> "MNV3SBackbone":
        """Keep frozen feature BatchNorms in eval mode even after ``model.train()``."""
        super().train(mode)
        if self.freeze_backbone:
            self._freeze_feature_bn()
        return self

    def _freeze_feature_bn(self) -> None:
        for module in self.features.modules():
            if isinstance(module, nn.modules.batchnorm._BatchNorm):
                module.eval()

    def set_frozen(self, freeze: bool = True) -> "MNV3SBackbone":
        """Freeze/unfreeze only the MobileNetV3-Small features (adapters stay trainable)."""
        self.freeze_backbone = bool(freeze)
        for param in self.features.parameters():
            param.requires_grad = not self.freeze_backbone
        if self.freeze_backbone:
            self._freeze_feature_bn()
        else:
            self.features.train(self.training)
        return self

    def extra_repr(self) -> str:
        return (
            f"taps={self.tap_indices}, raw_channels={TAP_CHANNELS}, "
            f"out_channels={self.out_channels}, freeze_backbone={self.freeze_backbone}"
        )


# ---------------------------------------------------------------------------
# Model-level helpers
# ---------------------------------------------------------------------------
def find_mnv3_backbone(model: nn.Module) -> MNV3SBackbone:
    """Return the :class:`MNV3SBackbone` instance inside a YOLO model."""
    for module in model.modules():
        if isinstance(module, MNV3SBackbone):
            return module
    raise ValueError(f"No MNV3SBackbone found in {type(model).__name__}; is this really the MNV3S-OBB model?")


def load_backbone_weights(model: nn.Module, source: Any) -> nn.Module:
    """Load torchvision MobileNetV3-Small weights into an already-built model.

    Only the ``features`` weights are copied; adapters, neck and head are left
    untouched.  This is used by ``train.py --backbone-weights`` so the model
    YAML itself can stay offline-safe (``weights: "none"``).

    Args:
        model: YOLOv8-OBB model containing an :class:`MNV3SBackbone`.
        source: ``"imagenet"``, a local ``.pth`` path, or ``"none"`` (no-op).

    Returns:
        The same model (for chaining).
    """
    if str(source).strip().lower() in _SCRATCH_TOKENS:
        return model
    backbone = find_mnv3_backbone(model)
    base = _build_torchvision_model(source)
    backbone.features.load_state_dict(base.features.state_dict(), strict=True)
    return model


def set_backbone_frozen(model: nn.Module, freeze: bool = True) -> nn.Module:
    """Freeze/unfreeze the MobileNetV3-Small features of an already-built model."""
    for module in model.modules():
        if isinstance(module, MNV3SBackbone):
            module.set_frozen(freeze)
    return model


def enforce_class_names(model: nn.Module, strict: bool = False, verbose: bool = True) -> nn.Module:
    """Check ``nc == 4`` and set canonical class names on a YOLO/OBB model.

    Checkpoints trained with this kit already carry the canonical names; a YAML
    model carries numeric placeholders.  A checkpoint whose names disagree with
    the fixed order is rejected unless ``strict=False`` (then names are
    overwritten and a warning is printed), because its class ids may not mean
    what the C++ decoder expects.

    Args:
        model: ``OBBModel`` or similar object with ``model[-1].nc`` and ``names``.
        strict: Raise on a non-canonical, non-placeholder name list.
        verbose: Print a note when names are set/replaced.
    """
    head = model.model[-1] if hasattr(model, "model") else model
    nc = getattr(head, "nc", None)
    if nc != NUM_CLASSES:
        raise ValueError(
            f"Model head has nc={nc}, expected nc={NUM_CLASSES} ({', '.join(CLASS_NAMES)}). "
            f"Use the shipped dataset YAML / model YAML."
        )
    canonical = list(CLASS_NAMES)
    current = getattr(model, "names", None)
    if isinstance(current, dict):
        current_list = [current.get(i) for i in range(NUM_CLASSES)]
    elif isinstance(current, (list, tuple)):
        current_list = list(current)
    else:
        current_list = None
    placeholders = [str(i) for i in range(NUM_CLASSES)]
    if current_list == canonical:
        return model
    if current_list is not None and [str(x) for x in current_list] not in (placeholders,):
        message = (
            f"Model class names {current_list} do not match the fixed order {canonical}; "
            f"refusing to guess the label mapping."
        )
        if strict:
            raise ValueError(message)
        if verbose:
            print(f"[mnv3_backbone] WARNING: {message} Overwriting with the fixed order.")
    elif verbose:
        print(f"[mnv3_backbone] setting canonical class names: {canonical}")
    model.names = {i: name for i, name in enumerate(CLASS_NAMES)}
    return model


# ---------------------------------------------------------------------------
# Ultralytics registration (YAML parsing + checkpoint unpickling)
# ---------------------------------------------------------------------------
#: Stable pseudo-module path used for pickled checkpoints.  Do not change it
#: without a migration plan: old ``.pt`` files reference this path.
PICKLE_MODULE = "ultralytics.nn.modules.mnv3_backbone"

_REGISTERED = False


def register_mnv3_modules(verbose: bool = False) -> None:
    """Make :class:`MNV3SBackbone` known to Ultralytics and to pickle.

    This does three things (idempotent):

    1. Sets ``MNV3SBackbone.__module__ = "ultralytics.nn.modules.mnv3_backbone"``
       so checkpoints reference a stable, importable path.
    2. Installs a ``sys.modules`` alias for that path and attributes on
       ``ultralytics.nn.modules`` and ``ultralytics.nn.tasks``.  ``parse_model``
       resolves custom YAML module names through ``tasks.__dict__``, and
       ``torch.load`` needs the module importable to unpickle checkpoints.
    3. Registers the class (and the torchvision module classes used by the
       backbone) with ``torch.serialization.add_safe_globals`` when available,
       which lets ``torch.load(weights_only=True)`` / ``ULTRALYTICS_SAFE_LOAD``
       accept custom checkpoints on torch >= 2.6.

    Call this before building a model from YAML or loading a ``.pt`` file.
    """
    global _REGISTERED

    import ultralytics.nn.modules as ul_modules
    import ultralytics.nn.tasks as ul_tasks

    # 1) Stable pickle path.
    MNV3SBackbone.__module__ = PICKLE_MODULE

    # 2) Real importable alias + attributes where Ultralytics looks them up.
    alias = sys.modules.get(PICKLE_MODULE)
    if alias is None:
        alias = types.ModuleType(PICKLE_MODULE)
        alias.__package__ = "ultralytics.nn.modules"
        alias.__doc__ = (
            "Pickle-compatibility alias for training/armor_obb/mnv3_backbone.py "
            "(custom MobileNetV3-Small backbone for YOLOv8-OBB)."
        )
        sys.modules[PICKLE_MODULE] = alias
    setattr(alias, "MNV3SBackbone", MNV3SBackbone)
    setattr(ul_modules, "MNV3SBackbone", MNV3SBackbone)
    setattr(ul_modules, "mnv3_backbone", alias)
    setattr(ul_tasks, "MNV3SBackbone", MNV3SBackbone)
    setattr(ul_tasks, "mnv3_backbone", alias)

    # 3) torch >= 2.6 weights_only allow-list support.  Ultralytics' own
    #    _SafeLoad only allow-lists ultralytics/torch modules, so pre-register
    #    the torchvision modules that are pickled as part of the backbone.
    if hasattr(torch.serialization, "add_safe_globals"):
        try:
            with torch.no_grad():
                scratch = mobilenet_v3_small(weights=None)
            tv_classes = sorted(
                {type(m) for m in scratch.features.modules()},
                key=lambda c: f"{c.__module__}.{c.__qualname__}",
            )
            torch.serialization.add_safe_globals([MNV3SBackbone, *tv_classes])
        except Exception:  # pragma: no cover - purely a safe-load nicety
            pass

    if verbose and not _REGISTERED:
        print(f"[mnv3_backbone] registered custom module path '{PICKLE_MODULE}' with Ultralytics")
    _REGISTERED = True


# ---------------------------------------------------------------------------
# Self test / contract check
# ---------------------------------------------------------------------------
def self_test(imgsz: int = 256) -> dict[str, Any]:
    """Check MobileNetV3-Small tap channels/strides inside the torchvision model.

    Does not require Ultralytics or a model YAML.  Uses a small input for speed.
    Returns a summary dict and raises ``AssertionError`` on mismatch.
    """
    base = mobilenet_v3_small(weights=None).features.eval()
    seen: dict[int, tuple[int, int, int]] = {}
    x = torch.zeros(1, 3, imgsz, imgsz)
    with torch.no_grad():
        for i, layer in enumerate(base):
            x = layer(x)
            if i in TAP_INDICES:
                seen[i] = (x.shape[1], x.shape[-2], x.shape[-1])
    expected = {
        idx: (ch, imgsz // stride, imgsz // stride)
        for idx, ch, stride in zip(TAP_INDICES, TAP_CHANNELS, STRIDES)
    }
    assert seen == expected, f"MobileNetV3-Small tap layout changed: {seen} != {expected}"
    return {"imgsz": imgsz, "taps": seen}


if __name__ == "__main__":
    print("tap check:", self_test())
    register_mnv3_modules(verbose=True)
    backbone = MNV3SBackbone(weights="none").eval()
    with torch.no_grad():
        outs = backbone(torch.rand(1, 3, TARGET_IMGSZ, TARGET_IMGSZ))
    print("backbone outputs @", TARGET_IMGSZ, ":", [tuple(o.shape) for o in outs])
    print("output contract:", OUTPUT_CHANNELS, "channels =", OUTPUT_LAYOUT)
    print("anchors @", TARGET_IMGSZ, ":", num_anchors(), anchor_counts())
