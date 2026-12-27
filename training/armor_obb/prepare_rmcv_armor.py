#!/usr/bin/env python3
"""Convert rmcv/armor (WebDataset .tar) to the project's 4-class YOLO-OBB format.

The public dataset https://huggingface.co/datasets/rmcv/armor stores one JPG and
one JSON per frame.  Objects may carry four corners (LT, LB, RB, RT), a bbox, a
colour, an armour size and a sticker.  This script keeps only the four project
classes:

    0 blue_small   1 blue_big   2 red_small   3 red_big

What is used
------------
* qdu_damo / qdu_gimbal_0507 / qdu_gimbal_0509 (2026, Qingdao University,
  CC-BY-4.0, MV-CS016): `size` is explicit for every positive object, so the
  class comes straight from colour + size.
* mixed_armor (ARTINX, 2021-2025, annotations CC-BY-4.0; image provenance is
  unknown and marked research-only by the dataset maintainers): most objects do
  not have `size`.  We keep the rule that is documented by the official 2025
  robot specification: hero (sticker "1") is a large-armour robot; engineer
  ("2") and infantry ("3"-"5") use small armour.  A `size` field, when present,
  always wins.  `base` with `size: large` maps to big.  `sentry` and `outpost`
  are masked because their armour type changed across the 2021-2025 seasons and
  cannot be mapped safely.  See SOURCES.md written next to the output.

What is deliberately excluded / masked
---------------------------------------
* grey/purple (unlit or other-colour) objects -> background, not a target.
* role=negative -> background.
* role=ignore (mostly reflections / uncertain candidates in the qdu data) ->
  painted grey (114, 114, 114, 15% bbox padding), matching rmcv's own export
  convention.  This prevents them being learned as background without pretending
  they are positives.  Some mixed objects with ambiguous size (sentry/outpost)
  are handled the same way.
* If a mask would cover a positive object, the whole image is skipped.
* Truncated/out-of-image corners are clipped to the image rectangle; a quad that
  becomes degenerate/non-convex is masked.  Objects smaller than MIN_SIDE_AT_960
  px are masked (too small to learn).
* Mixed sequences are split by `image.sequence`; a sequence never crosses
  train/val.  qdu_gimbal_0507 is held out as the 2026-domain test set.  The two
  other qdu sources and the rest of mixed go to training.  mixed validation is
  balanced to ~15% of mixed images with all four classes represented.

Usage
-----
    python training/armor_obb/prepare_rmcv_armor.py \
        --input /path/to/rmcv_armor --output /path/to/rmcv_armor_4class

Add --dry-run to print counts without writing the image tree.
"""

from __future__ import annotations

import argparse
import collections
import csv
import io
import json
import math
import random
import shutil
import sys
import tarfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, Iterator

import numpy as np
import yaml
from PIL import Image, ImageDraw

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
from mnv3_backbone import CLASS_NAMES, NUM_CLASSES, TARGET_IMGSZ  # noqa: E402

IMAGE_EXTS = ("jpg", "jpeg", "png")
MASK_GRAY = (114, 114, 114)
MASK_PAD = 0.15
MIN_SIDE_AT_960 = 2.0
CLASS_MAP = {
    ("blue", "small"): 0,
    ("blue", "large"): 1,
    ("red", "small"): 2,
    ("red", "large"): 3,
}
MIXED_SOURCE = "mixed_armor"
DEFAULT_TEST_SOURCES = ("qdu_gimbal_0507",)
DEFAULT_VAL_RATIO = 0.15
DEFAULT_MAX_SEQ_FRACTION = 0.10
DEFAULT_SEED = 20261227


@dataclass
class ImagePlan:
    tar_path: str
    key: str
    image_ext: str
    source: str
    sequence: str
    width: int
    height: int
    split: str = ""
    include: bool = True
    exclude_reason: str = ""
    labels: list[str] = field(default_factory=list)
    masks: list[tuple[float, float, float, float]] = field(default_factory=list)
    classes: list[int] = field(default_factory=list)
    raw_objects: int = 0
    background_objects: int = 0
    masked_objects: int = 0
    dropped_objects: int = 0
    out_of_bounds_objects: int = 0
    clipped_objects: int = 0
    too_small_objects: int = 0
    image_bytes: bytes | None = None  # only filled during the writing pass


def iter_samples(root: Path, read_images: bool = True) -> Iterator[dict[str, Any]]:
    """Yield sample dicts from all .tar shards under *root*.

    The shards are WebDataset style: a key has a .jpg/.jpeg/.png member and a
    .json member.  For the planning pass we can skip reading image bytes; that
    halves the I/O.
    """
    for tar_path in sorted(root.rglob("*.tar")):
        pending: dict[str, dict[str, bytes | bool]] = {}
        with tarfile.open(tar_path) as tar:
            for member in tar:
                if not member.isfile():
                    continue
                key, _, ext = member.name.rpartition(".")
                ext = ext.lower()
                if ext == "json":
                    pending.setdefault(key, {})["json"] = tar.extractfile(member).read()
                elif ext in IMAGE_EXTS:
                    if read_images:
                        pending.setdefault(key, {})["image"] = tar.extractfile(member).read()
                        pending[key]["image_ext"] = ext.encode()
                    else:
                        pending.setdefault(key, {})["image"] = True
                        pending[key]["image_ext"] = ext.encode()
                else:
                    continue
                parts = pending.get(key, {})
                if "json" not in parts or "image" not in parts:
                    continue
                raw_jpg = parts["image"]
                ext_s = (parts["image_ext"] or b"jpg").decode()
                del pending[key]
                yield {
                    "tar_path": tar_path,
                    "key": key,
                    "image_ext": ext_s,
                    "image_bytes": raw_jpg if isinstance(raw_jpg, bytes) else None,
                    "label": json.loads(parts["json"]),
                }
    # Loose pairs are not part of this dataset's shards, but leaving them
    # unsupported is safer than silently producing a half dataset.


def _bbox_of(obj: dict[str, Any]) -> tuple[float, float, float, float] | None:
    """Return (x0, y0, x1, y1) in pixels, from bbox or corners."""
    corners = obj.get("corners")
    if corners is not None:
        c = np.asarray(corners, dtype=np.float64)
        if c.shape == (4, 2) and np.isfinite(c).all():
            return float(c[:, 0].min()), float(c[:, 1].min()), float(c[:, 0].max()), float(c[:, 1].max())
    bbox = obj.get("bbox")
    if bbox is not None:
        b = np.asarray(bbox, dtype=np.float64)
        if b.shape == (4,) and np.isfinite(b).all():
            x, y, w, h = [float(v) for v in b]
            return x, y, x + w, y + h
    return None


def _clip_bbox(box: tuple[float, float, float, float], w: int, h: int) -> tuple[float, float, float, float]:
    x0, y0, x1, y1 = box
    return max(0.0, min(float(w), x0)), max(0.0, min(float(h), y0)), max(0.0, min(float(w), x1)), max(0.0, min(float(h), y1))


def _padded_mask_bbox(box: tuple[float, float, float, float], w: int, h: int) -> tuple[float, float, float, float]:
    x0, y0, x1, y1 = _clip_bbox(box, w, h)
    px = (x1 - x0) * MASK_PAD
    py = (y1 - y0) * MASK_PAD
    return _clip_bbox((x0 - px, y0 - py, x1 + px, y1 + py), w, h)


def _intersection(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> float:
    x0 = max(a[0], b[0]); y0 = max(a[1], b[1]); x1 = min(a[2], b[2]); y1 = min(a[3], b[3])
    return max(0.0, x1 - x0) * max(0.0, y1 - y0)


def _area(a: tuple[float, float, float, float]) -> float:
    return max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])


def _quad_from_corners(corners: Any, w: int, h: int):
    """Validate/normalize a corner list.

    Returns (normalized_4x2, flags) where flags is a set containing
    'out_of_bounds', 'clipped', 'invalid_geometry', 'too_small'.  Corners are
    clipped to the image rectangle; the caller decides whether a clipped quad is
    acceptable.  The returned order is the original cyclic order.
    """
    flags: set[str] = set()
    try:
        c = np.asarray(corners, dtype=np.float64)
    except Exception:
        return None, {"invalid_geometry"}
    if c.shape != (4, 2) or not np.isfinite(c).all():
        return None, {"invalid_geometry"}
    if c[:, 0].min() < 0 or c[:, 1].min() < 0 or c[:, 0].max() > w or c[:, 1].max() > h:
        flags.add("out_of_bounds")
        c = np.clip(c, [0.0, 0.0], [float(w), float(h)])
        flags.add("clipped")
    # Geometry is checked in 960px-equivalent pixels to match check_dataset.py.
    gain = TARGET_IMGSZ / float(max(w, h))
    px = c * gain
    edges = np.roll(px, -1, axis=0) - px
    side = np.linalg.norm(edges, axis=1)
    if side.min() < MIN_SIDE_AT_960 or side.min() < 1e-6:
        flags.add("too_small")
    cross = edges[:, 0] * np.roll(edges[:, 1], -1) - edges[:, 1] * np.roll(edges[:, 0], -1)
    if not (np.all(cross > 0) or np.all(cross < 0)):
        flags.add("invalid_geometry")
    area = 0.5 * abs(float(np.dot(px[:, 0], np.roll(px[:, 1], -1)) - np.dot(px[:, 1], np.roll(px[:, 0], -1))))
    if area < 1e-3:
        flags.add("invalid_geometry")
    return c / np.array([float(w), float(h)]), flags


def _bbox_quad(box: tuple[float, float, float, float], w: int, h: int):
    x0, y0, x1, y1 = _clip_bbox(box, w, h)
    c = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], dtype=np.float64)
    norm, _ = _quad_from_corners(c, w, h)
    return norm


def _sticker_size_guess(sticker: str | None, source: str) -> str | None:
    """Infer small/large for mixed_armor objects without an explicit size.

    Rules are based on the official 2025 robot specification (hero = 4 large
    armour modules; engineer/infantry/sentry = small).  Sentry is masked for
    mixed because its armour type changed between 2021 and 2025, and outpost is
    not mapped.  qdu_damo/qdu_gimbal_* have explicit sizes and never rely on
    this function.
    """
    if source != MIXED_SOURCE:
        return None
    if sticker == "1":
        return "large"
    if sticker in {"2", "3", "4", "5"}:
        return "small"
    return None


def _map_object(
    obj: dict[str, Any],
    source: str,
    w: int,
    h: int,
    infer_mixed_size: bool,
) -> dict[str, Any]:
    """Map one raw object to {'action': pos|mask|bg, ...}.

    pos  -> class_id, corners (normalized), bbox
    mask -> bbox (pixel)
    bg   -> deliberately background
    """
    role = obj.get("role") or "positive"
    color = obj.get("color")
    size = obj.get("size")
    sticker = obj.get("sticker")
    flags = obj.get("flags") or []
    raw_bbox = _bbox_of(obj)

    if role == "negative":
        return {"action": "bg", "reason": "negative"}
    if role == "ignore":
        if raw_bbox is None:
            return {"action": "skip_image", "reason": "ignore_without_bbox"}
        return {"action": "mask", "bbox": raw_bbox, "reason": "role_ignore"}

    if color in ("gray", "purple"):
        return {"action": "bg", "reason": f"color_{color}"}
    if color not in ("blue", "red"):
        if raw_bbox is None:
            return {"action": "skip_image", "reason": "unknown_color_without_bbox"}
        return {"action": "mask", "bbox": raw_bbox, "reason": "color_missing"}

    if "unlit" in flags:
        return {"action": "bg", "reason": "unlit"}

    # Class: explicit size always wins.  Only mixed_armor needs the robot-type
    # rule; qdu positives carry an explicit size.
    is_large: bool | None = None
    if size in ("small", "large"):
        is_large = size == "large"
    elif infer_mixed_size:
        guess = _sticker_size_guess(sticker, source)
        if guess is not None:
            is_large = guess == "large"
    if is_large is None:
        if raw_bbox is None:
            return {"action": "skip_image", "reason": "no_class_without_bbox"}
        what = f"sticker={sticker}" if sticker else "no_size"
        return {"action": "mask", "bbox": raw_bbox, "reason": f"unmapped_class:{what}"}

    class_id = CLASS_MAP[(color, "large" if is_large else "small")]

    if obj.get("corners"):
        norm, gflags = _quad_from_corners(obj["corners"], w, h)
        if norm is None or "invalid_geometry" in gflags:
            if raw_bbox is None:
                return {"action": "skip_image", "reason": "invalid_corners_without_bbox"}
            return {"action": "mask", "bbox": raw_bbox, "reason": "invalid_geometry"}
        # A clipped, degenerate quad is masked rather than trained as a tiny
        # fragment.  A merely out-of-bounds quad is kept clipped.
        if "too_small" in gflags:
            return {"action": "mask", "bbox": raw_bbox, "reason": "too_small"}
        pbox = _bbox_of({"corners": norm * np.array([w, h])})
        return {
            "action": "pos",
            "class_id": class_id,
            "corners": norm,
            "bbox": pbox,
            "flags": gflags,
        }

    if raw_bbox is not None:
        norm = _bbox_quad(raw_bbox, w, h)
        if norm is None:
            return {"action": "skip_image", "reason": "bbox_quad_invalid"}
        return {
            "action": "pos",
            "class_id": class_id,
            "corners": norm,
            "bbox": raw_bbox,
            "flags": {"bbox_only"},
        }
    return {"action": "skip_image", "reason": "no_corners_or_bbox"}


def _plan_sample(
    tar_path: Path,
    key: str,
    image_ext: str,
    label: dict[str, Any],
    infer_mixed_size: bool,
) -> ImagePlan:
    im = label.get("image") or {}
    w = int(im.get("width") or 0)
    h = int(im.get("height") or 0)
    source = str(im.get("source") or tar_path.parent.parent.name)
    sequence = str(im.get("sequence") or "unknown")
    plan = ImagePlan(
        tar_path=str(tar_path),
        key=key,
        image_ext=image_ext,
        source=source,
        sequence=sequence,
        width=w,
        height=h,
    )
    if w <= 0 or h <= 0:
        plan.include = False
        plan.exclude_reason = "invalid_image_size"
        return plan

    pos_boxes: list[tuple[float, float, float, float]] = []
    mask_boxes: list[tuple[float, float, float, float]] = []
    for obj in label.get("objects", []) or []:
        plan.raw_objects += 1
        res = _map_object(obj, source, w, h, infer_mixed_size)
        action = res["action"]
        if action == "bg":
            plan.background_objects += 1
        elif action == "mask":
            plan.masked_objects += 1
            if res.get("bbox") is not None:
                mask_boxes.append(_padded_mask_bbox(res["bbox"], w, h))
        elif action == "skip_image":
            plan.include = False
            plan.exclude_reason = res.get("reason", "skip")
            return plan
        elif action == "pos":
            plan.classes.append(int(res["class_id"]))
            pos_boxes.append(res["bbox"])
            if "out_of_bounds" in res["flags"]:
                plan.out_of_bounds_objects += 1
            if "clipped" in res["flags"]:
                plan.clipped_objects += 1
            corners = res["corners"]
            coords = " ".join(f"{v:.6f}" for v in corners.reshape(-1))
            plan.labels.append(f"{int(res['class_id'])} {coords}")
        else:  # pragma: no cover - defensive
            plan.include = False
            plan.exclude_reason = f"unknown_action:{action}"
            return plan

    # If a mask covers a positive box, the image is ambiguous: do not train it.
    for pb in pos_boxes:
        parea = max(_area(pb), 1.0)
        for mb in mask_boxes:
            if _intersection(pb, mb) / parea > 0.20:
                plan.include = False
                plan.exclude_reason = "mask_overlaps_positive"
                return plan

    plan.masks = mask_boxes
    return plan


def _load_sources(meta_root: Path) -> list[dict[str, str]]:
    p = meta_root / "sources.csv"
    if not p.is_file():
        return []
    with p.open(newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def _write_sources_md(out: Path, sources: list[dict[str, str]]) -> None:
    lines = [
        "# Public pretraining data sources",
        "",
        "Source dataset: <https://huggingface.co/datasets/rmcv/armor> (as downloaded 2026-12-27).",
        "",
        "The source dataset is a multi-team RoboMaster armour dataset.  Images and",
        "annotations below are from `rmcv/armor`; its `LICENSE.md` says data is",
        "licensed per source according to `sources.csv`, and the tools/docs are MIT.",
        "",
        "| source | team | year | license | label tool | origin |",
        "|---|---|---|---|---|---|",
    ]
    for row in sources:
        lines.append(
            "| {source} | {team} | {year} | {license} | {label_tool} | {origin} |".format(
                source=row.get("source", ""), team=row.get("team", ""), year=row.get("year", ""),
                license=row.get("license", ""), label_tool=row.get("label_tool", ""),
                origin=row.get("origin", ""),
            )
        )
    lines += [
        "",
        "## Mapping used by `prepare_rmcv_armor.py`",
        "",
        "* qdu_* (2026, Qingdao University): explicit `color` + `size` -> four project classes.",
        "* mixed_armor (ARTINX, 2021-2025): `size` when present; otherwise sticker `1` (hero) -> big,",
        "  stickers `2`-`5` (engineer/infantry) -> small.  `sentry` and `outpost` are masked",
        "  because their armour type changed across these seasons.  `base` with `size: large` -> big.",
        "  The official 2025 robot specification (RoboMaster 2025 Robot Building Specifications",
        "  V1.2.0, section 2.3 / table of referee-system airborne modules) lists hero as 4 large and",
        "  engineer/infantry/sentry as small armour modules.  This is a pretraining assumption and",
        "  is not a substitute for the team's own 2026 labels.",
        "* grey/purple/unlit objects are background; `role=ignore` and ambiguous objects are",
        "  masked grey (114,114,114) and never trained as background.  Masks that would cover a",
        "  positive object cause the whole image to be skipped.",
        "* mixed_armor caveat: its annotations are CC-BY-4.0, but the upstream image provenance",
        "  is unknown and the maintainers mark it research-only.  It is used here only for internal",
        "  research pretraining; do not redistribute these images or a model derived solely from",
        "  them without checking the source terms.  The team's own data is the final training and",
        "  evaluation set.",
        "",
        "See the raw `README.md`, `LICENSE.md`, `sources.csv` and `stickers.json` copied into",
        "`source_metadata/` for the original terms.",
    ]
    (out / "SOURCES.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def _split_mixed(
    plans: list[ImagePlan],
    val_ratio: float,
    max_seq_fraction: float,
    seed: int,
) -> tuple[set[str], dict[str, int], dict[str, list[str]]]:
    """Choose mixed_armor validation sequences (no sequence crosses splits)."""
    per_seq_images: collections.Counter[str] = collections.Counter()
    per_seq_classes: dict[str, set[int]] = collections.defaultdict(set)
    for p in plans:
        if p.source != MIXED_SOURCE or not p.include or p.split:
            continue
        per_seq_images[p.sequence] += 1
        per_seq_classes[p.sequence].update(p.classes)
    total = sum(per_seq_images.values())
    target = int(math.ceil(total * val_ratio))
    if target <= 0:
        return set(), {}, {}
    eligible = [
        s for s, n in per_seq_images.items()
        if n > 0 and n <= max_seq_fraction * total
    ]
    rng = random.Random(seed)
    rng.shuffle(eligible)
    selected: list[str] = []
    count = 0
    for s in eligible:
        if count >= target:
            break
        selected.append(s)
        count += per_seq_images[s]
    # Ensure every class appears in validation.  Add the smallest remaining
    # eligible sequence that contains the missing class.
    covered = set().union(*(per_seq_classes[s] for s in selected)) if selected else set()
    for cls in range(NUM_CLASSES):
        if cls in covered:
            continue
        candidates = [
            s for s in eligible
            if s not in selected and cls in per_seq_classes[s]
        ]
        if not candidates:
            candidates = [
                s for s in per_seq_images
                if s not in selected and cls in per_seq_classes[s]
            ]
        if candidates:
            s = min(candidates, key=lambda x: (per_seq_images[x], x))
            selected.append(s)
            count += per_seq_images[s]
            covered |= per_seq_classes[s]
    sel = set(selected)
    info = {
        "mixed_total_included": total,
        "target_val_images": target,
        "max_sequence_fraction": max_seq_fraction,
        "eligible_sequences": len(eligible),
        "selected_val_sequences": sorted(sel),
    }
    return sel, per_seq_images, {s: sorted(per_seq_classes[s]) for s in sel}


def _dataset_yaml(root: Path, train: str, val: str) -> dict[str, Any]:
    return {
        "path": str(root),
        "train": train,
        "val": val,
        "nc": NUM_CLASSES,
        "names": {i: n for i, n in enumerate(CLASS_NAMES)},
    }


def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--input", required=True, help="rmcv/armor root (contains data/<source>/train/*.tar)")
    ap.add_argument("--output", required=True, help="output YOLO-OBB dataset directory")
    ap.add_argument("--test-sources", default=",".join(DEFAULT_TEST_SOURCES),
                    help="comma-separated sources held out as 2026-domain test (default qdu_gimbal_0507)")
    ap.add_argument("--val-ratio", type=float, default=DEFAULT_VAL_RATIO,
                    help="fraction of mixed_armor images used for validation (by sequence)")
    ap.add_argument("--max-seq-fraction", type=float, default=DEFAULT_MAX_SEQ_FRACTION,
                    help="never put a mixed sequence larger than this fraction in val")
    ap.add_argument("--seed", type=int, default=DEFAULT_SEED)
    ap.add_argument("--no-infer-mixed-size", action="store_true",
                    help="do not infer mixed_armor size from sticker/robot type; only explicit size")
    ap.add_argument("--dry-run", action="store_true", help="only print planning statistics")
    ap.add_argument("--overwrite", action="store_true", help="remove an existing output directory first")
    ap.add_argument("--skip-image-dimension-check", action="store_true",
                    help="do not decode the image header to verify label width/height")
    return ap


def main(argv: Iterable[str] | None = None) -> int:
    args = build_arg_parser().parse_args(list(argv) if argv is not None else None)
    inp = Path(args.input).expanduser().resolve()
    out = Path(args.output).expanduser().resolve()
    if not inp.is_dir():
        raise SystemExit(f"input directory not found: {inp}")
    if out.exists() and any(out.iterdir()):
        if args.dry_run:
            pass
        elif not args.overwrite:
            raise SystemExit(f"output directory is not empty: {out} (use --overwrite)")
    if out.exists() and args.overwrite and not args.dry_run:
        shutil.rmtree(out)
    if out.exists() and not args.dry_run:
        shutil.rmtree(out)

    test_sources = {s.strip() for s in args.test_sources.split(",") if s.strip()}
    infer_mixed_size = not args.no_infer_mixed_size
    test_folder = "test_" + "_".join(sorted(test_sources)) if test_sources else "test"

    print(f"[plan] scanning {inp} ...", flush=True)
    plans: list[ImagePlan] = []
    plan_by_key: dict[tuple[str, str], ImagePlan] = {}
    exclusions: collections.Counter[str] = collections.Counter()
    for sample in iter_samples(inp, read_images=False):
        p = _plan_sample(sample["tar_path"], sample["key"], sample["image_ext"], sample["label"], infer_mixed_size)
        plans.append(p)
        plan_by_key[(p.tar_path, p.key)] = p
        if not p.include:
            exclusions[p.exclude_reason] += 1

    # Base assignment: test sources go to test; mixed is split below; anything
    # else (qdu_damo, qdu_gimbal_0509) goes to train.
    for p in plans:
        if p.source in test_sources:
            p.split = "test"
        elif p.source != MIXED_SOURCE:
            p.split = "train"
    mixed_plans = [p for p in plans if p.source == MIXED_SOURCE and p.split == ""]
    val_seqs, per_seq, val_seq_classes = _split_mixed(mixed_plans, args.val_ratio, args.max_seq_fraction, args.seed)
    for p in mixed_plans:
        p.split = "val" if p.sequence in val_seqs else "train"

    incl = [p for p in plans if p.include]
    class_counts: dict[str, collections.Counter] = {s: collections.Counter() for s in ("train", "val", "test")}
    image_counts: dict[str, collections.Counter] = {s: collections.Counter() for s in ("train", "val", "test")}
    masked_counts: dict[str, int] = collections.Counter()
    source_counts: dict[str, collections.Counter] = {s: collections.Counter() for s in ("train", "val", "test")}
    for p in incl:
        image_counts[p.split][p.source] += 1
        source_counts[p.split][p.source] += 1
        if p.masks:
            masked_counts[p.split] += 1
        for c in p.classes:
            class_counts[p.split][c] += 1

    total_by_source = collections.Counter(p.source for p in plans)
    print("\n[plan] raw images by source:")
    for s, n in sorted(total_by_source.items()):
        print(f"  {s:20s} {n}")
    print("\n[plan] included images by split/source:")
    for split in ("train", "val", "test"):
        print(f"  {split}: {sum(image_counts[split].values())} images, {sum(class_counts[split].values())} objects, "
              f"{masked_counts[split]} masked images")
        for s, n in sorted(image_counts[split].items()):
            print(f"    {s:20s} {n}")
    print("\n[plan] class counts (objects):")
    for split in ("train", "val", "test"):
        print(f"  {split}: " + ", ".join(f"{CLASS_NAMES[c]}={class_counts[split][c]}" for c in range(NUM_CLASSES)))
    print("\n[plan] excluded images:", dict(exclusions))
    if val_seqs:
        print("\n[plan] mixed validation sequences:")
        for s in sorted(val_seqs):
            print(f"  {s}: {per_seq[s]} images, classes={val_seq_classes[s]}")
        print(f"  mixed total included={per_seq and sum(per_seq.values())}, target={math.ceil(sum(per_seq.values())*args.val_ratio)}")
    stats = {
        "input": str(inp),
        "output": str(out),
        "dataset": "rmcv/armor",
        "class_names": list(CLASS_NAMES),
        "test_sources": sorted(test_sources),
        "raw_images_by_source": dict(sorted(total_by_source.items())),
        "included_images_by_split_source": {s: dict(image_counts[s]) for s in image_counts},
        "class_counts_by_split": {s: {CLASS_NAMES[c]: int(class_counts[s][c]) for c in range(NUM_CLASSES)} for s in class_counts},
        "masked_images_by_split": dict(masked_counts),
        "excluded_image_reasons": dict(exclusions),
        "test_split_sequences": sorted({p.sequence for p in incl if p.split == "test"}),
        "val_mixed_sequences": sorted(val_seqs),
        "val_mixed_sequence_classes": val_seq_classes,
        "val_ratio": args.val_ratio,
        "seed": args.seed,
        "infer_mixed_size": infer_mixed_size,
        "note": "masked objects are painted grey and are not supervised; see SOURCES.md",
    }
    if args.dry_run:
        print("\n[dry-run] no files written.")
        print(json.dumps(stats, ensure_ascii=False, indent=2)[:4000])
        return 0

    # Create output.
    for split in ("train", "val", test_folder):
        (out / "images" / split).mkdir(parents=True, exist_ok=True)
        (out / "labels" / split).mkdir(parents=True, exist_ok=True)
    (out / "source_metadata").mkdir(parents=True, exist_ok=True)
    for name in ("README.md", "LICENSE.md", "sources.csv", "stickers.json"):
        src = inp / name
        if src.is_file():
            shutil.copy2(src, out / "source_metadata" / name)

    # Write pass.
    print("\n[write] decoding/writing images (this is the slow pass) ...", flush=True)
    written = 0
    skipped_mismatch = 0
    manifest_rows: list[dict[str, Any]] = []
    for sample in iter_samples(inp, read_images=True):
        p = plan_by_key.get((str(sample["tar_path"]), sample["key"]))
        if p is None or not p.include:
            continue
        try:
            im = Image.open(io.BytesIO(sample["image_bytes"]))
            im.load()
        except Exception as exc:
            print(f"[warn] cannot decode {p.source}/{p.key}: {exc}", flush=True)
            skipped_mismatch += 1
            continue
        if not args.skip_image_dimension_check and (im.width != p.width or im.height != p.height):
            print(f"[warn] size mismatch {p.source}/{p.key}: label={p.width}x{p.height} actual={im.width}x{im.height}; skipping", flush=True)
            skipped_mismatch += 1
            continue
        split_dir = test_folder if p.split == "test" else p.split
        stem = f"{p.source}__{p.key}".replace("/", "__").replace("\\", "__")
        img_name = f"{stem}.jpg"
        label_name = f"{stem}.txt"
        if p.masks:
            im = im.convert("RGB")
            draw = ImageDraw.Draw(im)
            for box in p.masks:
                draw.rectangle([round(box[0]), round(box[1]), round(box[2]), round(box[3])], fill=MASK_GRAY)
            buf = io.BytesIO()
            im.save(buf, format="JPEG", quality=95)
            (out / "images" / split_dir / img_name).write_bytes(buf.getvalue())
        else:
            # Preserve original JPEG bytes exactly for unmasked images.
            if p.image_ext.lower() in ("jpg", "jpeg"):
                (out / "images" / split_dir / img_name).write_bytes(sample["image_bytes"])
            else:
                # Convert the rare non-JPEG input to JPEG for a consistent tree.
                im.convert("RGB").save(out / "images" / split_dir / img_name, format="JPEG", quality=95)
        (out / "labels" / split_dir / label_name).write_text(
            "\n".join(p.labels) + ("\n" if p.labels else ""), encoding="utf-8"
        )
        manifest_rows.append({
            "split": p.split, "source": p.source, "sequence": p.sequence, "key": p.key,
            "image": f"images/{split_dir}/{img_name}", "image_width": p.width, "image_height": p.height,
            "positives": len(p.labels), "masks": len(p.masks),
            "classes": ",".join(CLASS_NAMES[c] for c in p.classes),
        })
        written += 1
        if written % 1000 == 0:
            print(f"[write] {written} images", flush=True)
    print(f"[write] wrote {written} images, skipped {skipped_mismatch} due to decode/size mismatch", flush=True)

    # YAMLs.
    yaml_main = _dataset_yaml(out, "images/train", "images/val")
    (out / "dataset.yaml").write_text(yaml.safe_dump(yaml_main, sort_keys=False, allow_unicode=True), encoding="utf-8")
    yaml_test = _dataset_yaml(out, "images/train", f"images/{test_folder}")
    (out / f"dataset_{test_folder}.yaml").write_text(yaml.safe_dump(yaml_test, sort_keys=False, allow_unicode=True), encoding="utf-8")

    # Manifest and stats.
    with (out / "manifest.csv").open("w", newline="", encoding="utf-8") as f:
        wr = csv.DictWriter(f, fieldnames=list(manifest_rows[0].keys()) if manifest_rows else ["split"])
        wr.writeheader()
        wr.writerows(manifest_rows)
    stats["written_images"] = written
    stats["skipped_due_to_image_mismatch"] = skipped_mismatch
    stats["dataset_yaml"] = str(out / "dataset.yaml")
    stats["test_dataset_yaml"] = str(out / f"dataset_{test_folder}.yaml")
    (out / "stats.json").write_text(json.dumps(stats, ensure_ascii=False, indent=2), encoding="utf-8")
    (out / "splits.json").write_text(json.dumps({
        "train_sequences": sorted({p.sequence for p in incl if p.split == "train"}),
        "val_sequences": sorted({p.sequence for p in incl if p.split == "val"}),
        "test_sequences": sorted({p.sequence for p in incl if p.split == "test"}),
        "val_mixed_sequences": sorted(val_seqs),
    }, ensure_ascii=False, indent=2), encoding="utf-8")
    _write_sources_md(out, _load_sources(inp))
    print(f"[done] dataset root: {out}")
    print(f"[done] main YAML: {out/'dataset.yaml'}")
    print(f"[done] test YAML: {out/f'dataset_{test_folder}.yaml'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
