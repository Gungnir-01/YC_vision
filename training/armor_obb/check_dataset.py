#!/usr/bin/env python3
"""Check (and optionally split / synthesize) a YOLO-OBB armor dataset.

This tool validates the things that actually break Ultralytics OBB training:

* dataset YAML: ``path`` / ``train`` / ``val`` / ``nc`` and the fixed class
  order ``0 blue_small, 1 blue_big, 2 red_small, 3 red_big``;
* label format: exactly **9 columns** per line --
  ``class x1 y1 x2 y2 x3 y3 x4 y4`` with normalized 0..1 corner coordinates
  (a 5-column detect label or an 8-column polygon is rejected);
* geometry: finite normalized corners, non-degenerate convex quad, minimum
  side length at the 960x960 model input, rectangle sanity (warning);
* files: every image is readable, label files are paired via the standard
  ``images/`` -> ``labels/`` path replacement; missing/empty labels are
  reported as background images (allowed by YOLO, can be disabled with
  ``--require-labels``);
* split hygiene: train and val must not share image files.

It can also:
* ``--split-source SRC --split-out OUT``: split a flat ``SRC/images`` +
  ``SRC/labels`` collection into ``OUT/images/{train,val}`` and write
  ``OUT/dataset.yaml`` deterministically (seeded shuffle);
* ``--make-synthetic DIR``: generate a tiny fake OBB dataset (blue/red rotated
  armor-like plates) for smoke tests.  No real data is used or needed.

Examples::

    python check_dataset.py --data dataset.example.yaml
    python check_dataset.py --split-source /data/armor_raw --split-out /data/armor_obb --val-ratio 0.15
    python check_dataset.py --make-synthetic /tmp/yc_obb_smoke/dataset

Exit code is 0 when no errors were found (warnings are allowed unless --strict).
"""

from __future__ import annotations

import argparse
import math
import random
import shutil
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Sequence

import numpy as np
import yaml
from PIL import Image, ImageDraw

# Make sibling imports work regardless of the current working directory.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from mnv3_backbone import CLASS_NAMES, NUM_CLASSES, TARGET_IMGSZ  # noqa: E402

#: Image extensions accepted by Ultralytics (subset covering normal datasets).
IMAGE_EXTENSIONS = {".bmp", ".dng", ".heic", ".heif", ".jpeg", ".jpg", ".png", ".tif", ".tiff", ".webp"}
OBB_COLUMNS = 9  # class + 4 corners * (x, y)


@dataclass
class DatasetReport:
    """Result of :func:`validate_dataset`."""

    yaml_path: Path
    root: Path
    splits: dict[str, dict[str, Any]] = field(default_factory=dict)
    class_counts: dict[int, int] = field(default_factory=dict)
    errors: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    min_side_px: float = 2.0
    strict: bool = False

    @property
    def ok(self) -> bool:
        return not self.errors

    def as_dict(self) -> dict[str, Any]:
        return {
            "yaml": str(self.yaml_path),
            "root": str(self.root),
            "splits": self.splits,
            "class_counts": {CLASS_NAMES[i]: self.class_counts.get(i, 0) for i in range(NUM_CLASSES)},
            "errors": self.errors,
            "warnings": self.warnings,
            "strict": self.strict,
        }


# ---------------------------------------------------------------------------
# YAML / path helpers
# ---------------------------------------------------------------------------
def _read_data_yaml(data_yaml: str | Path) -> dict[str, Any]:
    path = Path(data_yaml).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(f"dataset YAML not found: {path}")
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"{path} is not a YAML mapping")
    return data


def resolve_dataset_root(data_yaml: str | Path, data: dict[str, Any] | None = None) -> Path:
    """Resolve the dataset root the same way Ultralytics does for absolute paths.

    A relative ``path`` is resolved against the current working directory if it
    exists there; otherwise an error is raised, because Ultralytics would fall
    back to its global ``datasets_dir`` and silently look elsewhere.  Use an
    absolute path in production dataset YAMLs (see ``dataset.example.yaml``).
    """
    path = Path(data_yaml).expanduser().resolve()
    data = data if data is not None else _read_data_yaml(path)
    raw = data.get("path")
    if raw in (None, ""):
        return path.parent
    root = Path(str(raw)).expanduser()
    if root.is_absolute():
        return root.resolve()
    candidate = (Path.cwd() / root).resolve()
    if candidate.exists():
        return candidate
    raise ValueError(
        f"data YAML {path} has relative 'path: {raw}' which does not exist relative to the "
        f"current directory ({Path.cwd()}). Use an absolute path so Ultralytics resolves it "
        f"the same way this checker does."
    )


def _class_names_from_yaml(data: dict[str, Any]) -> list[str]:
    names = data.get("names")
    if isinstance(names, dict):
        try:
            keys = sorted(int(k) for k in names)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"'names' keys must be integer class ids, got {list(names)}") from exc
        if keys != list(range(len(keys))):
            raise ValueError(f"'names' keys must be 0..nc-1 without gaps, got {keys}")
        return [str(names[k] if k in names else names[str(k)]) for k in keys]
    if isinstance(names, (list, tuple)):
        return [str(x) for x in names]
    if names is None:
        raise ValueError("dataset YAML is missing 'names'")
    raise ValueError(f"'names' must be a list or mapping, got {type(names).__name__}")


def _split_image_paths(root: Path, entries: str | Sequence[str]) -> list[Path]:
    """Resolve one YAML ``train``/``val`` entry (directory or .txt list) to images."""
    if isinstance(entries, (str, Path)):
        entries = [entries]
    images: list[Path] = []
    for entry in entries:
        target = (root / str(entry)).resolve()
        if target.is_dir():
            images.extend(_list_images(target))
        elif target.is_file() and target.suffix.lower() == ".txt":
            for line in target.read_text(encoding="utf-8").splitlines():
                line = line.strip()
                if not line or line.startswith("#"):
                    continue
                item = Path(line)
                item = item if item.is_absolute() else (target.parent / item)
                images.append(item.resolve())
        else:
            raise FileNotFoundError(
                f"split entry {entry!r} resolved to {target}, which is neither a directory nor a .txt image list"
            )
    return sorted(images)


def _list_images(directory: Path) -> list[Path]:
    return sorted(
        p for p in directory.rglob("*") if p.is_file() and p.suffix.lower() in IMAGE_EXTENSIONS
    )


def _label_path_for_image(image_path: Path) -> Path:
    """Standard YOLO mapping: replace the last ``images`` directory with ``labels``."""
    parts = list(image_path.parts)
    for i in range(len(parts) - 1, -1, -1):
        if parts[i] == "images":
            parts[i] = "labels"
            return Path(*parts).with_suffix(".txt")
    # Fallback: sibling .txt (Ultralytics only replaces when "/images/" occurs).
    return image_path.with_suffix(".txt")


# ---------------------------------------------------------------------------
# OBB label parsing / geometry
# ---------------------------------------------------------------------------
def parse_obb_label_line(
    line: str, line_no: int, label_path: Path, image_size: tuple[int, int]
) -> tuple[int, np.ndarray, list[str], list[str]]:
    """Parse and sanity-check one YOLO-OBB label row.

    Normalized coordinates are converted to pixels in the 960x960 letterboxed
    model input using the image's real aspect ratio (uniform ``gain``; the
    letterbox padding does not change lengths or angles), so geometry checks
    and the minimum-side check match what the trainer sees.

    Returns:
        ``(class_id, corners_px_in_model_input, errors, warnings)``.
    """
    errors: list[str] = []
    warnings: list[str] = []
    where = f"{label_path}:{line_no}"
    parts = line.split()
    if len(parts) != OBB_COLUMNS:
        errors.append(
            f"{where}: expected {OBB_COLUMNS} columns (class + 4 corners x1 y1 ... x4 y4), got {len(parts)}. "
            f"{'5-column detect labels are not valid for OBB training.' if len(parts) == 5 else ''}"
        )
        return -1, np.zeros((4, 2), dtype=np.float64), errors, warnings
    try:
        cls_val = float(parts[0])
        if not cls_val.is_integer():
            errors.append(f"{where}: class id {parts[0]!r} is not an integer")
            return -1, np.zeros((4, 2), dtype=np.float64), errors, warnings
        cls_id = int(cls_val)
    except ValueError:
        errors.append(f"{where}: class id {parts[0]!r} is not numeric")
        return -1, np.zeros((4, 2), dtype=np.float64), errors, warnings
    if not 0 <= cls_id < NUM_CLASSES:
        errors.append(f"{where}: class id {cls_id} out of range 0..{NUM_CLASSES - 1} ({', '.join(CLASS_NAMES)})")
        return cls_id, np.zeros((4, 2), dtype=np.float64), errors, warnings
    try:
        coords = np.array([float(x) for x in parts[1:]], dtype=np.float64).reshape(4, 2)
    except ValueError:
        errors.append(f"{where}: corner coordinates are not numeric: {' '.join(parts[1:])!r}")
        return cls_id, np.zeros((4, 2), dtype=np.float64), errors, warnings
    if not np.isfinite(coords).all():
        errors.append(f"{where}: non-finite corner coordinates")
        return cls_id, coords, errors, warnings

    eps = 0.01  # tolerate tiny annotation overshoot, matching Ultralytics' 1.01 bound
    if coords.max() > 1.0 + eps or coords.min() < -eps:
        errors.append(f"{where}: coordinates are not normalized to 0..1 (min={coords.min():.4f}, max={coords.max():.4f})")
        return cls_id, coords, errors, warnings
    if coords.max() > 1.0 + 1e-6 or coords.min() < -1e-6:
        warnings.append(f"{where}: coordinates slightly outside 0..1 (clamped by Ultralytics; min={coords.min():.4f}, max={coords.max():.4f})")

    width, height = int(image_size[0]), int(image_size[1])
    if width <= 0 or height <= 0:
        errors.append(f"{where}: image has invalid dimensions {width}x{height}")
        return cls_id, coords, errors, warnings
    gain = TARGET_IMGSZ / float(max(width, height))
    corners_px = coords * np.array([width, height], dtype=np.float64) * gain
    edges = np.roll(corners_px, -1, axis=0) - corners_px
    side_lengths = np.linalg.norm(edges, axis=1)
    if side_lengths.min() < 1e-6:
        errors.append(f"{where}: duplicate corners (zero-length edge)")
        return cls_id, corners_px, errors, warnings
    cross = edges[:, 0] * np.roll(edges[:, 1], -1) - edges[:, 1] * np.roll(edges[:, 0], -1)
    if not (np.all(cross > 0) or np.all(cross < 0)):
        errors.append(f"{where}: corners are not a convex quad (self-intersecting or concave); order them around the rectangle")
        return cls_id, corners_px, errors, warnings
    area = 0.5 * abs(float(np.dot(corners_px[:, 0], np.roll(corners_px[:, 1], -1)) - np.dot(corners_px[:, 1], np.roll(corners_px[:, 0], -1))))
    if area < 1e-3:
        errors.append(f"{where}: degenerate zero-area box")
        return cls_id, corners_px, errors, warnings

    # Rectangle sanity: opposite sides similar, adjacent sides ~perpendicular.
    d1, d2, d3, d4 = side_lengths
    opp_err = max(abs(d1 - d3) / max(d1, d3), abs(d2 - d4) / max(d2, d4))
    adj_cos = max(abs(float(np.dot(edges[0], edges[1])) / (d1 * d2)), abs(float(np.dot(edges[1], edges[2])) / (d2 * d3)))
    if opp_err > 0.08 or adj_cos > 0.08:
        warnings.append(
            f"{where}: corners are not a near-rectangle (opposite-side mismatch={opp_err:.1%}, "
            f"adjacent-angle cos={adj_cos:.3f}); Ultralytics will fit a min-area rectangle"
        )

    min_side = float(side_lengths.min())
    if min_side < 2.0:
        # The OBB loss drops targets whose w or h is < 2 px at model input size.
        warnings.append(
            f"{where}: smallest side is {min_side:.2f} px at {TARGET_IMGSZ}x{TARGET_IMGSZ}; "
            f"Ultralytics drops boxes with w or h < 2 px during loss assignment"
        )
    return cls_id, corners_px, errors, warnings


# ---------------------------------------------------------------------------
# Dataset validation
# ---------------------------------------------------------------------------
def validate_dataset(
    data_yaml: str | Path,
    min_side_px: float = 2.0,
    require_labels: bool = False,
    strict: bool = False,
    verbose: bool = True,
) -> DatasetReport:
    """Validate a YOLO-OBB dataset YAML + images + labels.

    Args:
        data_yaml: Dataset YAML (same format as Ultralytics ``data=``).
        min_side_px: Minimum box side (pixels at 960) below which a warning is
            raised (the loss ignores w/h < 2 px).
        require_labels: Treat images without a label file as an error instead
            of a background/negative sample.
        strict: Treat warnings as errors.
        verbose: Print a human-readable report.

    Returns:
        :class:`DatasetReport` (``report.ok`` is False when errors exist).
    """
    yaml_path = Path(data_yaml).expanduser().resolve()
    data = _read_data_yaml(yaml_path)
    report = DatasetReport(yaml_path=yaml_path, root=Path(), min_side_px=min_side_px, strict=strict)
    try:
        report.root = resolve_dataset_root(yaml_path, data)
    except ValueError as exc:
        report.errors.append(str(exc))
        if verbose:
            _print_report(report)
        return report

    # --- class names / nc ---------------------------------------------------
    try:
        names = _class_names_from_yaml(data)
        if names != list(CLASS_NAMES):
            report.errors.append(
                f"class order mismatch: dataset has {names}, expected {list(CLASS_NAMES)} "
                f"(0 blue_small, 1 blue_big, 2 red_small, 3 red_big)"
            )
    except ValueError as exc:
        report.errors.append(str(exc))
    nc = data.get("nc")
    if nc is not None:
        try:
            if int(nc) != NUM_CLASSES:
                report.errors.append(f"dataset nc={nc}, expected nc={NUM_CLASSES}")
        except (TypeError, ValueError):
            report.errors.append(f"dataset nc={nc!r} is not an integer")

    # --- splits -------------------------------------------------------------
    if not report.root.is_dir():
        report.errors.append(f"dataset root does not exist or is not a directory: {report.root}")
        if verbose:
            _print_report(report)
        return report

    split_paths: dict[str, list[Path]] = {}
    for split in ("train", "val"):
        if not data.get(split):
            report.errors.append(f"dataset YAML is missing required '{split}:' entry")
            continue
        try:
            images = _split_image_paths(report.root, data[split])
        except FileNotFoundError as exc:
            report.errors.append(str(exc))
            continue
        if not images:
            report.errors.append(f"split '{split}' contains no images: {data[split]}")
            continue
        split_paths[split] = images

    # train/val overlap (data leakage) check
    if "train" in split_paths and "val" in split_paths:
        overlap = sorted(set(split_paths["train"]) & set(split_paths["val"]))
        if overlap:
            report.errors.append(f"train/val share {len(overlap)} image file(s), e.g. {overlap[0]}")

    total_objects = 0
    for split, images in split_paths.items():
        info: dict[str, Any] = {
            "images": len(images),
            "labels_found": 0,
            "background_images": 0,
            "missing_labels": 0,
            "objects": 0,
            "class_counts": {i: 0 for i in range(NUM_CLASSES)},
            "images_with_boxes": 0,
        }
        for image_path in images:
            if not image_path.is_file():
                report.errors.append(f"{split}: image listed but missing: {image_path}")
                continue
            try:
                with Image.open(image_path) as im:
                    width, height = im.size
                    im.verify()
                if width < 32 or height < 32:
                    report.warnings.append(f"{split}: very small image {width}x{height}: {image_path}")
            except Exception as exc:
                report.errors.append(f"{split}: unreadable image {image_path}: {exc}")
                continue
            image_size = (width, height)

            label_path = _label_path_for_image(image_path)
            if not label_path.is_file():
                info["missing_labels"] += 1
                info["background_images"] += 1
                msg = f"{split}: missing label file (treated as background): {image_path}"
                if require_labels:
                    report.errors.append(msg)
                else:
                    report.warnings.append(msg)
                continue

            info["labels_found"] += 1
            rows = [ln.strip() for ln in label_path.read_text(encoding="utf-8").splitlines() if ln.strip()]
            if not rows:
                info["background_images"] += 1
                continue
            info["images_with_boxes"] += 1
            for line_no, line in enumerate(rows, 1):
                cls_id, corners_px, errs, warns = parse_obb_label_line(line, line_no, label_path, image_size)
                report.errors.extend(errs)
                report.warnings.extend(warns)
                if errs:
                    continue
                info["objects"] += 1
                info["class_counts"][cls_id] += 1
                report.class_counts[cls_id] = report.class_counts.get(cls_id, 0) + 1
                if corners_px is not None and info["objects"] and min_side_px > 2.0:
                    edges = np.roll(corners_px, -1, axis=0) - corners_px
                    min_side = float(np.linalg.norm(edges, axis=1).min())
                    if min_side < min_side_px:
                        report.warnings.append(
                            f"{label_path}:{line_no}: smallest side {min_side:.2f} px < --min-side-px {min_side_px}"
                        )
            total_objects += info["objects"]
        report.splits[split] = info

    for cls_id, name in enumerate(CLASS_NAMES):
        if report.class_counts.get(cls_id, 0) == 0:
            report.warnings.append(f"no instances of class {cls_id} ({name}) found in the dataset")

    if strict:
        report.errors.extend(f"[strict] {w}" for w in report.warnings)

    if verbose:
        _print_report(report)
    return report


def _print_report(report: DatasetReport) -> None:
    print(f"dataset YAML : {report.yaml_path}")
    print(f"dataset root : {report.root}")
    for split, info in report.splits.items():
        counts = ", ".join(f"{CLASS_NAMES[i]}={info['class_counts'].get(i, 0)}" for i in range(NUM_CLASSES))
        print(
            f"  {split:<5}: images={info['images']}, labeled={info['labels_found']}, "
            f"background={info['background_images']}, objects={info['objects']} [{counts}]"
        )
    if report.class_counts:
        total = sum(report.class_counts.values())
        counts = ", ".join(f"{CLASS_NAMES[i]}={report.class_counts.get(i, 0)}" for i in range(NUM_CLASSES))
        print(f"  total: objects={total} [{counts}]")
    for warning in report.warnings[:50]:
        print(f"WARNING: {warning}")
    if len(report.warnings) > 50:
        print(f"WARNING: ... {len(report.warnings) - 50} more warnings suppressed")
    for error in report.errors[:50]:
        print(f"ERROR: {error}")
    if len(report.errors) > 50:
        print(f"ERROR: ... {len(report.errors) - 50} more errors suppressed")
    if report.ok:
        print("dataset check: OK" + (" (with warnings)" if report.warnings else ""))
    else:
        print(f"dataset check: FAILED ({len(report.errors)} error(s))")


# ---------------------------------------------------------------------------
# Dataset split helper
# ---------------------------------------------------------------------------
def split_dataset(
    source: str | Path,
    out: str | Path,
    val_ratio: float = 0.15,
    seed: int = 42,
    overwrite: bool = False,
) -> Path:
    """Split a flat ``SOURCE/images`` + ``SOURCE/labels`` set into train/val.

    Images (and their matching label files, if present) are copied into
    ``OUT/images/{train,val}`` and ``OUT/labels/{train,val}``; a ready-to-use
    ``OUT/dataset.yaml`` with an absolute ``path`` and the fixed class order is
    written.  Deterministic for a given ``seed``.

    Returns:
        Path to the generated dataset YAML.
    """
    source = Path(source).expanduser().resolve()
    out = Path(out).expanduser().resolve()
    src_images = source / "images"
    src_labels = source / "labels"
    if not src_images.is_dir():
        raise FileNotFoundError(f"{src_images} does not exist (expected flat SOURCE/images + SOURCE/labels)")
    if not 0.0 < val_ratio < 1.0:
        raise ValueError(f"--val-ratio must be between 0 and 1, got {val_ratio}")

    images = _list_images(src_images)
    if len(images) < 2:
        raise ValueError(f"need at least 2 images to split, found {len(images)} in {src_images}")
    if out.exists():
        if not overwrite and any(out.iterdir()):
            raise FileExistsError(f"output directory {out} is not empty; pass --overwrite to replace it")
        if overwrite:
            shutil.rmtree(out)

    for split in ("train", "val"):
        (out / "images" / split).mkdir(parents=True, exist_ok=True)
        (out / "labels" / split).mkdir(parents=True, exist_ok=True)

    rng = random.Random(seed)
    ordered = list(images)
    rng.shuffle(ordered)
    val_count = max(1, int(round(len(ordered) * val_ratio)))
    if len(ordered) - val_count < 1:
        val_count = 1
    assignments = {"val": ordered[:val_count], "train": ordered[val_count:]}

    copied = {"train": 0, "val": 0}
    copied_labels = 0
    for split, files in assignments.items():
        for image_path in files:
            rel = image_path.relative_to(src_images)
            dst = out / "images" / split / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(image_path, dst)
            copied[split] += 1
            label_path = _label_path_for_image(image_path)
            if label_path.is_file():
                dst_label = out / "labels" / split / rel.with_suffix(".txt")
                dst_label.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(label_path, dst_label)
                copied_labels += 1

    data_yaml = out / "dataset.yaml"
    payload = {
        "path": str(out),
        "train": "images/train",
        "val": "images/val",
        "nc": NUM_CLASSES,
        "names": {i: name for i, name in enumerate(CLASS_NAMES)},
    }
    data_yaml.write_text(
        "# Generated by training/armor_obb/check_dataset.py --split-source\n"
        + yaml.safe_dump(payload, sort_keys=False, allow_unicode=True),
        encoding="utf-8",
    )
    print(
        f"split {len(images)} images -> train={copied['train']}, val={copied['val']} "
        f"(labels copied: {copied_labels}; seed={seed}, val_ratio={val_ratio})"
    )
    print(f"wrote {data_yaml}")
    return data_yaml


# ---------------------------------------------------------------------------
# Synthetic OBB dataset (smoke tests only -- never real training data)
# ---------------------------------------------------------------------------
def _rotated_corners(cx: float, cy: float, w: float, h: float, theta: float) -> np.ndarray:
    """Corners in the same winding as Ultralytics ``xywhr2xyxyxyxy`` (CCW on screen)."""
    c, s = math.cos(theta), math.sin(theta)
    v1 = np.array([w / 2 * c, w / 2 * s])
    v2 = np.array([-h / 2 * s, h / 2 * c])
    ctr = np.array([cx, cy])
    return np.stack([ctr + v1 + v2, ctr + v1 - v2, ctr - v1 - v2, ctr - v1 + v2])


def _draw_synthetic_image(path: Path, labels: list[tuple[int, np.ndarray]], size: tuple[int, int], rng: random.Random) -> None:
    """Draw a dark, noisy scene with blue/red rotated armor-like plates."""
    width, height = size
    base = rng.randint(14, 34)
    img = Image.new("RGB", (width, height), (base, base, base + rng.randint(0, 8)))
    draw = ImageDraw.Draw(img)
    # Random background clutter (non-armor coloured rectangles) to make the
    # smoke test slightly less trivial; labels remain exact.
    for _ in range(4):
        x0 = rng.randint(0, width - 20)
        y0 = rng.randint(0, height - 20)
        x1 = min(width, x0 + rng.randint(10, 90))
        y1 = min(height, y0 + rng.randint(10, 70))
        shade = rng.randint(35, 90)
        draw.rectangle([x0, y0, x1, y1], fill=(shade, shade, shade))
    for cls_id, corners_px in labels:
        is_blue = cls_id in (0, 1)
        fill = (30, 80, 210) if is_blue else (210, 45, 35)
        draw.polygon([tuple(p) for p in corners_px.tolist()], fill=fill)
        center = corners_px.mean(axis=0)
        edge = corners_px[1] - corners_px[0]
        height_vec = corners_px[3] - corners_px[0]
        for frac in (-0.28, 0.28):
            p1 = center + edge * frac + height_vec * 0.28
            p2 = center + edge * frac - height_vec * 0.28
            draw.line([tuple(p1.tolist()), tuple(p2.tolist())], fill=(245, 245, 240), width=3)
        # Small class-coloured marker near the centre? Keep the shape realistic.
    img.save(path, format="PNG")


def make_synthetic_dataset(
    root: str | Path,
    num_train: int = 8,
    num_val: int = 4,
    seed: int = 123,
    image_size: tuple[int, int] = (640, 480),
    overwrite: bool = True,
) -> Path:
    """Create a tiny synthetic YOLO-OBB dataset for smoke tests.

    The generator draws 1-2 rotated blue/red plates per image with exact 9-column
    OBB labels covering all four classes.  It is intentionally NOT a substitute
    for real data; it only exercises dataloading, augmentation, OBB loss,
    validation and checkpointing end to end.

    Returns:
        Path to the generated ``dataset.yaml``.
    """
    root = Path(root).expanduser().resolve()
    if root.exists() and overwrite:
        shutil.rmtree(root)
    width, height = image_size
    if width < 160 or height < 120:
        raise ValueError("synthetic images should be at least 160x120")
    rng = random.Random(seed)
    for split, count in (("train", num_train), ("val", num_val)):
        (root / "images" / split).mkdir(parents=True, exist_ok=True)
        (root / "labels" / split).mkdir(parents=True, exist_ok=True)
        for i in range(count):
            labels: list[tuple[int, np.ndarray]] = []
            label_lines: list[str] = []
            # Cover all 4 classes across the split; 1-2 objects per image.
            n_obj = 2 if (i % 2 == 0) else 1
            for k in range(n_obj):
                cls_id = (i + k) % NUM_CLASSES
                if cls_id in (0, 2):  # small armor
                    box_w = rng.uniform(70.0, 115.0)
                    box_h = box_w * rng.uniform(0.34, 0.46)
                else:  # big armor
                    box_w = rng.uniform(135.0, 200.0)
                    box_h = box_w * rng.uniform(0.34, 0.46)
                theta = rng.uniform(-math.pi / 4, math.pi / 4)
                # Keep the rotated box fully inside the image.
                margin_x = abs(box_w / 2 * math.cos(theta)) + abs(box_h / 2 * math.sin(theta)) + 4
                margin_y = abs(box_w / 2 * math.sin(theta)) + abs(box_h / 2 * math.cos(theta)) + 4
                cx = rng.uniform(margin_x, width - margin_x)
                cy = rng.uniform(margin_y, height - margin_y)
                corners = _rotated_corners(cx, cy, box_w, box_h, theta)
                labels.append((cls_id, corners))
                norm = corners / np.array([width, height], dtype=np.float64)
                label_lines.append(f"{cls_id} " + " ".join(f"{v:.6f}" for v in norm.reshape(-1)))
            img_path = root / "images" / split / f"synth_{split}_{i:03d}.png"
            lbl_path = root / "labels" / split / f"synth_{split}_{i:03d}.txt"
            _draw_synthetic_image(img_path, labels, image_size, rng)
            lbl_path.write_text("\n".join(label_lines) + "\n", encoding="utf-8")

    data_yaml = root / "dataset.yaml"
    payload = {
        "path": str(root),
        "train": "images/train",
        "val": "images/val",
        "nc": NUM_CLASSES,
        "names": {i: name for i, name in enumerate(CLASS_NAMES)},
    }
    data_yaml.write_text(
        "# Synthetic smoke-test dataset generated by training/armor_obb/check_dataset.py\n"
        "# NOT real training data.\n"
        + yaml.safe_dump(payload, sort_keys=False, allow_unicode=True),
        encoding="utf-8",
    )
    return data_yaml


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Validate / split / synthesize a YOLO-OBB armor dataset (fixed class order).",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--data", type=Path, help="dataset YAML to validate")
    parser.add_argument("--split-source", type=Path, help="flat source dir with images/ and labels/ to split into train/val")
    parser.add_argument("--split-out", type=Path, help="output dir for --split-source (writes dataset.yaml there)")
    parser.add_argument("--val-ratio", type=float, default=0.15, help="fraction of images assigned to val when splitting")
    parser.add_argument("--overwrite", action="store_true", help="allow writing into a non-empty split/synthetic output dir")
    parser.add_argument("--make-synthetic", type=Path, help="generate a tiny synthetic OBB dataset at this directory")
    parser.add_argument("--num-images", type=int, default=8, help="number of synthetic train images")
    parser.add_argument("--val-images", type=int, default=4, help="number of synthetic val images")
    parser.add_argument("--image-size", default="640x480", help="synthetic image size WxH")
    parser.add_argument("--seed", type=int, default=42, help="seed for --split-source")
    parser.add_argument("--require-labels", action="store_true", help="error on images without a label file (instead of background)")
    parser.add_argument("--min-side-px", type=float, default=2.0, help="warn below this box side (pixels at 960 input)")
    parser.add_argument("--strict", action="store_true", help="treat warnings as errors")
    parser.add_argument("--quiet", action="store_true", help="suppress the per-dataset report")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    did_something = False
    targets: list[Path] = []

    try:
        if args.make_synthetic:
            width, height = (int(x) for x in args.image_size.lower().split("x"))
            data_yaml = make_synthetic_dataset(
                args.make_synthetic,
                num_train=args.num_images,
                num_val=args.val_images,
                seed=args.seed,
                image_size=(width, height),
                overwrite=True,
            )
            print(f"generated synthetic dataset: {data_yaml}")
            targets.append(data_yaml)
            did_something = True

        if args.split_source:
            if not args.split_out:
                parser.error("--split-source requires --split-out")
            data_yaml = split_dataset(
                args.split_source,
                args.split_out,
                val_ratio=args.val_ratio,
                seed=args.seed,
                overwrite=args.overwrite,
            )
            targets.append(data_yaml)
            did_something = True

        if args.data:
            targets.append(args.data)
            did_something = True

        if not did_something:
            parser.error("nothing to do: pass --data, --split-source/--split-out, or --make-synthetic")

        exit_code = 0
        seen: set[Path] = set()
        for target in targets:
            resolved = target.expanduser().resolve()
            if resolved in seen:
                continue
            seen.add(resolved)
            report = validate_dataset(
                resolved,
                min_side_px=args.min_side_px,
                require_labels=args.require_labels,
                strict=args.strict,
                verbose=not args.quiet,
            )
            if not report.ok:
                exit_code = 1
        return exit_code
    except (FileNotFoundError, FileExistsError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
