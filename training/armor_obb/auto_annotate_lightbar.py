#!/usr/bin/env python3
"""Auto-annotate lightbar-rectangle YOLO-OBB labels from existing plate AABBs.

Why this exists
---------------
The 2026-12-30 own capture was manually boxed with 5-column **axis-aligned boxes
around the whole dark plate** (2 classes: blue/red).  That is not the geometry
used by this repository's C++ solver: `Solver` builds its 3D object points from
`lightbar_length` (0.056 m) and `small_armor_width` (0.135 m), and the public
qdu/rmcv OBB labels are likewise around the **lightbar rectangle** (aspect
~2.0), not the full tall dark plate.  For the team's square self-made plates
the full plate is much taller than the 56 mm lightbars, so training on full-plate
boxes would make PnP use a wrong lightbar height.

This tool keeps the user's object selection and colour (blue/red) and fits the
two bright lightbars inside each plate AABB:

  1. HSV colour mask (blue: H 85..135; red/orange: H 0..35 or 150..179).
  2. Connected components; keep elongated bar-like components.
  3. Pick the two largest parallel, separated bars:
       - OBB centre = midpoint of the two bar centres,
       - OBB width  = projected distance between bar centres,
       - OBB height = mean bar length,
       - OBB angle  = mean bar direction.
     If only one bar is visible (edge-on plate), fall back to an estimate using
     the bar direction, bar length and the user's AABB width, centred on the AABB.
  4. Map blue -> blue_small (0), red -> red_small (2); output 9-column OBB.

The output is intended for the "complete-form assessment" small-armor training.
Big classes are not populated.  Auto labels are best for two-bar/front faces;
one-bar/edge-on boxes are approximate and should be spot-checked before final
use.  Always inspect `contact_sheet.jpg` (or open the labels in an OBB viewer).

Source layout: source/{images,labels/images,classes.txt}
Output: out/{images,labels}/{train,val}, dataset.yaml, stats.json, contact_sheet.jpg.

Usage:
    python auto_annotate_lightbar.py \
      --source ~/yc_vision_train/datasets/own_20261230_raw \
      --out    ~/yc_vision_train/datasets/own_20261230_lightbar \
      --val-ratio 0.2 --seed 0
"""

from __future__ import annotations

import argparse
import json
import math
import random
import shutil
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

CLASS_NAMES = ["blue_small", "blue_big", "red_small", "red_big"]
MAPPING = {"blue_armour": 0, "blue_armor": 0, "blue": 0, "red_armour": 2, "red_armor": 2, "red": 2}
MAPPING.update({name: i for i, name in enumerate(CLASS_NAMES)})


class Bar:
    __slots__ = ("area", "center", "length", "thickness", "direction")

    def __init__(self, area: int, center: np.ndarray, length: float, thickness: float, direction: np.ndarray):
        self.area = area
        self.center = center
        self.length = length
        self.thickness = thickness
        self.direction = direction


def color_mask(hsv: np.ndarray, cls: int, vmin: int, smin: int) -> np.ndarray:
    if cls == 0:
        return cv2.inRange(hsv, np.array([85, smin, vmin]), np.array([135, 255, 255]))
    return cv2.bitwise_or(
        cv2.inRange(hsv, np.array([0, smin, vmin]), np.array([35, 255, 255])),
        cv2.inRange(hsv, np.array([150, smin, vmin]), np.array([179, 255, 255])),
    )


def angle_diff_deg(a: np.ndarray, b: np.ndarray) -> float:
    d = abs(math.degrees(math.atan2(a[1], a[0]) - math.atan2(b[1], b[0]))) % 180.0
    return min(d, 180.0 - d)


def fit_lightbar_obb(
    image: np.ndarray,
    aabb: tuple[float, float, float, float],
    cls: int,
    yfrac: float,
    vmin: int,
    smin: int,
    min_area: int,
    min_bar_len: float,
    angle_tol: float,
) -> tuple[np.ndarray | None, str, list[Bar]]:
    """Return (global 4x2 OBB corners, mode, bars)."""
    h, w = image.shape[:2]
    x1, y1, x2, y2 = aabb
    x1, y1 = max(0, int(x1)), max(0, int(y1))
    x2, y2 = min(w, int(x2)), min(h, int(y2))
    if x2 - x1 < 4 or y2 - y1 < 4:
        return None, "tiny_box", []
    ycut = max(y1 + 2, int(y1 + yfrac * (y2 - y1)))
    crop = image[y1:ycut, x1:x2]
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    mask = color_mask(hsv, cls, vmin, smin)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    bars: list[Bar] = []
    for j in range(1, n):
        area = int(stats[j, cv2.CC_STAT_AREA])
        if area < min_area:
            continue
        ys, xs = np.where(labels == j)
        pts = np.column_stack([xs, ys]).astype(np.float32)
        (rc, (rw, rh), ang) = cv2.minAreaRect(pts)
        length, thickness = max(rw, rh), min(rw, rh)
        if length < min_bar_len or thickness > 0.75 * length:
            continue
        bp = cv2.boxPoints((rc, (rw, rh), ang)).astype(np.float32)
        best_len, best_dir = 0.0, None
        for k in range(4):
            e = bp[(k + 1) % 4] - bp[k]
            elen = float(np.linalg.norm(e))
            if elen > best_len:
                best_len, best_dir = elen, e / elen
        if best_dir is None:
            continue
        d = np.asarray(best_dir, dtype=np.float32)
        if d[1] < 0:
            d = -d  # stable "upward" bar direction
        bars.append(Bar(area, np.asarray(rc, dtype=np.float32), length, thickness, d))

    if not bars:
        return None, "no_bars", []
    bars.sort(key=lambda b: -b.area)
    A = bars[0]
    B = None
    for cand in bars[1:]:
        if cand.area <= 0.12 * A.area:
            continue
        if angle_diff_deg(A.direction, cand.direction) > angle_tol:
            continue
        B = cand
        break
    if B is not None:
        wdir = np.array([A.direction[1], -A.direction[0]], dtype=np.float32)
        sep = abs(float(np.dot(B.center - A.center, wdir)))
        if sep < 0.25 * max(A.length, B.length):
            B = None

    off = np.array([x1, y1], dtype=np.float32)
    if B is not None:
        d = A.direction + B.direction
        d = d / max(float(np.linalg.norm(d)), 1e-6)
        wdir = np.array([d[1], -d[0]], dtype=np.float32)
        width = abs(float(np.dot(B.center - A.center, wdir)))
        height = (A.length + B.length) * 0.5
        center = (A.center + B.center) * 0.5 + off
        mode = "two_bars"
    else:
        d = A.direction
        wdir = np.array([d[1], -d[0]], dtype=np.float32)
        corners = np.array([[x1, y1], [x2, y1], [x2, y2], [x1, y2]], dtype=np.float32)
        proj = corners @ wdir
        width = min(float(proj.max() - proj.min()), float(x2 - x1))
        height = A.length
        center = np.array([(x1 + x2) * 0.5, (y1 + y2) * 0.5], dtype=np.float32)
        mode = "one_bar"

    width = max(width, 6.0)
    height = max(height, 6.0)
    box = np.array(
        [
            center - width * 0.5 * wdir - height * 0.5 * d,
            center + width * 0.5 * wdir - height * 0.5 * d,
            center + width * 0.5 * wdir + height * 0.5 * d,
            center - width * 0.5 * wdir + height * 0.5 * d,
        ],
        dtype=np.float32,
    )
    if box[:, 0].min() < 0 or box[:, 0].max() > w or box[:, 1].min() < 0 or box[:, 1].max() > h:
        return box, mode + "_out_of_frame", bars
    return box, mode, bars


def color_group(classes: list[int]) -> str:
    colors = {("blue" if c in (0, 1) else "red") for c in classes}
    if colors == {"blue"}:
        return "blue_only"
    if colors == {"red"}:
        return "red_only"
    if colors == {"blue", "red"}:
        return "both"
    return "none"


def read_classes(path: Path) -> list[str]:
    return [ln.strip() for ln in path.read_text(encoding="utf-8", errors="replace").splitlines() if ln.strip()]


def draw_overlay(image: np.ndarray, aabb: tuple[float, float, float, float], box: np.ndarray | None, cls: int) -> np.ndarray:
    vis = image.copy()
    x1, y1, x2, y2 = [int(v) for v in aabb]
    cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 0), 2)
    if box is not None:
        col = (255, 255, 0) if cls == 0 else (0, 255, 255)
        cv2.polylines(vis, [box.astype(np.int32)], True, col, 3)
    return vis


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--val-ratio", type=float, default=0.2)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--yfrac", type=float, default=0.82, help="use top fraction of each AABB to reject floor reflections")
    ap.add_argument("--vmin", type=int, default=140)
    ap.add_argument("--smin", type=int, default=100)
    ap.add_argument("--min-area", type=int, default=25)
    ap.add_argument("--min-bar-len", type=float, default=12.0)
    ap.add_argument("--angle-tol", type=float, default=22.0)
    ap.add_argument("--no-contact-sheet", action="store_true")
    ap.add_argument("--keep-skipped-images", action="store_true", help="keep images whose original boxes all failed (as negatives); default drops them")
    args = ap.parse_args()

    src = Path(args.source).expanduser().resolve()
    out = Path(args.out).expanduser().resolve()
    if not (src / "images").is_dir() or not (src / "labels" / "images").is_dir():
        raise SystemExit(f"source layout not found: {src}")
    src_classes = read_classes(src / "classes.txt")
    if len(src_classes) != 2:
        raise SystemExit(f"expected 2 classes (blue_armour/red_armour), got {src_classes}")
    cls_map = {}
    for i, name in enumerate(src_classes):
        if name not in MAPPING:
            raise SystemExit(f"unmapped class {name!r}")
        cls_map[i] = MAPPING[name]

    image_files = sorted((src / "images").glob("*.png"))
    records = []
    for img in image_files:
        label_path = src / "labels" / "images" / (img.stem + ".txt")
        raw_lines = []
        if label_path.is_file():
            raw_lines = [ln for ln in label_path.read_text(encoding="utf-8", errors="replace").splitlines() if ln.strip()]
        image = cv2.imread(str(img))
        if image is None:
            raise SystemExit(f"cannot read {img}")
        h, w = image.shape[:2]
        boxes_out = []
        modes = []
        orig_classes = []
        for ln in raw_lines:
            f = ln.split()
            if len(f) != 5:
                raise SystemExit(f"expected 5-column AABB in {label_path}, got {len(f)} columns")
            src_cls = int(f[0])
            if src_cls not in cls_map:
                raise SystemExit(f"class {src_cls} not in source classes")
            new_cls = cls_map[src_cls]
            orig_classes.append(new_cls)
            cx, cy, bw, bh = map(float, f[1:])
            aabb = ((cx - bw / 2) * w, (cy - bh / 2) * h, (cx + bw / 2) * w, (cy + bh / 2) * h)
            box, mode, _ = fit_lightbar_obb(
                image, aabb, new_cls, args.yfrac, args.vmin, args.smin, args.min_area, args.min_bar_len, args.angle_tol
            )
            modes.append(mode)
            if box is not None and not mode.endswith("out_of_frame"):
                boxes_out.append((new_cls, box))
        records.append(
            {
                "stem": img.stem,
                "image": img,
                "h": h,
                "w": w,
                "orig_classes": orig_classes,
                "boxes": boxes_out,
                "modes": modes,
                "aabs": raw_lines,
            }
        )

    # Same stratified split as prepare_own_pilot.py, based on the ORIGINAL
    # colour composition, so train/val stay comparable even if a box is skipped.
    rng = random.Random(args.seed)
    groups: dict[str, list[dict]] = {}
    for rec in records:
        groups.setdefault(color_group(rec["orig_classes"]), []).append(rec)
    train, val = [], []
    for group in sorted(groups):
        items = groups[group]
        rng.shuffle(items)
        if len(items) >= 2:
            n_val = min(max(1, round(len(items) * args.val_ratio)), len(items) - 1)
        else:
            n_val = 0
        val.extend(items[:n_val])
        train.extend(items[n_val:])
    rng.shuffle(train)
    rng.shuffle(val)

    if out.exists():
        shutil.rmtree(out)
    skipped_images = []
    for split_name, items in (("train", train), ("val", val)):
        (out / "images" / split_name).mkdir(parents=True, exist_ok=True)
        (out / "labels" / split_name).mkdir(parents=True, exist_ok=True)
        for rec in items:
            if not rec["boxes"] and rec["orig_classes"] and not args.keep_skipped_images:
                skipped_images.append(rec["stem"])
                continue
            shutil.copy2(rec["image"], out / "images" / split_name / rec["image"].name)
            lines = []
            for c, box in rec["boxes"]:
                pts = box.copy()
                pts[:, 0] /= rec["w"]
                pts[:, 1] /= rec["h"]
                lines.append(f"{c} " + " ".join(f"{v:.6f}" for v in pts.reshape(-1)))
            (out / "labels" / split_name / (rec["stem"] + ".txt")).write_text(
                "\n".join(lines) + ("\n" if lines else ""), encoding="utf-8"
            )

    yaml_text = (
        f"path: {out}\n"
        "train: images/train\n"
        "val: images/val\n\n"
        "nc: 4\n"
        "names:\n"
        "  0: blue_small\n"
        "  1: blue_big\n"
        "  2: red_small\n"
        "  3: red_big\n"
    )
    (out / "dataset.yaml").write_text(yaml_text, encoding="utf-8")

    all_modes = Counter(m for rec in records for m in rec["modes"])
    all_boxes = [b for rec in records for b in rec["boxes"]]
    cls_counts = Counter(CLASS_NAMES[c] for c, _ in all_boxes)

    def split_stats(items):
        kept = [r for r in items if r["stem"] not in skipped_images]
        return {
            "images": len(kept),
            "boxes": sum(len(r["boxes"]) for r in kept),
            "background_images": sum(1 for r in kept if not r["boxes"]),
            "class_boxes": dict(Counter(CLASS_NAMES[c] for r in kept for c, _ in r["boxes"])),
        }

    stats = {
        "source": str(src),
        "out": str(out),
        "class_map": {src_classes[i]: CLASS_NAMES[c] for i, c in cls_map.items()},
        "annotation_geometry": "lightbar rectangle (two lightbar centerline endpoints), not full dark plate",
        "modes": dict(all_modes),
        "total_input_boxes": sum(len(r["orig_classes"]) for r in records),
        "total_output_boxes": len(all_boxes),
        "total_class_boxes": dict(cls_counts),
        "skipped_images_all_boxes_failed": skipped_images,
        "train": split_stats(train),
        "val": split_stats(val),
        "notes": [
            "PILOT/assessment annotation; manual spot-check recommended, especially one_bar/edge-on.",
            "Only small classes are populated; big classes are absent (assessment has no big targets).",
            "Val is same-session stratified random; metrics are optimistic, not independent-session acceptance.",
            "Images are 16 ms/12 dB; deployment config currently 5 ms/10 dB.",
            "Target is the 128 mm self-made plates; solver small_armor_width=0.135 (consider 0.128 for this target).",
        ],
    }
    (out / "stats.json").write_text(json.dumps(stats, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    # Contact sheet for review.
    if not args.no_contact_sheet:
        chosen = [records[i] for i in np.linspace(0, len(records) - 1, 16).astype(int)]
        tiles = []
        for rec in chosen:
            image = cv2.imread(str(rec["image"]))
            h, w = image.shape[:2]
            for raw in rec["aabs"]:
                f = raw.split()
                cx, cy, bw, bh = map(float, f[1:])
                col = (0, 255, 0) if int(f[0]) == 0 else (0, 0, 255)
                cv2.rectangle(image, (int((cx - bw / 2) * w), int((cy - bh / 2) * h)),
                              (int((cx + bw / 2) * w), int((cy + bh / 2) * h)), col, 2)
            for cls, box in rec["boxes"]:
                col = (255, 255, 0) if cls == 0 else (0, 255, 255)
                cv2.polylines(image, [box.astype(np.int32)], True, col, 3)
            image = cv2.resize(image, (720, 540), interpolation=cv2.INTER_AREA)
            cv2.putText(image, rec["stem"], (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
            tiles.append(image)
        while len(tiles) < 16:
            tiles.append(np.zeros((540, 720, 3), dtype=np.uint8))
        rows = [np.hstack(tiles[i : i + 4]) for i in range(0, 16, 4)]
        cv2.imwrite(str(out / "contact_sheet.jpg"), np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 88])

    info = f"""# Auto lightbar OBB annotation — 2026-12-30 own capture

- Source: `{src}`
- Output: `{out}`
- Geometry: **lightbar rectangle** (two lightbar centre-line endpoints), matching
  `Solver` (`lightbar_length=0.056`, `small_armor_width=0.135`) and the public
  qdu/rmcv OBB labels.  It is **not** the full dark plate rectangle.
- Mapping: {json.dumps(stats['class_map'], ensure_ascii=False)}
- Input boxes: {stats['total_input_boxes']}; output boxes: {stats['total_output_boxes']}; modes: {stats['modes']}
- Train: {stats['train']['images']} images / {stats['train']['boxes']} boxes;
  val: {stats['val']['images']} images / {stats['val']['boxes']} boxes.
- Skipped images (all boxes failed): {len(skipped_images)}
- **Big classes absent; only blue_small/red_small.**
- **Auto labels: two_bars is the reliable case; one_bar/edge-on is an estimate. Review `contact_sheet.jpg`.**
- **Val is same-session; metrics optimistic.**
- Exposure: 16 ms/12 dB (data) vs 5 ms/10 dB (current deployment config).
- 128 mm self-made plates: solver `small_armor_width` should be checked (0.128 vs 0.135).

Review the contact sheet; if one-bar labels look wrong, those boxes can be
dropped or manually corrected.  For final 4-class official data, label all
lightbar rectangles (not the full dark plate) and add real big-armor samples.
"""
    (out / "ANNOTATION_INFO.md").write_text(info, encoding="utf-8")
    print("[lightbar] dataset:", out)
    print("[lightbar] modes:", dict(all_modes))
    print("[lightbar] train:", stats["train"])
    print("[lightbar] val:", stats["val"])
    print("[lightbar] skipped images:", len(skipped_images))


if __name__ == "__main__":
    main()
