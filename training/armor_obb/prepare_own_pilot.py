#!/usr/bin/env python3
"""Prepare a PILOT YOLO-OBB dataset from 2-class, 5-column AABB labels.

This is deliberately a **pilot / pipeline-validation** converter for the
2026-12-30 own capture, not the final annotation path:

  * source labels are 2 classes (blue_armour / red_armour) with 5-column
    axis-aligned boxes (class cx cy w h), produced by the team's tool;
  * the target model contract is 4 classes (blue_small / blue_big / red_small /
    red_big) and 9-column rotated YOLO-OBB labels;
  * this script maps blue -> blue_small (0) and red -> red_small (2), and
    converts each AABB to an angle-0 OBB rectangle.  The big classes receive no
    labels and remain untrained.  AABB-derived labels cannot teach board
    orientation/PnP; use this only to validate the pretraining-continuation and
    incremental-data workflow.  For a final model, relabel 4-class rotated OBBs
    (and use real armor boards).

Expected source layout (e.g. C:\\Users\\Jesse\\Desktop\\20261230_lab):

    source/
      classes.txt                     # two lines: blue_armour / red_armour
      images/*.png                    # 1440x1080 upright PNGs (rotate_180 applied)
      labels/images/*.txt             # 5 columns: class cx cy w h

Output:

    out/
      images/train/*.png, images/val/*.png
      labels/train/*.txt, labels/val/*.txt
      dataset.yaml                    # 4-class fixed-order names
      stats.json
      PILOT_INFO.md

The split is stratified by color presence (blue-only / red-only / both / none)
with a fixed seed, because the 117 stills come from a single capture session.
It is **not** a session-independent validation split; metrics are optimistic.
Later rounds should add separate capture sessions and keep them as holdout.

Usage:
    python prepare_own_pilot.py --source /path/to/20261230_lab \
        --out /path/to/own_20261230_pilot --val-ratio 0.2 --seed 0
"""

from __future__ import annotations

import argparse
import json
import random
import shutil
from collections import Counter
from pathlib import Path

# Fixed contract; must match mnv3_backbone.CLASS_NAMES and C++/ONNX manifests.
CLASS_NAMES = ["blue_small", "blue_big", "red_small", "red_big"]
PILOT_CLASS_MAP = {
    "blue_armour": 0,
    "blue_armor": 0,
    "blue": 0,
    "red_armour": 2,
    "red_armor": 2,
    "red": 2,
}
# Also accept already-correct names if a future source is 4-class/OBB-ready.
PILOT_CLASS_MAP.update({name: i for i, name in enumerate(CLASS_NAMES)})


def read_classes(path: Path) -> list[str]:
    lines = [ln.strip() for ln in path.read_text(encoding="utf-8", errors="replace").splitlines()]
    return [ln for ln in lines if ln]


def convert_aabb_to_obb(fields: list[str], src_class_count: int, new_cls: int) -> str:
    if len(fields) != 5:
        raise ValueError(f"expected 5-column AABB label, got {len(fields)} columns: {fields}")
    cls = int(fields[0])
    if cls < 0 or cls >= src_class_count:
        raise ValueError(f"class id {cls} out of range 0..{src_class_count - 1}")
    cx, cy, w, h = (float(v) for v in fields[1:])
    x1, x2 = cx - w / 2.0, cx + w / 2.0
    y1, y2 = cy - h / 2.0, cy + h / 2.0
    # Clamp ordinary rounding/annotation spill to the image; report if large.
    x1, x2 = max(0.0, min(1.0, x1)), max(0.0, min(1.0, x2))
    y1, y2 = max(0.0, min(1.0, y1)), max(0.0, min(1.0, y2))
    if x2 - x1 < 1e-4 or y2 - y1 < 1e-4:
        raise ValueError(f"degenerate box after clamp: {fields}")
    return (
        f"{new_cls} {x1:.6f} {y1:.6f} {x2:.6f} {y1:.6f} "
        f"{x2:.6f} {y2:.6f} {x1:.6f} {y2:.6f}"
    )


def color_group(boxes: list[tuple[int, str]]) -> str:
    colors = {("blue" if c in (0, 1) else "red") for c, _ in boxes}
    if colors == {"blue"}:
        return "blue_only"
    if colors == {"red"}:
        return "red_only"
    if colors == {"blue", "red"}:
        return "both"
    return "none"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", required=True, help="directory containing images/ and labels/images/")
    ap.add_argument("--out", required=True, help="output pilot dataset directory")
    ap.add_argument("--val-ratio", type=float, default=0.2, help="fraction of images held out as val")
    ap.add_argument("--seed", type=int, default=0, help="shuffle seed for the stratified split")
    args = ap.parse_args()

    src = Path(args.source).expanduser().resolve()
    out = Path(args.out).expanduser().resolve()
    if not (src / "images").is_dir() or not (src / "labels" / "images").is_dir():
        raise SystemExit(f"source layout not found under {src} (need images/ and labels/images/)")
    if not (src / "classes.txt").is_file():
        raise SystemExit(f"missing {src / 'classes.txt'}")
    src_classes = read_classes(src / "classes.txt")
    if len(src_classes) != 2:
        raise SystemExit(
            f"this pilot converter expects a 2-class source (blue/red); got {src_classes}. "
            "For 4-class rotated OBB data use the normal dataset path, not this pilot converter."
        )
    if len(src_classes) > len(PILOT_CLASS_MAP):
        raise SystemExit("unexpected source classes")
    cls_map = {}
    for i, name in enumerate(src_classes):
        if name not in PILOT_CLASS_MAP:
            raise SystemExit(f"unmapped source class {name!r}; expected blue_armour/red_armour")
        cls_map[i] = PILOT_CLASS_MAP[name]
    # Source class ids must be 0/1; 0 is blue, 1 is red in the 2026-12-30 export.
    if src_classes != ["blue_armour", "red_armour"]:
        print(f"[pilot] NOTE: non-default class order {src_classes}; using name mapping: {cls_map}")

    image_files = sorted((src / "images").glob("*.png"))
    if not image_files:
        raise SystemExit("no PNG images found")
    records = []
    for img in image_files:
        label_path = src / "labels" / "images" / (img.stem + ".txt")
        raw_lines = []
        if label_path.is_file():
            raw_lines = [ln for ln in label_path.read_text(encoding="utf-8", errors="replace").splitlines() if ln.strip()]
        boxes = []
        for ln in raw_lines:
            fields = ln.split()
            src_cls = int(fields[0])
            new_cls = cls_map[src_cls]
            boxes.append((new_cls, convert_aabb_to_obb(fields, len(src_classes), new_cls)))
        records.append({"stem": img.stem, "image": img, "boxes": boxes, "group": color_group([(c, b) for c, b in boxes])})

    # Stratified split by color presence.  For a group of size 1, keep it in train
    # (the single no-armor negative should not be the only val negative).
    rng = random.Random(args.seed)
    groups: dict[str, list[dict]] = {}
    for rec in records:
        groups.setdefault(rec["group"], []).append(rec)
    train, val = [], []
    for group in sorted(groups):
        items = groups[group]
        rng.shuffle(items)
        if len(items) >= 2:
            n_val = max(1, round(len(items) * args.val_ratio))
            n_val = min(n_val, len(items) - 1)
        else:
            n_val = 0
        val.extend(items[:n_val])
        train.extend(items[n_val:])
    rng.shuffle(train)
    rng.shuffle(val)

    if not train or not val:
        raise SystemExit(f"bad split: train={len(train)} val={len(val)}")
    # Both colors must exist in both splits (otherwise the pilot val is one-color).
    for split_name, items in (("train", train), ("val", val)):
        colors = set()
        for rec in items:
            for c, _ in rec["boxes"]:
                colors.add("blue" if c in (0, 1) else "red")
        if colors != {"blue", "red"}:
            raise SystemExit(f"{split_name} has only colors {sorted(colors)}; adjust --val-ratio/--seed")

    if out.exists():
        shutil.rmtree(out)
    for split_name, items in (("train", train), ("val", val)):
        (out / "images" / split_name).mkdir(parents=True, exist_ok=True)
        (out / "labels" / split_name).mkdir(parents=True, exist_ok=True)
        for rec in items:
            shutil.copy2(rec["image"], out / "images" / split_name / rec["image"].name)
            (out / "labels" / split_name / (rec["stem"] + ".txt")).write_text(
                "\n".join(b for _, b in rec["boxes"]) + ("\n" if rec["boxes"] else ""),
                encoding="utf-8",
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

    def split_stats(items):
        cls = Counter()
        groups_c = Counter()
        for rec in items:
            groups_c[rec["group"]] += 1
            for c, _ in rec["boxes"]:
                cls[CLASS_NAMES[c]] += 1
        return {
            "images": len(items),
            "boxes": sum(len(r["boxes"]) for r in items),
            "class_boxes": dict(cls),
            "color_groups": dict(groups_c),
        }

    stats = {
        "source": str(src),
        "out": str(out),
        "source_classes": src_classes,
        "class_map": {src_classes[i]: CLASS_NAMES[c] for i, c in cls_map.items()},
        "notes": [
            "PILOT ONLY: 2-class AABB labels mapped to blue_small/red_small; big classes have 0 labels.",
            "AABB boxes are converted to angle-0 OBB; cannot teach board rotation/PnP.",
            "One capture session -> random/stratified val is same-session and optimistic.",
            "Images are 16 ms/12 dB; deployment config currently 5 ms/10 dB (domain mismatch).",
            "Target is the 128 mm self-made rotating bench, not official 135/230 mm armor.",
        ],
        "train": split_stats(train),
        "val": split_stats(val),
    }
    (out / "stats.json").write_text(json.dumps(stats, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    info = f"""# PILOT dataset — 2026-12-30 own capture

- Source: `{src}`
- Output: `{out}`
- Source labels: 2 classes (`blue_armour`, `red_armour`), 5-column **axis-aligned** boxes.
- Mapping: {json.dumps(stats['class_map'], ensure_ascii=False)}
- Labels rewritten as 9-column YOLO-OBB, angle 0 (AABB corners).
- Train: {stats['train']['images']} images / {stats['train']['boxes']} boxes; val: {stats['val']['images']} images / {stats['val']['boxes']} boxes.
- **Big classes have 0 labels.**
- **Val is same-session (single capture session); metrics are optimistic.**
- **This is a pipeline pilot only; do not use for final PnP/deployment.**

Why: the target model/C++ contract is 4 classes + rotated OBB; the current
manual labels are 2 classes + AABB.  The pilot exists to validate continuing
from the public pretrain checkpoint and the incremental-data workflow.  A final
model needs 4-class rotated OBB labels and real armor boards (not the 128 mm
self-made bench alone), plus deployment-matched exposure/lighting.
"""
    (out / "PILOT_INFO.md").write_text(info, encoding="utf-8")

    print("[pilot] dataset:", out)
    print("[pilot] mapping:", stats["class_map"])
    for split_name in ("train", "val"):
        s = stats[split_name]
        print(f"[pilot] {split_name}: {s['images']} images, {s['boxes']} boxes, classes={s['class_boxes']}, groups={s['color_groups']}")


if __name__ == "__main__":
    main()
