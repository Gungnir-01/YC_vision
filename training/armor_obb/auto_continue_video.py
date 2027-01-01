#!/usr/bin/env python3
"""Auto-continue training from a continuous video (sampling + v2 pseudo-labels).

Workflow:
  1. Read one or more 1440x1080 videos recorded with the same camera config.
  2. Sample frames (default 5 fps), reject dark/bright/blurred/duplicate frames.
  3. Predict lightbar YOLO-OBB boxes with the current own-data checkpoint
     (default: v2 lightbar model), keep confident small-armor detections, map
     blue/red -> blue_small/red_small, write 9-column labels.
  4. Merge with the existing lightbar dataset (default: own_20261230_lightbar);
     the last --val-fraction of each new video goes to val as a new-session
     hold-out (same-session at video level, not manual GT).
  5. Write a combined dataset YAML, stats, per-video detection rates and a
     contact sheet for review.

This is **pseudo-labelling**: labels come from the current model, not manual
annotation.  Use it only while the target/lighting is close to the training
domain; review the contact sheet and detection rate first.  A low detection rate
or many false positives means: do not train on it yet; record with better light /
exposure or add manual corrections.  For final acceptance, keep an independent
manually checked session; the pseudo-label val metrics here are optimistic.

Typical use (on the training PC/WSL, after the video is copied there)::

    PY=~/yc_vision_train/venv/bin/python
    $PY training/armor_obb/auto_continue_video.py \
      --base-dataset ~/yc_vision_train/datasets/own_20261230_lightbar \
      --video ~/yc_vision_train/datasets/videos/20261231_a.avi \
      --out ~/yc_vision_train/datasets/own_20261231_lightbar \
      --model ~/yc_vision_train/runs/own_lightbar/lightbar_960_e40b/weights/best.pt

Then train v3 from the v2 checkpoint (new run, not --resume)::

    $PY training/armor_obb/train.py --data .../own_20261231_lightbar/dataset.yaml \
      --init-weights .../lightbar_960_e40b/weights/best.pt \
      --epochs 40 --imgsz 960 --batch 8 --device 0 --workers 4 \
      --project ~/yc_vision_train/runs/own_lightbar --name lightbar_v3_960_e40 \
      --seed 0 --patience 15 --close-mosaic 10 --cache ram
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import sys
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
os.environ.setdefault("YOLO_OFFLINE", "1")

from ultralytics_compat import configure_ultralytics_runtime  # noqa: E402

configure_ultralytics_runtime(verbose=False)
from mnv3_backbone import CLASS_NAMES, register_mnv3_modules  # noqa: E402

register_mnv3_modules()
from ultralytics import YOLO  # noqa: E402

# Fixed class order: 0 blue_small, 1 blue_big, 2 red_small, 3 red_big.
# The complete-form assessment has only small plates; map by colour and force the
# small class even if the untrained big head fires.
BLUE_IDS = {0, 1}
RED_IDS = {2, 3}


def blur_var(gray: np.ndarray) -> float:
    return float(cv2.Laplacian(gray, cv2.CV_64F).var())


def frame_diff(a_small: np.ndarray, b_small: np.ndarray) -> float:
    return float(np.mean(np.abs(a_small.astype(np.float32) - b_small.astype(np.float32))))


def draw_boxes(image: np.ndarray, boxes: list[tuple[int, np.ndarray, float]]) -> np.ndarray:
    vis = image.copy()
    for cls, pts, conf in boxes:
        color = (255, 255, 0) if cls == 0 else (0, 255, 255)
        cv2.polylines(vis, [pts.astype(np.int32)], True, color, 3)
        c = pts.mean(axis=0)
        cv2.putText(vis, f"{CLASS_NAMES[cls]} {conf:.2f}", (int(c[0]), int(c[1])),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
    return vis


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--base-dataset", required=True, help="existing YOLO-OBB dataset (own_20261230_lightbar)")
    ap.add_argument("--video", action="append", required=True, help="video file (repeatable)")
    ap.add_argument("--out", required=True, help="combined output dataset")
    ap.add_argument("--model", required=True, help="current .pt checkpoint for pseudo-labels")
    ap.add_argument("--sample-fps", type=float, default=5.0)
    ap.add_argument("--conf", type=float, default=0.55)
    ap.add_argument("--iou", type=float, default=0.45)
    ap.add_argument("--imgsz", type=int, default=960)
    ap.add_argument("--device", default="0")
    ap.add_argument("--val-fraction", type=float, default=0.2, help="tail fraction of each new video reserved for val")
    ap.add_argument("--min-brightness", type=float, default=12.0)
    ap.add_argument("--max-brightness", type=float, default=230.0)
    ap.add_argument("--min-blur", type=float, default=4.0, help="Laplacian variance; 12/30 training images had min 9.5, but dark clips can be lower")
    ap.add_argument("--min-diff", type=float, default=1.0, help="mean abs diff on 64x48 gray; skip near-duplicates")
    ap.add_argument("--max-frames-per-video", type=int, default=300)
    ap.add_argument("--no-contact-sheet", action="store_true")
    ap.add_argument("--keep-base-val", action=argparse.BooleanOptionalAction, default=True)
    args = ap.parse_args()

    base = Path(args.base_dataset).expanduser().resolve()
    out = Path(args.out).expanduser().resolve()
    if not (base / "images" / "train").is_dir() or not (base / "labels" / "train").is_dir():
        raise SystemExit(f"base dataset layout not found: {base}")
    if out.exists():
        shutil.rmtree(out)
    for split in ("train", "val"):
        (out / "images" / split).mkdir(parents=True, exist_ok=True)
        (out / "labels" / split).mkdir(parents=True, exist_ok=True)

    # Copy old data first.
    base_counts = Counter()
    for split in ("train", "val"):
        for p in sorted((base / "images" / split).glob("*")):
            if p.is_file():
                shutil.copy2(p, out / "images" / split / p.name)
                l = base / "labels" / split / (p.stem + ".txt")
                if l.is_file():
                    shutil.copy2(l, out / "labels" / split / l.name)
                base_counts[split] += 1

    print(f"[auto] loading model: {args.model}", flush=True)
    model = YOLO(str(Path(args.model).expanduser().resolve()))

    new_records = []
    review_tiles = []
    stats_videos = []
    for video in args.video:
        vp = Path(video).expanduser().resolve()
        if not vp.is_file():
            raise SystemExit(f"video not found: {vp}")
        cap = cv2.VideoCapture(str(vp))
        if not cap.isOpened():
            raise SystemExit(f"cannot open video: {vp}")
        src_fps = float(cap.get(cv2.CAP_PROP_FPS) or 40.0)
        n_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
        stride = max(1, int(round(src_fps / max(args.sample_fps, 0.1))))
        val_start = int(n_frames * (1.0 - args.val_fraction)) if n_frames > 0 else 0
        print(f"[auto] video {vp.name}: {n_frames} frames @ {src_fps:.1f} fps, stride={stride}, val_from_frame={val_start}", flush=True)

        counts = Counter()
        kept = 0
        prev_small = None
        idx = 0
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            if idx % stride != 0 or idx >= args.max_frames_per_video * stride:
                idx += 1
                continue
            counts["sampled"] += 1
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            mean = float(gray.mean())
            if mean < args.min_brightness or mean > args.max_brightness:
                counts["drop_brightness"] += 1
                idx += 1
                continue
            bv = blur_var(gray)
            if bv < args.min_blur:
                counts["drop_blur"] += 1
                idx += 1
                continue
            small = cv2.resize(gray, (64, 48), interpolation=cv2.INTER_AREA)
            if prev_small is not None and frame_diff(small, prev_small) < args.min_diff:
                counts["drop_duplicate"] += 1
                idx += 1
                continue
            prev_small = small

            res = model.predict(source=frame, imgsz=args.imgsz, conf=args.conf, iou=args.iou,
                                device=args.device, verbose=False, max_det=30)[0]
            boxes = []
            if res.obb is not None and len(res.obb):
                xy = res.obb.xyxyxyxy.cpu().numpy()
                confs = res.obb.conf.cpu().numpy()
                clss = res.obb.cls.cpu().numpy()
                h, w = frame.shape[:2]
                for pts, conf, c in zip(xy, confs, clss):
                    ci = int(c)
                    # only small classes are trained; map colour -> small class
                    if ci in BLUE_IDS:
                        cls = 0
                    elif ci in RED_IDS:
                        cls = 2
                    else:
                        continue
                    p = np.asarray(pts, dtype=np.float32).copy()
                    p[:, 0] = np.clip(p[:, 0], 0, w - 1)
                    p[:, 1] = np.clip(p[:, 1], 0, h - 1)
                    boxes.append((cls, p, float(conf)))
            if not boxes:
                counts["drop_no_detection"] += 1
                idx += 1
                continue

            split = "val" if (n_frames > 0 and idx >= val_start) else "train"
            stem = f"{vp.stem}_{idx:06d}"
            image_path = out / "images" / split / f"{stem}.png"
            label_path = out / "labels" / split / f"{stem}.txt"
            cv2.imwrite(str(image_path), frame)
            h, w = frame.shape[:2]
            lines = []
            for cls, pts, conf in boxes:
                p = pts.copy()
                p[:, 0] /= w
                p[:, 1] /= h
                lines.append(f"{cls} " + " ".join(f"{v:.6f}" for v in p.reshape(-1)))
            label_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
            counts[f"kept_{split}"] += 1
            counts["boxes"] += len(boxes)
            counts["mean_conf_sum"] += sum(b[2] for b in boxes)
            new_records.append(
                {"video": vp.name, "frame": idx, "split": split, "stem": stem,
                 "boxes": [(c, pts.copy(), conf) for c, pts, conf in boxes]}
            )
            kept += 1
            if len(review_tiles) < 16 and (kept % max(1, int(round(5 * args.sample_fps))) == 0 or kept <= 3):
                review_tiles.append((vp.name, idx, draw_boxes(frame, boxes).copy(), split))
            idx += 1
        cap.release()
        n_kept = counts["kept_train"] + counts["kept_val"]
        det_rate = n_kept / max(1, counts["sampled"])
        if counts["boxes"]:
            counts["mean_conf"] = round(counts["mean_conf_sum"] / counts["boxes"], 3)
        counts.pop("mean_conf_sum", None)
        summary = {"video": vp.name, "frames": n_frames, "src_fps": src_fps, "stride": stride,
                   "val_from_frame": val_start, "counts": dict(counts), "detection_rate": round(det_rate, 3)}
        stats_videos.append(summary)
        print(f"[auto] {vp.name}: {summary}", flush=True)

    if not new_records:
        raise SystemExit("no frames were labelled; check video brightness/detection/conf. Dataset not written (base copy only).")

    # Copy new frames are already written; remove any previously generated review
    # Contact sheet from up to 16 labels.
    if not args.no_contact_sheet and review_tiles:
        tiles = []
        for name, idx, vis, split in review_tiles[:16]:
            vis = cv2.resize(vis, (720, 540), interpolation=cv2.INTER_AREA)
            cv2.putText(vis, f"{name} f{idx} [{split}]", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            tiles.append(vis)
        while len(tiles) < 16:
            tiles.append(np.zeros((540, 720, 3), dtype=np.uint8))
        rows = [np.hstack(tiles[i:i + 4]) for i in range(0, 16, 4)]
        cv2.imwrite(str(out / "contact_sheet.jpg"), np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 88])

    # Combined dataset metadata.
    split_counts = {}
    for split in ("train", "val"):
        imgs = sorted((out / "images" / split).glob("*.png"))
        nboxes = 0
        cls_counts = Counter()
        for p in imgs:
            l = out / "labels" / split / (p.stem + ".txt")
            if l.is_file():
                for ln in l.read_text().splitlines():
                    if ln.strip():
                        cls_counts[CLASS_NAMES[int(ln.split()[0])]] += 1
                        nboxes += 1
        split_counts[split] = {"images": len(imgs), "boxes": nboxes, "class_boxes": dict(cls_counts)}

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

    stats = {
        "base_dataset": str(base),
        "base_images": dict(base_counts),
        "videos": stats_videos,
        "new_frames": {"train": sum(1 for r in new_records if r["split"] == "train"),
                       "val": sum(1 for r in new_records if r["split"] == "val"),
                       "boxes": sum(len(r["boxes"]) for r in new_records)},
        "combined": split_counts,
        "pseudo_label_model": str(Path(args.model).expanduser().resolve()),
        "sample_fps": args.sample_fps, "conf": args.conf, "iou": args.iou, "imgsz": args.imgsz,
        "val_fraction": args.val_fraction,
        "notes": [
            "Pseudo-labels from the current model; not manual GT.",
            "New-video val is the tail of each video, same session; metrics optimistic.",
            "Only small classes; big classes absent.",
            "Review contact_sheet.jpg and detection rates before training.",
            "Keep an independent manual/held-out session for final acceptance.",
        ],
    }
    (out / "stats.json").write_text(json.dumps(stats, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    info = f"""# Auto-continue dataset from video — {out.name}

- Base: `{base}` ({base_counts['train']} train / {base_counts['val']} val images)
- New videos: {', '.join(v['video'] for v in stats_videos)}
- New frames kept: {stats['new_frames']['train']} train / {stats['new_frames']['val']} val; pseudo boxes: {stats['new_frames']['boxes']}
- Combined: train {split_counts['train']['images']} imgs / {split_counts['train']['boxes']} boxes; val {split_counts['val']['images']} imgs / {split_counts['val']['boxes']} boxes
- Model for pseudo-labels: `{stats['pseudo_label_model']}` (conf={args.conf}, iou={args.iou}, imgsz={args.imgsz})
- Detection rates: {json.dumps({v['video']: v['detection_rate'] for v in stats_videos}, ensure_ascii=False)}

**Pseudo-label warning:** labels come from the current model. Inspect `contact_sheet.jpg`;
if detections look bad or detection rate is low, do not train on it — improve lighting/exposure
or add manual corrections. The new-video val is the tail of the same clip, not independent GT.
Only small classes are populated (the complete-form assessment has no big-armor tests).
"""
    (out / "AUTO_INFO.md").write_text(info, encoding="utf-8")
    print(f"[auto] wrote {out}")
    print(f"[auto] combined: {json.dumps(split_counts, ensure_ascii=False)}")


if __name__ == "__main__":
    main()
