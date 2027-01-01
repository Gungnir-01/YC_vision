# `training/armor_obb` — MobileNetV3-Small + YOLOv8-OBB armor detector

Training kit for the second RoboMaster sentry detector backend: a **torchvision
MobileNetV3-Small feature extractor** feeding the **standard YOLOv8-OBB neck and
head** (`nc=4`), trained off-NUC (on a GPU machine) and deployed on the NUC via
OpenVINO.

This directory is self-contained; no repository files outside
`training/armor_obb/` are modified or required.  A full CPU smoke test is
provided and was run (see [Validation status](#validation-status)).

```
training/armor_obb/
├── mnv3_backbone.py        # custom backbone, ImageNet weight loading, Ultralytics/pickle registration
├── yolov8-obb-mnv3s.yaml   # model definition: MNV3S backbone + standard YOLOv8-OBB n neck/head (nc=4)
├── dataset.example.yaml    # dataset YAML example (fixed class order)
├── train.py                # training entry point (custom trainer; injects ImageNet weights)
├── validate.py             # OBB validation on a .pt checkpoint (or YAML for structural runs)
├── export_onnx.py          # fixed-shape ONNX export + manifest + optional OpenVINO + latency benchmark
├── check_dataset.py        # OBB dataset validator + train/val split helper + synthetic smoke dataset
├── prepare_rmcv_armor.py   # optional: convert the public rmcv/armor WebDataset to this kit's 4-class OBB format
├── auto_annotate_lightbar.py # fit lightbar OBBs inside existing full-plate AABBs (2026-12-30 own data)
├── auto_continue_video.py  # sample video -> v2 pseudo-labels -> merge old data (2026-12-31)
├── PRETRAIN_RMCV.md        # public rmcv/armor pretraining record (sources, mapping, split, results)
├── smoke_test.py           # end-to-end CPU smoke test (writes everything under /tmp)
├── ultralytics_compat.py   # offline default + serial data-scan fallback for restricted sandboxes
├── requirements.txt
├── .gitignore
└── README.md
```

> **NUC deployment note (repository integration):** The C++ OpenVINO backend is already integrated in this repo. On the i7-1260P NUC, C++ `detect()` measured **~57 ms at 960×960 / 4 threads** and **~38 ms at 768×768 / 4 threads** (p95 ≈ 40 ms, ~25 fps) with a structural model. The checked-in deployment profile `configs/sentry_hik_yolo.yaml` therefore uses **768×768 + 4 threads** and expects the IR at `models/armor_obb_mnv3s_768/armor_obb.xml`. Train with the defaults below (960) and export with `--imgsz 768`, or train with `--imgsz 768` directly; the classes/input size of the exported IR and C++ config must match. The 960 numbers in this README are the kit's default verification and remain valid. See `docs/YOLO插件训练与部署.md`.


---

## 1. Fixed contract (read this before writing the C++ decoder)

| Item | Value |
|---|---|
| Class order (`nc=4`) | `0 blue_small`, `1 blue_big`, `2 red_small`, `3 red_big` |
| Input | `images`, `float32`, NCHW, `[1, 3, 960, 960]` |
| Input colors / range | **RGB, 0.0–1.0** (uint8 / 255) |
| Letterbox | preserve aspect ratio to 960×960, center, pad value **114**, bilinear, stride 32, upscale allowed |
| ImageNet mean/std | **Baked inside the model** (buffers in `MNV3SBackbone`). Do **not** apply mean/std in C++/OpenVINO preprocessing. |
| Output | single `output0`, `float32`, `[1, 9, 18900]` = `[batch, 4 + nc + 1, anchors]` |
| Box | channels 0–3 = decoded OBB `cx, cy, w, h` in **pixels of the 960×960 letterboxed input** |
| Class scores | channels 4–7 = **sigmoid already applied**, range `[0, 1]`; order as above; **no objectness channel** |
| Angle | channel 8, **radians**, canonical range `[-π/4, 3π/4)` = `[-0.785398, 2.356194)` |
| NMS | **not embedded** (no NMS, no top-k, `end2end=false`); do rotated NMS in C++ |
| Anchors at 960 | `18900 = 120² + 60² + 30²` for strides 8 / 16 / 32 (`14400 + 3600 + 900`) |
| Anchor order | stride-8 grid (120×120, row-major) then stride-16 (60×60) then stride-32 (30×30) |
| Opset / batch | ONNX opset **12**, fixed batch **1**, dynamic=False, FP32 |

This matches the layout from the earlier stock `yolov8n-obb` probe
(`[1, 85, 8400]` at 640 = `4 + 80 + 1` channels, `80²+40²+20² = 8400` anchors):
**xywh pixels, class scores already sigmoid, one angle channel last, raw output**.
For our `nc=4` model at 960 the same contract is `[1, 9, 18900]`.

### 1.1 Angle / corner convention

The angle `θ` is the rotation of the box **width** axis from image `+x`;
because image `y` points down, **positive `θ` is clockwise on screen** (OpenCV
`RotatedRect` convention).  Corners:

```
c0 = (+w/2, +h/2)   c1 = (+w/2, -h/2)   c2 = (-w/2, -h/2)   c3 = (-w/2, +h/2)   # local coords
corner_i = (cx, cy) + (w/2)*(cos θ, sin θ) + (h/2)*(-sin θ, cos θ)   # with the local sign pair
```

Equivalently, in C++:

```cpp
cv::RotatedRect rr(cv::Point2f(cx, cy), cv::Size2f(w, h), theta * 180.0f / CV_PI);
cv::Point2f pts[4]; rr.points(pts);
```

This equivalence was verified numerically against `cv::boxPoints` for
`θ ∈ [-80°, 80°]` and against Ultralytics `xywhr2xyxyxyxy` /
`xyxyxyxy2xywhr`.  During **training**, labels are canonicalised by
`cv2.minAreaRect`: `w` is the longer side and `θ ∈ [-π/4, 3π/4)`.  At
**inference** the decoded `w`/`h` are not re-canonicalised, so `w` may be
shorter than `h`; the corner formula above is still exact.

### 1.2 Preprocessing and mapping back to the original image

Ultralytics' predictor contract (what the model was trained and exported with):

1. Decode frame as BGR uint8; convert to **RGB**.
2. Letterbox to 960×960: `gain = min(960/w0, 960/h0)` (upscale allowed, as in
   Ultralytics `LetterBox(scaleup=True)`), bilinear resize, center, pad 114.
3. `/255.0`, HWC → CHW `float32`, batch 1.
4. Do **not** subtract ImageNet mean / divide by std — done inside the graph
   (first ops are `Sub` then `Div` with constants).

Mapping a decoded box back to original pixels (letterboxed input → original):

```
pad_x = (960 - w0 * gain) / 2
pad_y = (960 - h0 * gain) / 2
x_orig = (cx - pad_x) / gain
y_orig = (cy - pad_y) / gain
w_orig = w / gain
h_orig = h / gain
theta unchanged
```

Postprocess recipe: threshold class scores (e.g. 0.25), take best class per
anchor, remove low-score anchors, convert `(cx, cy, w, h, θ)` to corners /
`cv::RotatedRect`, run rotated NMS (e.g. rotated IoU or probiou, ~0.7), keep
top-k.  There is no objectness score; the confidence is the class sigmoid.

> Note: training uses Ultralytics' default augmentation and letterbox with pad
> 114.  If the C++ preprocessing differs (resize interpolation, padding, BGR
> instead of RGB, mean/std), accuracy will degrade unpredictably.

---

## 2. Model architecture

```
MNV3SBackbone (layer 0)  ->  [P3/8, P4/16, P5/32]
  torchvision MobileNetV3-Small features (ImageNet weights optional):
    P3: features.3   (stride 8,  24 ch)  --1x1 Conv-BN-SiLU--> 64 ch
    P4: features.8   (stride 16, 48 ch)  --1x1 Conv-BN-SiLU--> 128 ch
    P5: features.12  (stride 32, 576 ch) --1x1 Conv-BN-SiLU--> 256 ch
Index layers (1,2,3) split the list into single tensors
Standard YOLOv8-OBB "n" FPN+PAN neck (C2f, depth 0.33, width 0.25)
OBB head: nc=4, ne=1 angle, reg_max=16, DFL, one-to-many only (no end2end)
```

* **Not** the generic YOLOv8n backbone: the backbone is entirely torchvision
  MobileNetV3-Small; only the standard neck/head is reused.
* P3/P4 use the **last block of each stage** (`features.3`, `features.8`) rather
  than the first block (`features.2`, `features.4`) so they carry more semantic
  capacity; the backbone already runs to `features.12`, so this costs no extra
  backbone compute.  P5 is `features.12` (576 ch), the final 1×1 expansion of
  MobileNetV3-Small.  P3/P4/P5 raw channel counts are asserted by
  `mnv3_backbone.self_test()`.
* `MNV3SBackbone` applies ImageNet normalisation internally as registered
  buffers, so the external contract stays RGB 0–1.
* `yolov8-obb-mnv3s.yaml` writes `depth_multiple: 0.33`, `width_multiple: 0.25`
  (equivalent to the standard YOLOv8-OBB n scale) instead of a `scales:` block.
  The projection outputs are fixed at 64/128/256, which is exactly what the
  YOLOv8-OBB n neck expects; **do not raise the neck width** without changing
  the adapters.
* Current size: **2,893,679 parameters** (backbone 1,083,040), **14.33 GFLOPs**
  at 960 (THOP, recorded in the manifest; Ultralytics' fused summary prints 14.2); ONNX FP32 ≈ 11.8 MB.
* Checkpoint pickle portability: `MNV3SBackbone.__module__` is rewritten to the
  stable path `ultralytics.nn.modules.mnv3_backbone` and registered with
  Ultralytics/pickle.  See [Checkpoint loading](#6-checkpoint-loading--registration-gotcha).

---

## 3. Training-machine prerequisites (NVIDIA GPU / CUDA)

The kit's CPU validation is described in [Validation status](#validation-status).
The GPU/CUDA/AMP path was subsequently verified on an external training laptop
(RTX 4060 Laptop 8GB, Windows/WSL2 Ubuntu 24.04, torch 2.5.1+cu121,
torchvision 0.20.1+cu121) with a synthetic OBB dataset; see
[GPU training validation](#gpu-training-validation-external-laptop).

On the GPU training machine:

1. NVIDIA driver installed and visible: `nvidia-smi`.
2. A **CUDA build of PyTorch** matching the driver, plus torchvision.  For
   example (adjust the CUDA index to the driver):
   ```bash
   pip install torch torchvision --index-url https://download.pytorch.org/whl/cu121
   ```
3. Install the remaining requirements:
   ```bash
   pip install -r training/armor_obb/requirements.txt
   ```
   (`torch`/`torchvision` lines are satisfied by the CUDA build if versions
   match; `opencv-python` may be replaced by `opencv-python-headless` on a
   server.)
4. Verify:
   ```bash
   python -c "import torch, torchvision, ultralytics; print(torch.__version__, torch.cuda.is_available(), torchvision.__version__, ultralytics.__version__)"
   ```
5. Pass `--device 0` (or `--device 0,1` for multi-GPU) and `--workers 8`.
   CPU smoke runs use `--device cpu --workers 0`.

### GPU training validation (external laptop)

Validated 2026-12-27 through the repo's Windows SSH + WSL entry:

- Windows host + WSL2 `Ubuntu-24.04`; GPU passed through from an NVIDIA RTX
  4060 Laptop (8 GB, driver 610.62, CUDA UMD 13.3); Windows/WSLg was using
  ~1.3 GB of VRAM before training.
- `torch 2.5.1+cu121`, `torchvision 0.20.1+cu121`, `ultralytics 8.4.255`,
  Python 3.12.3; `torch.cuda.is_available()` is true and AMP checks pass.
- One-epoch OBB-loss run with real OBB labels at **960×960**:
  batch 8 and batch 16 both completed on the GPU. With 32 train images
  (two batches) batch 16 reported PyTorch `GPU_mem ≈ 4.67 GB`; batch 8 was
  smaller. Batch 16 is usable with about 1.3 GB Windows VRAM overhead on this
  8 GB card, but use batch 8 if the desktop uses more VRAM or OOMs.
- The synthetic 1-epoch checkpoint (not a useful detector) was saved and
  re-loaded for validation. This validates the GPU/CUDA/AMP path, not real
  accuracy.
- Keep datasets inside the WSL ext4 filesystem (e.g. `/home/jesse/...`), not
  under `/mnt/c`, for many-small-file training IO.


Versions the kit was tested with (CPU): Python 3.12.3, torch 2.5.1+cpu,
torchvision 0.20.1+cpu, ultralytics 8.4.255, onnx 1.24.0, onnxruntime 1.32.0,
OpenVINO 2026.5.1, onnxslim 0.1.101, numpy 2.5.5.  `requirements.txt` uses
compatible lower/upper bounds; pin exact versions on the training machine if
needed.

The scripts set `YOLO_OFFLINE=1` by default so Ultralytics never silently
pip-installs / downloads; set `YOLO_OFFLINE=0` if you want its online checks.

---

## 4. Dataset

### 4.1 Layout

```
/absolute/path/to/armor_obb_dataset/
  images/train/*.png|jpg|...     # any size; letterboxed to 960 at train time
  images/val/*.png|jpg|...
  labels/train/*.txt             # same stem as image
  labels/val/*.txt
  dataset.yaml                   # copy/adapt dataset.example.yaml
```

`dataset.example.yaml` contains the fixed class order and comments.  **Use an
absolute `path`**; Ultralytics resolves a relative `path` against its global
`datasets_dir`, and `check_dataset.py` rejects ambiguous relative paths.
`train`/`val` are relative to `path` (directories, or `.txt` image lists).

### 4.2 OBB label requirements (YOLO-OBB)

One object per line, exactly **9 columns**:

```
class x1 y1 x2 y2 x3 y3 x4 y4
```

* `class` is `0..3` in the fixed order above.
* `x1..y4` are the 4 corners of the rotated armor rectangle, normalized to
  `[0, 1]` by image width/height, ordered around the rectangle (clockwise or
  counter-clockwise; Ultralytics canonicalises via `cv2.minAreaRect`, `w` =
  longer side, `θ ∈ [-π/4, 3π/4)`).
* **Do not** use 5-column detect labels; they are rejected by
  `check_dataset.py` and misinterpreted by Ultralytics OBB training.
* **Do not** use 8-column polygons without a class.
* Label the **lightbar rectangle** (the two lightbars' centre-line/endpoint
  corners; width ≈ lightbar centre distance, height ≈ lightbar length), **not**
  a single light bar and **not** the full tall dark plate of the self-made
  target.  This repository's C++ `Solver` uses `lightbar_length=0.056 m` and
  `small_armor_width=0.135 m`; public qdu/rmcv labels are also lightbar
  rectangles (aspect ≈ 2:1).  Full-plate boxes on tall self-made plates make PnP
  use the wrong height.  Required side at 960 input: **≥ 2 px** (the OBB loss
  drops targets with `w` or `h < 2 px`); `check_dataset.py` warns below that.
* Images without a label file (or empty label files) are **background /
  negative** samples; allowed.  Pass `--require-labels` to forbid them.
* Class order mismatch is a hard error in `train.py`, `validate.py`,
  `export_onnx.py` and `check_dataset.py`.

### 4.3 Check, split, synthesize

```bash
PY=/home/saobing/yc_vision_deps/venv/bin/python

# validate a dataset (layout, class order, OBB geometry, labels/images, overlap)
$PY training/armor_obb/check_dataset.py --data /data/armor_obb/dataset.yaml

# split a flat collection (SRC/images + SRC/labels) into train/val + dataset.yaml
$PY training/armor_obb/check_dataset.py \
    --split-source /data/armor_raw --split-out /data/armor_obb \
    --val-ratio 0.15 --seed 42

# tiny synthetic OBB dataset for smoke tests (NOT real training data)
$PY training/armor_obb/check_dataset.py --make-synthetic /tmp/yc_obb_smoke/dataset
```

The split helper copies images + matching labels, writes an absolute-path
`dataset.yaml`, and then validates the result.  `--strict` upgrades warnings to
errors; `--min-side-px` controls the tiny-box warning threshold.

### 4.4 Public-data pretraining (optional bootstrap)

Before the team's own captures are ready, the model can be initialised on a
public RoboMaster armour dataset.  This is **pretraining only**; final training
and all deployment acceptance must use the team's own camera/labels.  The
public-data path is documented in [PRETRAIN_RMCV.md](PRETRAIN_RMCV.md), and the
reproducible conversion tool is `prepare_rmcv_armor.py`.

Source dataset: <https://huggingface.co/datasets/rmcv/armor>, obtained via
`hf-mirror.com` on 2026-12-27.  The conversion keeps only objects with a
trustworthy colour + size/class mapping, paints ignore/ambiguous objects grey
(never trains them as background), and splits mixed_armor by sequence.  The
`qdu_gimbal_0507` source is held out as a 2026-domain test set; the
`qdu_gimbal_0509` and `qdu_damo` sources plus the rest of mixed_armor are used
for training, and a sequence-balanced part of mixed_armor is validation.
Exact counts, mapping caveats and licence notes are in PRETRAIN_RMCV.md.

---

## 5. ImageNet weights for MobileNetV3-Small

`MNV3SBackbone` accepts:

| `--backbone-weights` / `weights=` | Meaning |
|---|---|
| `none` (YAML default, CLI default) | random init (offline, structural/smoke runs) |
| `imagenet` (aliases: `IMAGENET1K_V1`, `torchvision`, `default`) | torchvision `MobileNet_V3_Small_Weights.IMAGENET1K_V1`; uses torch hub cache, downloads `mobilenet_v3_small-047dcff4.pth` once if absent |
| `/path/to/mobilenet_v3_small-047dcff4.pth` | load a local torchvision state dict (offline machine) |

The torchvision state dict URL is
`https://download.pytorch.org/models/mobilenet_v3_small-047dcff4.pth`; the torch
hub cache is `~/.cache/torch/hub/checkpoints/`.  For an air-gapped GPU machine,
download that file on a connected machine and pass its path, or place it in the
cache and use `--backbone-weights imagenet`.

`train.py --backbone-weights ...` injects the weights **after** building the
model from the YAML (the YAML keeps `weights: "none"` so structural/offline
runs work without edits).  Only `features.*` weights are copied; the 1×1
adapters, neck and head stay randomly initialised.  `--freeze-backbone` freezes
the MobileNetV3-Small features and keeps their BatchNorm in eval mode while the
adapters/neck/head train.  The local state-dict injection path was exercised in
the smoke test with a torchvision-layout `.pth`; the `imagenet` download itself
was **not** performed (no network here).

---

## 6. Checkpoint loading / registration gotcha

Ultralytics checkpoints pickle the **whole** model object.  Our backbone class
is pickled under the stable pseudo-module path
`ultralytics.nn.modules.mnv3_backbone`, which does not exist on disk.  Before
building a model from the YAML or loading a `.pt`, call
`register_mnv3_modules()` (all scripts here do it at import time):

```python
import sys
sys.path.insert(0, "training/armor_obb")   # or use the script's own dir
from mnv3_backbone import register_mnv3_modules
register_mnv3_modules()

from ultralytics import YOLO
model = YOLO("runs/armor_obb/mnv3s_obb_960/weights/best.pt")
```

`register_mnv3_modules()` sets `__module__`, installs a `sys.modules` alias,
and exposes `MNV3SBackbone` on `ultralytics.nn.modules` / `ultralytics.nn.tasks`
(so `parse_model` can resolve it from the YAML).  It is idempotent.  If you
forget it, loading a checkpoint fails with:

```
ModuleNotFoundError: No module named 'ultralytics.nn.modules.mnv3_backbone'
```

For `torch >= 2.6` / `weights_only=True`, the helper also pre-registers the
torchvision module classes used by the backbone in
`torch.serialization.add_safe_globals`; this safe-load path was **not**
exercised here (torch 2.5.1), and `ULTRALYTICS_SAFE_LOAD` was left off.  Keep
the default checkpoint loading unless you verify safe-load on the GPU machine.

---

## 7. Training

```bash
PY=/home/saobing/yc_vision_deps/venv/bin/python

# GPU machine, ImageNet-initialised MobileNetV3-Small, 960x960
$PY training/armor_obb/train.py \
    --data /data/armor_obb/dataset.yaml \
    --backbone-weights imagenet \
    --epochs 100 --imgsz 960 --batch 16 --device 0 --workers 8 \
    --project runs/armor_obb --name mnv3s_obb_960

# offline with a pre-downloaded torchvision state dict
$PY training/armor_obb/train.py --data ... \
    --backbone-weights /data/weights/mobilenet_v3_small-047dcff4.pth \
    --epochs 100 --device 0 --workers 8

# from scratch / CPU smoke (no ImageNet weights)
$PY training/armor_obb/train.py --data ... --backbone-weights none \
    --epochs 1 --imgsz 960 --batch 2 --device cpu --workers 0

# start a new run from a trained checkpoint (optimizer reset)
$PY training/armor_obb/train.py --data ... --init-weights runs/armor_obb/mnv3s_obb_960/weights/best.pt

# resume an interrupted run (optimizer/EMA restored)
$PY training/armor_obb/train.py --data ... --resume runs/armor_obb/mnv3s_obb_960/weights/last.pt
```

Notes:

* `train.py` uses `OBBTrainer` (real `v8OBBLoss`: box + cls + DFL + angle loss)
  with a small subclass that injects ImageNet weights and validates the
  dataset class order before training.
* Defaults: `--imgsz 960`, `--epochs 100`, `--batch 16`, `--project
  runs/armor_obb`, `--name mnv3s_obb_960`; Ultralytics defaults apply to
  augmentation/optimizer/EMA.  `--imgsz` other than 960 triggers a warning
  (the kit default is 960; the NUC deployment profile uses 768 after benchmarking).
  `--set KEY=VALUE` passes any extra
  Ultralytics trainer override (e.g. `--set freeze=1 --set box=7.5`).
* `--backbone-weights` cannot be combined with `--init-weights`/`--resume`
  (those already contain backbone weights).  `--freeze-backbone` can be
  combined with all three.
* `--init-weights` loads a checkpoint and builds a fresh model (optimizer,
  EMA, epoch reset) with the checkpoint's `yaml` config and class names;
  `--resume` restores optimizer state from `last.pt`.
* 2026-12-30 自采数据演练（117 张、2 类 AABB → 4 类中的 small、从公开预训练
  `--init-weights` 继续训练 40 epochs，best val mAP50 0.920 / mAP50-95 0.530）记录在
  [OWN_PILOT_20261230.md](OWN_PILOT_20261230.md)；这是流程 pilot，不是最终模型。
  2 类 AABB 专用转换脚本为 `prepare_own_pilot.py`；因整板框与 C++/公开灯条几何不一致，
  随后用 `auto_annotate_lightbar.py` 自动生成灯条 OBB 并重训 v2（best mAP50 0.933 /
  mAP50-95 0.633），见 [OWN_LIGHTBAR_20261230.md](OWN_LIGHTBAR_20261230.md)。
* 2026-12-31 亮场 3 ms 30 s 视频自动续训：`auto_continue_video.py` 抽帧/v2 预标注，
  合并后从 v2 训练 v3（best val mAP50 0.967 / mAP50-95 0.673），并记录独立召回限制，
  见 [OWN_BRIGHT_20261231.md](OWN_BRIGHT_20261231.md)。
* 2026-12-31 亮场续训 v4：bright_b 入训、bright_c 整段留出；v3 在 c 独立检出 80.0%，
  v4 在 c 独立检出 97.0%（帧检出率，非 mAP），见
  [OWN_BRIGHT_V4_20261231.md](OWN_BRIGHT_V4_20261231.md)。
* Outputs: `runs/armor_obb/mnv3s_obb_960/weights/{best,last}.pt`,
  `results.csv`, `args.yaml`, etc.  Checkpoints save `model`, `ema`,
  `train_args`, `train_results` and the model YAML (including the custom
  backbone).
* GPU/CUDA/AMP path verified on the external laptop (see section 3); default AMP is on for CUDA in Ultralytics. Real-data accuracy is still untested.

---

## 8. Validation

```bash
$PY training/armor_obb/validate.py \
    --model runs/armor_obb/mnv3s_obb_960/weights/best.pt \
    --data /data/armor_obb/dataset.yaml \
    --imgsz 960 --batch 8 --device 0 --workers 8 \
    --project runs/armor_obb --name val_mnv3s
```

Uses Ultralytics `OBBValidator` (rotated IoU mAP).  It checks the dataset class
order, enforces canonical model names, and loads via the registration path
above.  `--model yolov8-obb-mnv3s.yaml` runs a structural validation with
random weights (metrics meaningless).  For the smoke model, mAP is ~0 as
expected from 1 epoch on 8 synthetic images.

---

## 9. ONNX export + manifest

```bash
# trained checkpoint (960 default): opset 12, batch 1, fixed 960, no NMS
$PY training/armor_obb/export_onnx.py \
    --model runs/armor_obb/mnv3s_obb_960/weights/best.pt \
    --out exports/mnv3s_obb_960.onnx \
    --openvino --benchmark --threads 2

# NUC deployment: export the same trained checkpoint at 768x768 (measured runtime choice)
$PY training/armor_obb/export_onnx.py \
    --model runs/armor_obb/mnv3s_obb_960/weights/best.pt \
    --out exports/armor_obb_768.onnx --imgsz 768 \
    --openvino --benchmark --threads 4

# structural export straight from YAML (random weights, no training needed)
$PY training/armor_obb/export_onnx.py \
    --model training/armor_obb/yolov8-obb-mnv3s.yaml \
    --out /tmp/yc_obb_smoke/mnv3s_obb_960.onnx --openvino --benchmark
```

What it does:

1. Loads model (`.pt` via `register_mnv3_modules()`; or YAML), enforces
   `nc=4`, canonical class names and strides `[8, 16, 32]`.
2. Runs an export-mode PyTorch reference forward at 960 and records the
   `[1, 9, 18900]` tensor.
3. Exports via Ultralytics `Exporter` with `opset=12`, `batch=1`,
   `dynamic=False`, `nms=None`, `imgsz=960`, `simplify=True` (onnxslim;
   use `--no-simplify` if onnxslim is absent).  The output path is exactly
   `--out`.
4. Verifies the ONNX with ONNX Runtime: names/shapes/dtype/opset, no
   `NonMaxSuppression`/`TopK` nodes, metadata (`task=obb`, `head=OBB`,
   `end2end=false`, names), numeric match against PyTorch, class scores in
   `[0,1]`, angle in `[-π/4, 3π/4)`, positive `w/h`.  Fails with non-zero exit
   if a check fails (`--skip-verify` to skip in constrained environments).
5. Optional `--openvino`: converts the ONNX to FP32 OpenVINO IR
   (`<out stem>_openvino.xml` + `.bin`) via `openvino.convert_model`, verifies
   output `[1, 9, 18900]` and compares against ONNX Runtime.
6. Optional `--benchmark`: short CPU latency run (default 20 measured + 3
   warmup iterations, 2 threads, ONNX Runtime and OpenVINO if converted).
7. Writes `manifest.json` (default `<out stem>.manifest.json`; override with
   `--manifest`).

### 9.1 What `manifest.json` means

The manifest is the machine-readable contract for a specific exported artifact
set.  Consumers (deployment scripts, C++ checks, CI) should read it instead of
hard-coding numbers, and should verify the SHA-256 of the ONNX (and OpenVINO
files) before deploying.

Key fields:

* `classes` / `class_order` / `num_classes` — fixed label mapping;
* `input` — name `images`, shape `[1,3,960,960]`, dtype, RGB / 0–1, letterbox
  parameters, note that ImageNet mean/std are inside the graph;
* `output` — name `output0`, shape, per-channel `channels` list, box/angle/class
  semantics, angle range, corner formula, OpenCV `RotatedRect` equivalence,
  anchor count/layout, `nms_embedded: false`, postprocess and map-back hints;
* `architecture` — backbone taps/adapters/neck/head, param count, normalisation
  baked-in note;
* `export` — opset 12, batch 1, dynamic false, simplify, nms false, imgsz,
  precision FP32;
* `files` — path, size and **SHA-256** for the ONNX, the source checkpoint (if
  `.pt`), and OpenVINO XML/BIN when generated (`--no-sha256` skips hashing);
* `verification` — ONNX graph facts, ONNX Runtime input/output names/shapes,
  PyTorch-vs-ONNX max/mean abs diff and tolerance, output statistics (box,
  class score, angle ranges), and the boolean `checks` map;
* `openvino` — IR files, I/O names/shapes, max diff vs ONNX Runtime, precision,
  compile config;
* `benchmarks` — per-backend CPU latency (mean/median/min/max/p90 ms, threads,
  runs, version);
* `versions` — Python/torch/torchvision/ultralytics/onnx/onnxruntime/OpenVINO/
  numpy;
* `source` — model path, kind (`checkpoint` or `yaml`), `random_init` flag and
  checkpoint hash; `created_utc`; `notes`.

The structural YAML export has `source.kind="yaml"` and
`source.random_init=true` — it proves the graph/contract only, not detector
quality.  Re-run the export after training/quantisation and redeploy the new
manifest with the new binaries.

> **OpenVINO precision note (AMD/BF16 hosts):** OpenVINO's CPU default
> `INFERENCE_PRECISION_HINT` can be `bfloat16` on CPUs with AVX512-BF16. On the
> AMD Ryzen 9 7945HX training laptop this made the same 768 IR differ from ONNX
> Runtime by up to 22.76 in raw output; forcing `f32` reduced the difference to
> 5.8e-4. `export_onnx.py` now forces `f32` for OpenVINO verification and
> benchmark and records it in the manifest. The NUC's i7-1260P has only AVX2
> (no BF16) and runs f32; if deploying on a BF16-capable CPU, set f32
> explicitly in the runtime/config for parity with the validated numbers.

---

## 10. OpenVINO conversion and measured latency

`--openvino` produces FP32 IR with input `images` `[1,3,960,960]` and output
`output0` `[1,9,18900]`.  On the NUC you can also convert with `mo`/`ovc` or
`ov.convert_model(onnx)` directly; FP16/INT8 quantisation is left for the
deployment step (not done here).  The OpenVINO compiled config used for the
benchmark is `INFERENCE_NUM_THREADS=2`, `NUM_STREAMS=1`,
`PERFORMANCE_HINT=LATENCY`; ONNX Runtime uses 2 intra-op threads, 1 inter-op,
`ORT_ENABLE_ALL`.

Measured in the dev container (Intel i7-1260P, 12th Gen, CPU only, 2 threads,
960×960, 20 runs after 3 warmup; **not** the NUC):

| Backend | mean | median | min | p90 |
|---|---|---|---|---|
| ONNX Runtime 1.32.0 | **70.2 ms** | 70.1 ms | 69.9 ms | 70.5 ms |
| OpenVINO 2026.5.1 (FP32 IR, 2 threads) | **84.3 ms** | 83.9 ms | 83.2 ms | 85.7 ms |

Max abs diff: ONNX vs PyTorch `6.1e-5` (structural, YAML), `1.2e-4` (trained
checkpoint); OpenVINO vs ONNX Runtime `6.1e-5`.  OpenVINO was slower than ORT
at 2 threads on this laptop CPU (the model is small enough that OpenVINO's
runtime overhead dominates); a 4-thread OpenVINO probe was faster, but only
the recorded 2-thread numbers are in the manifest.  Expect different numbers
on the NUC; benchmark there before choosing thread
counts / FP16 / INT8.  Latency is dominated by the 960×960 input and the
C2f/PAN neck; the MobileNetV3-Small backbone is ~1.08 M parameters.

---

## 11. Validation status (what was actually run)

Everything below ran **on CPU, offline**, no real data, no network, with the
final taps (`features.3 / features.8 / features.12`).  Full log:
`/tmp/yc_obb_smoke/smoke_final.log`; machine-readable summary:
`/tmp/yc_obb_smoke/final/smoke_summary.json`.  `smoke_test.py` completed in
**10.5 s**.

Verified (all passed):

| Check | Result |
|---|---|
| MobileNetV3-Small taps | `features.3 -> 24 ch @ s8`, `features.8 -> 48 ch @ s16`, `features.12 -> 576 ch @ s32`; adapters 64/128/256 |
| Custom OBB model @960, `weights=None` | `OBBModel`, `nc=4`, stride `[8,16,32]`, 2,893,679 params, 14.33 GFLOPs; eval-mode forward `(1, 9, 18900)` in ~0.18 s (first call) |
| Output semantics (random init) | class scores (ch4–7) in `[0.000195, 0.003115]`; angle (ch8) in `[0.63, 0.86]` rad (eval forward) / `[0.84, 0.96]` rad (export reference); `w,h > 0` |
| ImageNet injection path | local torchvision-layout state dict loaded into `features` (weights changed, no download); `imagenet` token resolves to `IMAGENET1K_V1` |
| Real OBB loss path | 1-epoch synthetic training at **960×960**, 8 train / 4 val images, batch 2, CPU: losses finite — train `box_loss=2.849`, `cls_loss=6.842`, `dfl_loss=6.845`, `angle_loss=0.427`; val losses also finite; `best.pt`/`last.pt` written |
| Checkpoint save/load | `best.pt` reloaded via `load_checkpoint` after `register_mnv3_modules()`; names `[blue_small, blue_big, red_small, red_big]`, nc=4; without registration loading fails with the documented `ModuleNotFoundError` |
| Validation pipeline | `validate.py` on the smoke checkpoint: OBB mAP ≈ 0 (expected), 4 val images, 6 instances; runs end to end |
| ONNX export (YAML structural) | `images [1,3,960,960]` → `output0 [1,9,18900]`, opset 12, batch 1, fixed, no NMS/top-k, `end2end=false`; 11.84 MB |
| ONNX export (trained checkpoint) | same contract; 11.88 MB; checkpoint → ONNX path works |
| ORT numeric check | `max|ONNX-PyTorch| = 6.1e-5` (YAML), `1.2e-4` (trained); all contract checks true |
| OpenVINO | FP32 IR converted; input `images [1,3,960,960]` → output `output0 [1,9,18900]`; `max|OV-ORT| = 6.1e-5` |
| Latency @960 CPU, 2 threads | ORT mean **70.2 ms** / median 70.1 ms; OpenVINO mean **84.3 ms** / median 83.9 ms (20 runs after 3 warmup) |
| Dataset tooling | synthetic OBB dataset, checker (class order, 9-col labels, geometry, 5-col rejection), train/val split helper all exercised |

### Public-data pretraining (completed 2026-12-27)

A public bootstrap run was added on the external RTX 4060 Laptop/WSL2 training
machine; the full record (sources, licence, mapping, split, per-class metrics,
export and NUC C++ validation) is in [PRETRAIN_RMCV.md](PRETRAIN_RMCV.md).

* Data: `rmcv/armor` (qdu 2026 sources + mixed 2021–2025), converted by
  `prepare_rmcv_armor.py` to 9,121 four-class OBB images: 6,813 train / 876
  val (mixed sequence holdout) / 1,432 test (`qdu_gimbal_0507`, red_small only).
* Model: MNV3-Small ImageNet-initialised + YOLOv8-OBB, 960×960, batch 16,
  40 epochs (best epoch 38), RTX 4060 8 GB, ~4.67 GB VRAM, 76.8 min.
* Validation at best: mixed val **mAP50 0.972 / mAP50-95 0.799**;
  qdu_gimbal_0507 test **mAP50-95 0.857 @960**, **0.863 @768**; at the
  deployment-like conf 0.35/iou 0.45 on 768 recall **0.972** (red_small only).
* Export at 768: ONNX→OpenVINO FP32, `max|ONNX-PyTorch|=7.9e-4`,
  `max|OV-ORT|=5.8e-4` (f32); NUC C++ real-model smoke p50 35.7 ms / p95
  40.3 ms at 26.5 fps on a 40-frame qdu video, 60 TP / 1 FP / 1 FN.
* This is a **pretraining initialisation**, not a deployment model: no own
  camera, no 2026 large-armour samples, no own-camera holdout, and
  mixed_armor image provenance is research-only. Fine-tune on the team's data.

Not verified here (honest limitations):

* **GPU/CUDA/AMP training** — verified on the external RTX 4060 Laptop/WSL2
  training machine with synthetic data and with the public rmcv/armor
  pretraining run (see PRETRAIN_RMCV.md). It was not run on the CPU-only NUC.
  The ImageNet state dict was downloaded manually and injected as a local
  `.pth`; the `imagenet` token's own download path was not exercised.
* **Own-camera real-data accuracy** — the public-data pretraining is validated
  only on public/held-out sources; there is no own-camera dataset, no 2026
  large-armour test and no deployment accuracy claim yet.
* **torch >= 2.6 `weights_only=True` / `ULTRALYTICS_SAFE_LOAD`** — pre-registered
  in code, not exercised (torch 2.5.1 here).
* **C++ decoder / NMS / OpenVINO NUC integration** — this kit does not include the C++ code, but the repo integration was implemented and validated separately (C++ unit tests + structural-model smoke); see `docs/YOLO插件训练与部署.md`. Real-data accuracy and distance gates remain open.
* **OpenVINO FP16/INT8 quantisation and NUC latency** — not done; only FP32 IR
  and dev-CPU latency measured.

### Smoke artifacts

All smoke artifacts live under **`/tmp/yc_obb_smoke/final/`** (nothing large is
written into the repository):

```
/tmp/yc_obb_smoke/final/
├── mnv3s_obb_960.onnx                 # structural export from YAML (weights=None)
├── mnv3s_obb_960.manifest.json        # contract + hashes + verification + benchmarks
├── mnv3s_obb_960_openvino.xml/.bin    # FP32 OpenVINO IR
├── mnv3s_obb_960_trained.onnx         # export from the 1-epoch trained checkpoint
├── mnv3s_obb_960_trained.manifest.json
├── train_runs/smoke/weights/best.pt   # 1-epoch synthetic-trained checkpoint
├── train_runs/smoke/weights/last.pt
├── train_runs/smoke/results.csv
├── dataset/                           # synthetic smoke dataset (8 train / 4 val)
├── val_runs/smoke_val/                # validate.py output
├── mobilenet_v3_small_local_state_dict.pth   # local weights used to test injection
└── smoke_summary.json
```

Reproduce:

```bash
/home/saobing/yc_vision_deps/venv/bin/python training/armor_obb/smoke_test.py \
    --out-dir /tmp/yc_obb_smoke/final --threads 2 --bench-iters 20
```

---

## 12. C++ decoder checklist / gotchas

* **Input**: `images` `[1,3,960,960]` float32, RGB, `/255`, letterboxed
  (pad 114, center, gain `min(960/w0, 960/h0)`); **no** ImageNet mean/std in
  C++ — already in the graph.
* **Output**: one tensor `output0` `[1,9,18900]`; layout `[batch, channel,
  anchor]`.  Channel 0–3 = `cx,cy,w,h` **pixels in 960×960 letterboxed input**,
  already decoded (DFL, `dist2rbox`, stride scaling are inside the model).  No
  objectness, no DFL/prob decoding in C++.
* **Class scores**: channels 4–7 already **sigmoid**; order `blue_small`,
  `blue_big`, `red_small`, `red_big`; confidence = max class score.
* **Angle**: channel 8, **radians**, `[-π/4, 3π/4)`; positive = clockwise on
  screen; `cv::RotatedRect(center, Size2f(w,h), theta*180/π)` matches.
* **NMS**: none embedded; apply rotated NMS in C++ (or OpenVINO postprocess).
  Anchor order: stride 8 (120×120 row-major) → stride 16 (60×60) → stride 32
  (30×30).  You can NMS directly on xywh+θ or convert to corners first.
* **Map back**: subtract letterbox pad, divide by gain (see §1.2); angle
  unchanged.
* **Class order** is fixed; if you retrain with another order, update the C++
  enum and regenerate the manifest — do not rely on positional luck.
* **Checkpoint loading** requires `register_mnv3_modules()` first; `YOLO`
  inference on the ONNX/OpenVINO artifacts does not need it.
* **Do not** switch the YAML to generic `yolov8-obb.yaml` or change the neck
  width; the 64/128/256 adapters are matched to the YOLOv8-OBB n neck.

---

## 13. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `ModuleNotFoundError: No module named 'ultralytics.nn.modules.mnv3_backbone'` | Loading a `.pt` without registering; call `register_mnv3_modules()` first (scripts do). |
| `ERROR: dataset class order ... != fixed ...` | Dataset names not exactly `blue_small, blue_big, red_small, red_big` in order; fix YAML. |
| `expected 9 columns ... got 5` | Detect labels used for OBB; relabel as 4 corners. |
| `path ... does not exist relative to current directory` | Use an absolute `path:` in dataset YAML. |
| ImageNet weights download fails | Offline machine: pass a local `mobilenet_v3_small-047dcff4.pth` path, or place it in `~/.cache/torch/hub/checkpoints/`. |
| OpenVINO import error | `pip install openvino>=2024.0`; or omit `--openvino`/`--benchmark`. |
| `onnxslim` missing | `pip install onnxslim` or pass `--no-simplify`. |
| `PermissionError: [Errno 13]` on semaphores / `/dev/shm` | Restricted sandbox; `ultralytics_compat.py` detects this and switches dataset scanning to serial mode, forcing workers=0. On a normal GPU machine this is a no-op. |
| `check_dataset.py` warns "not a near-rectangle" | Labels are not exact rectangles; Ultralytics fits `minAreaRect`.  Fine unless you need tight boxes. |
| Need `YOLO(yaml)` directly / raw Ultralytics API | Call `register_mnv3_modules()` before constructing; YAML backbone defaults to `weights: "none"`.  For ImageNet init use `train.py --backbone-weights`, or `load_backbone_weights(model, source)` after building. |

Ultralytics is AGPL-3.0; check its license terms before redistributing the
training stack or exported artifacts.
