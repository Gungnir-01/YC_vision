# 公开数据预训练记录：`rmcv/armor`

> 目的：在队内相机数据准备好之前，先用公开 RoboMaster 装甲板数据训练一个四类
> (`blue_small / blue_big / red_small / red_big`) YOLOv8-OBB + MobileNetV3-Small
> 初始化模型，供后续用本队自采数据微调。**这不是最终部署模型，也不能替代本队
> 相机/场地的 hold-out 验收。**

预训练在训练笔记本的 WSL2 + RTX 4060 Laptop 8 GB 上运行；NUC 只负责之后的
OpenVINO 推理。原始数据、转换脚本、训练配置和产物路径见本文末尾。

---

## 1. 数据来源与授权

数据集：[rmcv/armor](https://huggingface.co/datasets/rmcv/armor)，2026-12-27 经
`hf-mirror.com` 下载（HF 主站从本机网络不可达）。四个来源的 tar 分片均已做
SHA-256 校验，与数据集 LFS oid 一致：

| source | 队伍 | 年份 | 相机/场景 | 标注方式 | 授权 |
|---|---|---|---|---|---|
| `qdu_damo` | 青岛大学 | 2026 | MV-CS016 + 8 mm，1440×1080，100 fps，实验室 | 模型自动标注 | CC-BY-4.0 |
| `qdu_gimbal_0507` | 青岛大学 | 2026 | MV-CS016 + 8 mm，720×540（2×2），100 fps，实验室 | 模型自动标注 | CC-BY-4.0 |
| `qdu_gimbal_0509` | 青岛大学 | 2026 | MV-CS016 + 8 mm，720×540（2×2），~20 fps，实验室 | 模型自动标注 | CC-BY-4.0 |
| `mixed_armor` | ARTINX | 2021–2025 | 多相机、19 种分辨率、实验室/赛场/公开视频 | 4 模型共识 + 人工逐张复核 | 标注 CC-BY-4.0；原始图像出处不可考，维护者标注仅供研究 |

数据文件校验值（SHA-256）：

```
b9146ea6f347191d10bb1a2db5c75f0623e7fcc6298fb705e1aa9965925f7e88  mixed_armor-train-00000.tar
52c94bec06c3eee80897bae5477f102317fe8655c569bc3296f8dc7864ab951d  qdu_damo-train-00000.tar
5c699734af383a63bde07549aecf3b1f01ee83f7bd977b767756757d1f7414ce  qdu_gimbal_0507-train-00000.tar
3949562cea031db5d5da955a6c97fb8e890867976180d881ebb73d48c10d74f4  qdu_gimbal_0509-train-00000.tar
```

授权注意事项：

* `qdu_*` 是本队自采、CC-BY-4.0 的 2026 年数据，传感器型号与本项目相同
  （MV-CS016），是预训练中与部署域最接近的部分。
* `mixed_armor` 的图像原始版权无法逐一确认，维护者在 README 第 8 节明确标注
  “仅供研究”。本项目只在内部研究/预训练中使用，不提交、不再分发图像。
  若之后需要对外分发模型或用于商业场景，应改用不含 `mixed_armor` 的数据重训或
  先确认授权。
* 数据集原始 `README.md`、`LICENSE.md`、`sources.csv`、`stickers.json` 已随转换
  后的数据集保存在 `source_metadata/`。

---

## 2. 转换规则

工具：`training/armor_obb/prepare_rmcv_armor.py`。

### 2.1 四类映射

| 来源 | 颜色 | 大小 | 输出类 |
|---|---|---|---|
| qdu_* | `blue` / `red` | 显式 `size` 为 `small` / `large` | `blue_small` / `blue_big` / `red_small` / `red_big` |
| mixed_armor | `blue` / `red` | 有显式 `size` 时优先使用 | 同上 |
| mixed_armor，无 `size` | `blue` / `red` | 贴纸 `1`（英雄）→ 大 | `blue_big` / `red_big` |
| mixed_armor，无 `size` | `blue` / `red` | 贴纸 `2`–`5`（工程/步兵）→ 小 | `blue_small` / `red_small` |
| mixed_armor，无 `size` | `blue` / `red` | `base` 且 `size=large` → 大 | `blue_big` / `red_big` |

`hero=大、engineer/infantry=sentry=小` 依据《RoboMaster 2025 机甲大师高校系列赛
机器人制作规范手册 V1.2.0》表 3-3（英雄 4 块大装甲，工程/步兵/哨兵 4 块小装甲）。
`qdu_damo`（贴纸 3）和 `qdu_gimbal_0509`（贴纸 2/3）的显式标注均为小，与之一致。

**不参与四类映射的对象**：

* `sentry`、`outpost`（mixed）：其装甲类型在 2021–2025 赛季间发生过变化，无法
  安全映射到 2026 的四类标签。对应区域被涂灰 mask 掉，不当作背景学习。
* 灰色/紫色（灭灯或非红蓝）对象：作为背景，不作为目标。
* `role=ignore`（qdu 中的反光/不确定候选）：涂灰 mask，不当作背景。
* `role=negative`：背景。
* 四角点无效、裁剪后退化、960 输入下短边 < 2 px、或 mask 与正样本重叠的样本：
  对象 mask 或整图跳过。

### 2.2 角点/几何处理

* 只输出 **9 列 YOLO-OBB**：`class x1 y1 x2 y2 x3 y3 x4 y4`。
* 原始 `corners` 顺序保留（LT, LB, RB, RT，逆时针）；训练/验证时 Ultralytics 会用
  `cv2.minAreaRect` 取最小外接旋转矩形。数据集里大量四角点来自透视投影，本身不是
  严格矩形，`check_dataset.py` 的“not a near-rectangle”警告即来自这里；最终训练
  目标仍是旋转矩形，与 OBB 头一致。
* 截断目标角点裁到图像边界；退化四边形 mask；额外过滤 960 输入下短边 <2 px 的框。
* mask 使用 (114,114,114) 灰色 + 原 bbox 15% padding，与 `rmcv/armor` 自己的
  `tools/export.py` 对 ignore 区域的约定一致。mask 只用于训练/验证，部署时原始
  图像不会出现这些灰块。

### 2.3 划分

按 `image.sequence` 划分 mixed_armor，序列不跨 train/val：

* `train`：`qdu_damo` + `qdu_gimbal_0509` + mixed_armor 的 85% 序列（按图数约 15%
  选 val，seed=20261227；不把超过 10% mixed 的大序列放进 val；补齐四类覆盖）。
* `val`：mixed_armor 的 15% 序列（876 张图，含四类）。
* `test_qdu_gimbal_0507`：`qdu_gimbal_0507` 整个来源（2026、同传感器、只有红色小板），
  作为 2026 域外检查；不参与训练/验证。

说明：qdu 三个来源各只有 1 个 sequence；为避免同序列泄漏，`qdu_gimbal_0507` 整段
留作 test，`qdu_damo`/`qdu_gimbal_0509` 整段进 train。因此 `val` 全部来自
mixed_armor；`test` 是 2026 同域小红板。最终验收必须使用本队自采 hold-out。

---

## 3. 数据集统计

转换后共 **9,121** 张图，全部图片可读，未发现尺寸与标签不一致：

| split | 图像 | 目标 | blue_small | blue_big | red_small | red_big | 背景图 | 含 mask 图 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| train | 6,813 | 9,991 | 1,909 | 1,012 | 6,584 | 486 | 1,569 | 2,173 |
| val | 876 | 516 | 182 | 50 | 227 | 57 | 500 | 417 |
| test_qdu_gimbal_0507 | 1,432 | 2,572 | 0 | 0 | 2,572 | 0 | 36 | 600 |

* 源文件：mixed_armor 5,635；qdu_damo 404；qdu_gimbal_0507 1,434；qdu_gimbal_0509 1,650。
* 仅有 2 张图因 `mask_overlaps_positive` 被整图跳过（都来自 qdu_gimbal_0507）；其余
  无法映射的框都变为 mask，不把真实目标误当背景。
* 训练集类别极不平衡：`red_small` 占 66%（主要来自 qdu 两段红小板长序列），
  `red_big` 仅 486。预训练只用于初始化；最终需用本队自采的四类均衡数据微调。
* `check_dataset.py` 对 train+val 与 test 均通过（`dataset check: OK (with warnings)`）。
  警告全部是“原始四角点非严格矩形，Ultralytics 将拟合最小外接矩形”；没有几何/
  类别/越界错误。

---

## 4. 训练配置

* 模型：`training/armor_obb/yolov8-obb-mnv3s.yaml`，
  MobileNetV3-Small + YOLOv8-OBB head，`nc=4`，2,893,679 params。
* 初始化：MobileNetV3-Small **ImageNet** 权重
  `mobilenet_v3_small-047dcff4.pth`（SHA-256 `047dcff4...f4e1f`），
  通过 `--backbone-weights <local.pth>` 注入 features；neck/head 随机。
* 训练：`960×960`，`batch=16`，`epochs=40`，`patience=12`，`close_mosaic=10`，
  `workers=4`，AMP 开启，AdamW（Ultralytics `optimizer=auto`，lr≈1.25e-3），
  `seed=20261227`；保留 Ultralytics 默认水平翻转数据增强（本任务只分颜色/大小，不分类号码或兵种，翻转不改变类别语义；如果以后加入号码/兵种分类，必须关闭水平翻转）。
* 硬件：RTX 4060 Laptop 8 GB，WSL2 Ubuntu-24.04；Windows 桌面占用约 1.5 GB；
  训练显存约 **4.67 GB**。
* 训练入口与日志：
  * `train.py ... --project runs/public_pretrain --name rmcv_4class_960_e40`
  * 日志：`~/yc_vision_train/public_assets/pretrain.log`
  * 运行目录：`~/yc_vision_train/runs/public_pretrain/rmcv_4class_960_e40/`

---

## 5. 验证结果

训练 40 个 epoch，耗时 4608.7 s（约 76.8 min），每个 epoch 约 2 min；最佳 checkpoint 是
**epoch 38**（按 Ultralytics fitness = `0.1*mAP50 + 0.9*mAP50-95`），已保存为
`weights/best.pt`；`weights/last.pt` 是 epoch 40。训练日志：
`~/yc_vision_train/public_assets/pretrain.log`；逐 epoch 曲线：
`runs/public_pretrain/rmcv_4class_960_e40/results.csv`。

### 5.1 mixed_armor 验证集（876 图 / 516 目标，960 输入）

`validate.py` on `best.pt`（默认 Ultralytics val 阈值，mAP 使用全 recall 曲线）：

| class | images | instances | P | R | mAP50 | mAP50-95 |
|---|---:|---:|---:|---:|---:|---:|
| all | 876 | 516 | 0.971 | 0.951 | 0.972 | 0.799 |
| blue_small | 136 | 182 | 0.968 | 0.988 | 0.992 | 0.799 |
| blue_big | 44 | 50 | 0.975 | 0.900 | 0.927 | 0.763 |
| red_small | 169 | 227 | 0.982 | 0.970 | 0.997 | 0.835 |
| red_big | 55 | 57 | 0.959 | 0.947 | 0.973 | 0.797 |

`mAP75 = 0.940`。验证集包含 500 张无四类目标的图（其中大量是 outpost/sentry 被
mask 后留下的负样本）；这个指标是 mixed 2021–2025 域内的结果，不是本队相机指标。
`blue_big` 只有 50 个实例，统计较不稳，召回 0.900 也是四类中最低的。

训练曲线（mixed val mAP50 / mAP50-95，摘自 `results.csv`）：

| epoch | mAP50 | mAP50-95 |
|---:|---:|---:|
| 1 | 0.629 | 0.360 |
| 2 | 0.883 | 0.567 |
| 3 | 0.935 | 0.624 |
| 6 | 0.970 | 0.710 |
| 9 | 0.976 | 0.731 |
| 17 | 0.981 | 0.771 |
| 26 | 0.977 | 0.793 |
| 38 | 0.972 | 0.799 |
| 40 | 0.978 | 0.798 |

### 5.2 qdu_gimbal_0507 2026 域外 test（1,432 图 / 2,572 实例，只含 red_small）

`qdu_gimbal_0507` 整段没有参与训练/验证，传感器与 2026 数据一致（720×540、2×2）。
`validate.py` on `best.pt`：

| imgsz | conf / iou | P | R | mAP50 | mAP50-95 |
|---|---|---:|---:|---:|---:|
| 960 | val 默认 (0.001) | 0.995 | 0.991 | 0.990 | 0.857 |
| 768（部署输入） | val 默认 (0.001) | 0.997 | 0.989 | 0.990 | 0.863 |
| 768（部署输入） | 0.35 / 0.45 | 0.999 | 0.972 | 0.970 | 0.847 |

该 test 的 2,572 个实例全部是 `red_small`，所以只验证了红色小板；蓝板和两块大板
没有 2026 同域 test。`conf=0.35` 是当前 NUC 配置的置信度阈值，768 下召回 0.972——
对这组 720×540 小目标而言是好的预训练结果，但 2026 实车相机/场地仍需自采数据评估。
`validate.py` 对只含单一类别的 test 会把空闲类别的 per-class 指标重复打印为同一值；
上表只取实际存在的 `red_small` 行和 `all`。

### 5.3 导出与 OpenVINO 校验

用 `best.pt` 在 768 输入导出：

```
ONNX  images [1,3,768,768] -> output0 [1,9,12096]
      max|ONNX-PyTorch| = 7.9e-4
OV    images [1,3,768,768] -> output0 [1,9,12096]
      max|OV-ORT| = 5.8e-4（强制 INFERENCE_PRECISION_HINT=f32）
```

注意：在训练笔记本的 AMD Ryzen 9 7945HX 上，OpenVINO 2026.5.1 默认
`INFERENCE_PRECISION_HINT=bfloat16`，会使同一 IR 相对 ONNX Runtime 出现最大 22.76
的数值偏差；强制 f32 后降到 5.8e-4。NUC 的 i7-1260P 只有 AVX2、没有 BF16，默认
会走 f32。`export_onnx.py` 的 OpenVINO verify/benchmark 已固定 f32 并写入 manifest。
在 AMD 上做其他推理/测试时必须显式设 f32，否则不是同一数值行为。

同一 AMD 机器上 768、4 线程的短基准（20 次测量）：

| backend | mean | median | p90 |
|---|---:|---:|---:|
| ONNX Runtime CPU | 26.0 ms | 26.0 ms | 27.3 ms |
| OpenVINO CPU (f32) | 29.0 ms | 28.3 ms | 32.7 ms |

这是训练机 AMD CPU 的结果，不是 NUC 实机延迟。导出产物：
`public_assets/pretrain_rmcv_768/armor_obb.onnx`、`armor_obb_openvino.xml/.bin`、
`armor_obb.manifest.json`。

### 5.4 NUC C++ + OpenVINO 实测（公共预训练模型）

把 768 IR 复制到 NUC 的 `models/pretrain_rmcv_768/armor_obb_openvino.xml/.bin`，用
`detector_video_test` 在 qdu_gimbal_0507 的前 40 帧（720×540）上运行；为 PnP 使用
`cameras.json` 中的 qdu 内参，`R_camera2gimbal` 仍是占位值（因此距离数值不代表真实
测距，只用于跑通 PnP/重投影）。OPENVINO 4 threads，f32：

```
backend=yolo frames=40 fps=26.5 detect_p50=35.69ms detect_p95=40.29ms
detection_rate=100.0% armors=61 solved=61 avg_reproj=0.05px
```

与这 40 帧人工标注（61 个正样本）逐框核对（旋转 IoU≥0.5、同颜色/大小）：

* 61 个 GT，61 个检测；**60 TP / 1 FP / 1 FN**；误检/漏检分别发生在第 17、40 帧。
* 匹配框中心误差 mean **0.62 px**，p95 0.86 px，max 0.91 px。
* NUC 端延迟 p50 **35.7 ms**、p95 **40.3 ms**，整段 26.5 fps，满足此前
  “768 输入 p95 ≤50 ms、≥20 fps”的延迟门槛；这是公共 2026 数据子集，不是本队
  相机/大板/动态目标的验收。

该测试证明了：训练出的权重 → ONNX（768）→ OpenVINO IR → C++ 解码器/NMS/PnP
这条链路在 NUC 上能工作，且数值/类别/角点一致。

### 5.5 评价结论

作为**预训练初始化**，mixed val 四类 mAP50 0.972 / mAP50-95 0.799，2026 同传感器
红色小板 test mAP50-95 0.863、部署阈值 0.35 下召回 0.972，说明数据/训练/导出链路
工作正常，权重可以用于后续自采数据微调。**它不是最终模型**：两大板的 2026 数据、
本队相机/灯光、动态拖影、测距误差和实车延迟都还没有验证。

## 6. 已知限制与风险

1. **qdu 标签是模型自动标注**，不是人工逐张复核；mixed 是人工复核。预训练权重
   会继承两者（尤其是 qdu）的标注噪声。
2. **mixed 大小映射是规则推断**：英雄大、工程/步兵小、base 显式大；`sentry/outpost`
   被 mask。2021–2023 某些赛季的装甲配置可能与 2025 规则不同；这部分噪声只存在于
   预训练，最终自采数据会覆盖。
3. **qdu 2026 源只有小板**：`blue_big/red_big` 的预训练样本全部来自 mixed 的英雄/
   base；大板外观、距离和场地与 2026 实车不同。自采大板数据是必须的。
4. **验证集分布**：val 是 mixed 序列 hold-out，包含大量无四类目标的背景/仅 outpost
   图（500/876），mAP 受误检惩罚；val 目标数只有 516，类别统计有噪声。`test` 只有
   红小板。不能用这两个数替代本队相机 hold-out 的召回/测距验收。
5. **公共数据许可**：`mixed_armor` 图像出处不可考、仅供研究；不要在未确认授权时
   对外分发模型或图像。见第 1 节。
6. **OBB 标签是透视四角点拟合的最小外接矩形**；对 PnP 角点精度的影响需要在真机
   相机上重新评估。
7. 预训练模型输出仍只代表“红/蓝 × 大/小”，不含兵种/号码；`Armor::name` 等
   C++ 侧的语义与现有方案一致。

---

## 7. 后续：用本队数据微调

拿到自采并标注好的四类 OBB 数据集后，以本预训练的 `best.pt` 作为
`--init-weights`，而不是从 ImageNet 重新开始（optimizer 会重置）：

```bash
cd ~/yc_vision_train/training/armor_obb
../../venv/bin/python train.py \
  --data /path/to/own_4class/dataset.yaml \
  --init-weights ~/yc_vision_train/runs/public_pretrain/rmcv_4class_960_e40/weights/best.pt \
  --epochs 80 --imgsz 960 --batch 16 --device 0 --workers 4 \
  --project runs/own --name mnv3s_obb_960_own
```

* `train.py` 会强制校验 `nc=4` 和类名顺序；自采数据集必须使用同一顺序
  `blue_small, blue_big, red_small, red_big`。
* 自采数据比例、batch 和 `--freeze-backbone` 可按数据量调整；样本少时可先冻结
  backbone 训练 adapter/neck/head，再解冻微调。
* 最终先导出 768 并在 NUC 上用真实相机验收（延迟、召回、误检、PnP 距离），不要
  直接以公开 val 指标作为部署依据。
* 该预训练模型还可以用来给自采图生成初始旋转框候选（再人工修正），减少标注量；
  但大小板/颜色标签必须人工逐张确认，**不能把模型预测直接当 ground truth**，尤其
  是预训练里大板样本很少、且没有 2026 实车相机域的数据。

---

## 8. 产物与复现

训练机 WSL 上：

```
~/yc_vision_train/public_assets/weights/mobilenet_v3_small-047dcff4.pth
~/yc_vision_train/public_assets/rmcv_armor/                 # 原始 4 个 tar + 元数据
~/yc_vision_train/datasets/rmcv_armor_4class/               # 转换后 YOLO-OBB 数据集
~/yc_vision_train/runs/public_pretrain/rmcv_4class_960_e40/
~/yc_vision_train/public_assets/pretrain_rmcv_768/
  armor_obb.onnx / armor_obb_openvino.xml / .bin / armor_obb.manifest.json
~/yc_vision_train/public_assets/eval_*.log          # val / test 评估日志
```

NUC 上（Bootstrap 用）：

```
models/pretrain_rmcv_768/armor_obb_openvino.xml/.bin   # 768 IR
models/pretrain_rmcv_768/armor_obb.onnx
models/pretrain_rmcv_768/armor_obb.manifest.json
configs/sentry_hik_yolo_pretrain.yaml                   # BOOTSTRAP 试验配置（mock 云台/不开火）
```

试验配置仍有 `gimbal.mock: true`、`aimer.auto_fire: false`；使用真实云台前请复制本队
串口/协议配置，并继续关闭开火直到本队数据验收通过。


转换复现：

```bash
cd ~/yc_vision_train/training/armor_obb
../../venv/bin/python prepare_rmcv_armor.py \
  --input ~/yc_vision_train/public_assets/rmcv_armor \
  --output ~/yc_vision_train/datasets/rmcv_armor_4class --overwrite
../../venv/bin/python check_dataset.py \
  --data ~/yc_vision_train/datasets/rmcv_armor_4class/dataset.yaml
```

该预训练模型只用于后续微调初始化；没有经过本队相机、本队场地与实车验收。
