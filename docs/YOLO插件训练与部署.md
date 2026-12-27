# YOLO 装甲板检测插件：训练与部署

本文档说明仓库里第二条装甲板检测路径：**MobileNetV3-Small 主干 + YOLOv8-OBB 头 + OpenVINO CPU**。
它和传统二值化检测共用同一个 `Detector` 输出契约，可以按配置切换，不是替换现有代码。

> 当前状态：C++/OpenVINO 后端、相机配置模板、训练套件和单元测试已经落地；**仓库不包含用真实数据训练好的权重**。
> 模型训练必须在另一台有 NVIDIA GPU 的电脑上完成，NUC 只负责推理、验证和上线。

---

## 1. 为什么是 MobileNetV3-Small + YOLOv8-OBB

- 传统 YOLOv5 的普通检测头只输出轴对齐矩形，而本项目的 PnP 需要装甲板的**四个有序角点**。直接使用轴对齐框会破坏距离/姿态精度。
- 本实现保留“给 YOLO 换轻量主干”的想法：主干换成 torchvision **MobileNetV3-Small**（stride 8/16/32 三个特征），neck/head 使用 YOLOv8-OBB，输出旋转框。
- 类别固定为四类：`blue_small`、`blue_big`、`red_small`、`red_big`。`Armor::name` 仍为 `not_armor`，本阶段**不做兵种/号码分类**。
- 检测输出经 `yolo_obb.cpp` 转成 `Armor` 的四角点、中心、颜色和大小板类型，后续 PnP、跟踪、瞄准全部复用现有代码。
- 传统后端仍是默认；只有模型、阈值、距离和帧率都通过验收后才建议切换。这里实现的是“配置可选后端”，不是运行时热插拔 `.so`。

模型细节、固定输入输出契约、类别顺序和 checkpoint 注册方式见
[training/armor_obb/README.md](../training/armor_obb/README.md)。

---

## 2. 需要准备的东西

### 2.1 训练机

- NVIDIA GPU，建议 ≥ 8 GB 显存；可用 CUDA 版 PyTorch，且 `nvidia-smi` 正常。
- 约 50 GB 以上空闲磁盘（数据、缓存、训练日志和导出文件）。
- Python 3.10–3.12 虚拟环境；依赖见 `training/armor_obb/requirements.txt`。
- 首选 torchvision 的 MobileNetV3-Small **ImageNet 预训练权重**；离线训练机提前下载或通过 `--backbone-weights /path/mobilenet_v3_small-047dcff4.pth` 提供。
- 能在训练机上运行 PyTorch/Ultralytics；NUC 上不需要训练环境，也不要把训练机的高负载任务放到 NUC 上。

训练机不在本仓库内，也不是 NUC。没有 GPU 时可以先跑通 smoke，但 960×960 的真实训练用 CPU 不现实。当前训练机已在 **WSL2 Ubuntu-24.04 + RTX 4060 Laptop 8GB** 上验证：`torch 2.5.1+cu121`、AMP 正常；960 输入、batch 16（32 张合成图）PyTorch 报告 `GPU_mem≈4.67 GB`，Windows 桌面另占用约 1.3 GB。若真实训练 OOM 或桌面占用更多显存，先降 batch 到 8。

### 2.2 数据

- 用**最终锁定的相机曝光/增益/帧率**采集的真实图像；
- 训练集起步目标 1,500–3,000 张（其中 10–20% 无装甲板负样本），覆盖红/蓝、大/小板、2–6 m、不同偏航/滚转、运动模糊、遮挡和反光；
- 旋转框标注，类别顺序严格为 `blue_small, blue_big, red_small, red_big`；
- 按拍摄场次划分 train/val/test，不能把同一段视频的相邻帧随机拆到训练和验证里；
- `data/track_test.avi` 只有 90 帧，只能做链路 smoke，不能当训练集。

### 2.3 NUC 和相机

- NUC 侧已有用户级 OpenVINO（`~/yc_vision_deps/venv`，2026.5.1）；如果换机器，按 `~/yc_vision_deps/README.md` 中的环境说明重新安装。
- 海康 MV-CS016-10UC 相机 + 6 mm 镜头直连 NUC；需要能调整镜头光圈/对焦并锁死。
- 需要在最终场地照度下能拍出“板面可见、灯条不炸白”的图像；如果加曝光/增益仍达不到，就增加照明或开大光圈，而不是让模型学习近乎全黑的画面。
- 调试阶段关闭自动开火，云台断开或走 Mock。

### 2.4 你需要做的准备清单

1. 确认训练机 GPU/CUDA 可用，安装 `requirements.txt` 中依赖（CUDA 版 torch 先装）。
2. 实际打开镜头光圈（如果当前收得太小），按第 3 节调曝光/增益/帧率，保存候选参数和画面。
3. 用最终相机参数采集足量原始图。
4. 人工标注旋转框并检查类别/四点顺序。
5. 在训练机训练、验证，导出 ONNX 和部署尺寸的 OpenVINO IR。
6. 把模型和 manifest 放进 NUC 的 `models/armor_obb_mnv3s_768/`，按第 6 节构建并跑离线/实车验证。

---

## 3. 低照度相机：先调亮并冻结

当前主配置 `configs/sentry_hik.yaml` 固定 2 ms、0 dB、120 fps。实测现有采集画面灰度均值约 8–9/255、中位数约 5，整体严重欠曝；历史 7 ms/12 dB 画面也只有约 20/255。传统阈值还能抓到高亮灯条，但全帧模型需要板面、机器人和背景纹理，这种亮度不能直接用于训练/部署。

2026-12-27 在 NUC 上的暗实验室（无靶）做了实测扫描；相机增益写入 18/24 dB 会被 SDK/相机钳位到 **12 dB**，所以只能靠曝光时间和帧率换亮度。1440×1080、自动曝光/白平衡关闭时：

| 设置 | 画面均值 | p99 | 说明 |
|---|---:|---:|---|
| 60 fps / 8 ms / 12 dB | 27.1 | 90 | 仍然偏暗 |
| 60 fps / 12 ms / 12 dB | 40.5 | 134 | 画面可用，拖影比 8 ms 大 |
| **40 fps / 16 ms / 12 dB（当前）** | **54.9** | 181 | 均值/暗部明显改善，无大面积过曝 |
| 30 fps / 20 ms / 12 dB | 68.5 | 226 | 更亮，但运动拖影风险最高 |

当前 YOLO 配置 `configs/sentry_hik_yolo.yaml` 采用 **40 fps + 16 ms + 12 dB**，BayerRG8、自动曝光/白平衡仍关闭。当前真实预览配置 `configs/sentry_test.yaml` 也同步成同样参数；其传统阈值从 20 初调到 200（新的无靶画面曾出现阈值 20 的误检，阈值 200 无靶测试为零；有靶后仍需复核）。旧的通用 120 fps/2 ms 基线文件 `configs/sentry_hik.yaml` 保持不动。

调参/复核方法：

1. 用 `camera_snapshot_test` 采图，查看 `[exposure]` 行：
   ```bash
   ./build/camera_snapshot_test configs/sentry_hik_yolo.yaml /tmp/armor_raw tune --interval 0.5 --max 1
   ```
   该行会打印 `mean/p50/p90/p99` 和 `>=250` 像素占比。相机需要设备访问权限；若在受限的 agent/IDE 终端里枚举不到 USB3 相机，请用本机普通终端运行。
2. 目标是画面均值约 ≥ 30/255、准星处板面/背景可辨认、灯条没有大面积过曝、快速移动目标拖影可接受。当前 40 fps/16 ms 已满足前几项；亮度要求更高可用 30 fps/20 ms，但必须接受更大拖影。
3. 如果仍然偏暗，优先顺序：开大镜头光圈（不动对焦）→ 适当降低帧率以允许更长曝光 → 补光。**增益上限是 12 dB**；继续写更高值不会更亮。曝光不能超过帧周期。
4. 如果拖影严重，不要继续加曝光；改用更大光圈/照明，或退回 60 fps/12 ms。**降低帧率本身不能让画面变亮，也不会减少长曝光的运动模糊**。
5. 调好后锁死参数，记录到现场记录里；之后训练数据、阈值、验收都必须用同一组参数。曝光/增益变化不影响内参；只改曝光增益不需要重标定。调焦/改光圈后如果重新对焦、改分辨率/ROI，则必须重新做内参标定。

> 实测参考：16 ms 曝光下，3 m/s 目标在 3 m 处的原图拖影约 29 px；60 fps/12 ms 约 22 px；8 ms 约 15 px。低照度比赛现场优先考虑光圈和补光，不要只靠长曝光。

---

## 4. 采集、标注与数据划分

### 4.1 采集

推荐用 `camera_snapshot_test` 直接保存无损 PNG（不带检测框/HUD），例如：

```bash
mkdir -p data/armor_raw
./build/camera_snapshot_test configs/sentry_hik_yolo.yaml data/armor_raw \
  session_20261228 --interval 0.2 --max 800
```

采样间隔按目标运动速度取；也可以先用 `camera_record_test` 录 40 fps 视频，再抽帧（必须与相机配置一致）。

> **相机倒置安装（`camera.rotate_180: true`）**：`camera_snapshot_test` 和 `camera_record_test`
> 都通过 `io::Camera` 取图，保存的 PNG/视频已经是旋转 180° 后的正立画面，与推理时一致；
> 不需要再手工翻转数据，也不要把倒置原始图混进训练集。若用 MVS 客户端直接采原始倒置图，
> 应先把图片翻转成正立再标注（`detector_video_test` / `auto_aim_offline_test` /
> `visualize_video` 的 `--rotate-180` 只用于离线回放/分析，不会产出训练原图）。
> 详情见 README「相机倒置安装（camera.rotate_180）」。

建议包含：

- 2/3/4/5/6 m 静态靶；
- 左右移动、远近变化、转向/滚转、部分遮挡；
- 红方/蓝方、大板/小板；
- 不同场地光照、暗背景、反光/装订环/屏幕高光等难例；
- 无装甲板、灯条熄灭/只亮一半、普通灯条的负样本；
- 相机最终曝光/增益不改变。

每个场次单独建目录/前缀，方便后续按场次切分，避免数据泄漏。

### 4.2 标注

- 用支持旋转框且能导出 YOLO-OBB 的工具（CVAT、X-AnyLabeling 等）。
- 每行 9 列：`class x1 y1 x2 y2 x3 y3 x4 y4`，坐标为 0–1 归一化的四角点；不要用 5 列轴对齐框标签。
- 四点必须围绕装甲板外轮廓；只标一整块板，不要只标一根灯条，不要把反光/背景灯条标成装甲。
- 类别顺序固定：`0 blue_small`、`1 blue_big`、`2 red_small`、`3 red_big`。
- 标注后跑：
  ```bash
  python training/armor_obb/check_dataset.py --data /data/armor_obb/dataset.yaml
  ```
  检查类别、9 列格式、坐标、面积和最小尺寸。

### 4.3 划分

- 按拍摄场次/日期划分 train/val/test（例如 70/15/15），不要随机拆同一段视频的相邻帧；
- 验证/测试场次要有不同距离、角度和光照；
- 负样本以空 label 文件保留；
- 模型验收只认 hold-out 集，训练集指标不作为上线依据。

---

## 5. 在训练机上训练、验证

训练机环境准备和完整参数说明见 [training/armor_obb/README.md](../training/armor_obb/README.md)。核心命令（把路径改成训练机上的实际路径）：

```bash
PY=/path/to/training_venv/bin/python

# 训练：960×960，ImageNet 初始化 MobileNetV3-Small
$PY training/armor_obb/train.py \
  --data /data/armor_obb/dataset.yaml \
  --backbone-weights imagenet \
  --epochs 100 --imgsz 960 --batch 16 --device 0 --workers 8 \
  --project runs/armor_obb --name mnv3s_obb_960

# 验证
$PY training/armor_obb/validate.py \
  --model runs/armor_obb/mnv3s_obb_960/weights/best.pt \
  --data /data/armor_obb/dataset.yaml \
  --imgsz 960 --batch 8 --device 0 --workers 8
```

训练时注意：

- 输入是 RGB、0–1、letterbox 到 960×960、填充 114；ImageNet 均值/方差已经烘焙在模型内部，**不要在 C++ 或训练数据预处理中再减均值/除方差**。
- 关闭过于激进的色相扰动，避免红/蓝类别语义被破坏；重点看每类召回、误检和混淆矩阵，不只看 mAP。
- 先用 960 训练；如果有足够 GPU 时间，可以再对比直接 `--imgsz 768` 训练的效果。
- 训练/验证日志、数据集版本和输出权重都要保留。不要用当前 90 帧样例视频训练。
- 真实模型与阈值、数据量、输入分辨率有关；把 hold-out 集上的漏检/误检样例反复补进训练集。

### 5.1 自采数据未齐时：公开数据预训练

如果本队相机数据还在采集/标注，可以先用公开的 `rmcv/armor` 数据训练一个
**Bootstrap 权重**，之后用自采数据微调；它不能替代本队 hold-out 验收。完整来源、
许可、映射规则、统计和结果见 [training/armor_obb/PRETRAIN_RMCV.md](../training/armor_obb/PRETRAIN_RMCV.md)。

- 数据：`qdu_damo`、`qdu_gimbal_0507`、`qdu_gimbal_0509`（青岛大学 2026，MV-CS016，
  CC-BY-4.0）以及 `mixed_armor`（ARTINX 2021–2025，标注 CC-BY-4.0；图像出处
  不可考、仅供研究）。
- 转换脚本：`training/armor_obb/prepare_rmcv_armor.py`，输出固定四类 9 列 OBB 标签；
  ignore/不确定/无法映射的装甲区域涂灰 mask，不当作背景学习。
- 公共数据按 sequence 划分；`qdu_gimbal_0507` 整个来源留作 2026 域外 test，
  `qdu_damo` + `qdu_gimbal_0509` + mixed 其余部分为 train，mixed 的序列子集为 val。
- 微调时用预训练 `best.pt` 作为 `--init-weights`，不要重新从 ImageNet 开始；类别
  顺序必须仍是 `blue_small, blue_big, red_small, red_big`。
- `mixed_armor` 的外部分发/商用授权不明确，不要把该来源的图像或仅由它训练的模型
  直接对外分发。
- 2026-12-27 已完成第一版公开预训练：mixed val mAP50-95 0.799 / mAP50 0.972；
  qdu_gimbal_0507（2026，红小板）test @768 mAP50-95 0.863、部署阈值 0.35 下召回
  0.972；NUC C++ 768 真实模型 p50≈35.7 ms/p95≈40.3 ms。权重在训练机 WSL 的
  `runs/public_pretrain/rmcv_4class_960_e40/weights/best.pt`，导出的 OpenVINO IR 已复制到
  NUC `models/pretrain_rmcv_768/`，用 `configs/sentry_hik_yolo_pretrain.yaml` 做链路/
  自动标注试验；这不是本队相机验收。完整数据/许可/限制见 PRETRAIN_RMCV.md。

---

## 6. 导出、部署与上机

### 6.1 部署输入尺寸

NUC（i7-1260P，OpenVINO CPU，4 线程）实测**结构模型**：

- 960×960：`detect()` p50 约 57 ms，约 17 fps；
- 768×768：`detect()` p50 约 38 ms、p95 约 40 ms，离线回放约 25 fps（结构权重）。公开预训练真实权重在 NUC C++ 上实测 p50≈35.7 ms、p95≈40.3 ms、26.5 fps（qdu 40 帧视频，仅验证公共数据链路）。

因此当前部署配置选 **768×768 + OpenVINO 4 线程**，而训练默认仍是 960。你可以：

- 用 960 训练，导出时 `--imgsz 768`（推荐先试：训练时目标像素更多，部署时只降输入）；
- 或直接 `--imgsz 768` 训练并导出 768。

两者都是同一模型定义；**最终导出的 IR 输入尺寸必须和 `configs/sentry_hik_yolo.yaml` 的 `input_size` 完全一致**，否则启动时会报错。

### 6.2 导出

```bash
# 训练机；--imgsz 768 是当前 NUC 部署尺寸
$PY training/armor_obb/export_onnx.py \
  --model runs/armor_obb/mnv3s_obb_960/weights/best.pt \
  --out models/armor_obb_mnv3s_768/armor_obb.onnx \
  --imgsz 768 \
  --openvino --openvino-xml models/armor_obb_mnv3s_768/armor_obb.xml \
  --benchmark --threads 4
```

产物包括：

- `armor_obb.onnx`（opset 12、batch 1、固定 768×768、无内置 NMS）；
- `armor_obb.xml` / `armor_obb.bin`（OpenVINO IR，C++ 实际加载）；
- `armor_obb.manifest.json`（类别顺序、输入输出、指标、版本、SHA-256）。

如果训练机没有 OpenVINO，只导出 ONNX，再在 NUC 上用现有 venv 转换；也可把 ONNX 和 manifest 拷到 NUC 后运行：

```bash
/home/saobing/yc_vision_deps/venv/bin/python - <<'PY'
import openvino as ov
core = ov.Core()
model = core.read_model("models/armor_obb_mnv3s_768/armor_obb.onnx")
ov.save_model(model, "models/armor_obb_mnv3s_768/armor_obb.xml")
PY
```

模型文件放在 `models/armor_obb_mnv3s_768/`，目录约定见 [models/README.md](../models/README.md)。不要随意修改/改名 XML 和 BIN 的相对位置；它们必须同目录同 basename。

### 6.3 构建 NUC 后端

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DYC_WITH_OPENVINO=ON \
  -DOpenVINO_DIR=/home/saobing/yc_vision_deps/venv/lib/python3.12/site-packages/openvino/cmake
cmake --build build -j"$(nproc)"
```

不启用 OpenVINO 的默认构建仍然可用传统后端；选择 `detector.backend: yolo` 但构建没带 OpenVINO 时，启动会明确报错。

### 6.4 离线检查再上机

```bash
# 先确认后端、类别、模型形状和耗时；--verbose 看每帧四角点/距离
./build/detector_video_test configs/sentry_hik_yolo.yaml data/test.avi 300 --verbose

# 全链路（检测→PnP→跟踪→瞄准判定），无相机/串口
./build/auto_aim_offline_test configs/sentry_hik_yolo.yaml data/test.avi 300
```

启动日志会打印模型路径、输入/输出 shape、类别、阈值、设备、线程和模型指纹；shape/类别数不匹配会直接失败，不会静默切回传统。

### 6.5 实车

1. 复制 `configs/sentry_hik_yolo.yaml` 为现场测试副本，或直接在副本里填真实云台串口/协议；
2. 保持 `aimer.auto_fire: false`、调试时云台 Mock/断开；
3. 确认镜头参数和曝光/增益与采集数据时一致；
4. 先 `--display` 看画面和检测，再低速动目标验证距离/角度；
5. `aim_delay`、`min_detect_count`、`max_temp_lost_count` 等按下节重新调；
6. 所有验收通过后，才把 `auto_fire` 打开并作为运行配置。传统配置仍保留作回退。

---

## 7. 验收门槛

最终模型必须用真实 hold-out 集验收，不通过就继续补数据/调阈值/调输入尺寸，或继续用传统后端。

| 项目 | 标准 |
|---|---|
| 构建/回归 | 关闭 OpenVINO 时能构建并通过现有测试；启用后模型能加载；传统路径不退化 |
| 性能 | 768 输入下 `detect()` p95 ≤ 50 ms，端到端 ≥ 20 fps（目标 25–30 fps）；960 若使用需重新评估帧率 |
| 检测质量 | hold-out 上选定阈值召回率 ≥ 95%（OBB IoU 0.5）、误检 ≤ 0.1/帧；红/蓝、大/小板分别报告 |
| 测距 | 2–5 m 静态靶 PnP 距离误差 ≤ 0.10 m，且同一数据上不劣于传统后端；不达标时先检查标注/角点精度、补充远距离数据或改回 960，再考虑继续用传统 |
| 相机 | 画面均值约 ≥ 30/255，灯条不过曝、运动拖影可接受；曝光/增益/帧率与记录一致 |
| 一致性 | C++ 与 Python 参考推理的检测结果一致，角点偏差 ≤ 1 px（`detector_video_test --dump-jsonl` 可供比对） |
| 安全 | 验证阶段强制 `auto_fire: false`；开火需要人工确认后单独开启 |

当前结构模型已经跑通 C++ OpenVINO 推理；**检测精度、PnP 测距精度和真实相机下的帧率仍依赖训练数据，不能用本仓库的 smoke 结果替代**。

---

## 8. 已知限制与排查

- 启动报“模型文件不存在”：默认路径相对仓库根目录；确认运行目录和 `detector.yolo.model`。
- 启动报输入 shape / 通道数不匹配：导出的尺寸、类别数和 YAML 不一致，重新导出并改配置，不要改 IR。
- 明明选了 yolo 却报 OpenVINO 未启用：需要 `-DYC_WITH_OPENVINO=ON` 重新配置，并确保没有旧的 CMake 缓存。
- 画面仍然很暗：先查镜头光圈和实拍 `[exposure]` 统计；只调帧率不会变亮。
- 检测到但距离偏大/偏小：先看 OBB 四角是否贴合灯条两端，再检查数据标注、曝光拖影和训练集是否包含远距离样本；必要时提高输入到 960 或补采样。局部角点精修尚未实现，可作为后续改进项。**不要只调 `big_armor_ratio` 之类传统参数**。
- 推理太慢：确认配置文件用了 `threads: 4`、OpenCV 线程已限到 2；再看 CPU governor/温度。继续降输入会把远距离小目标一起降掉，需要重新验收。
- 类别顺序错：模型类别和 C++ 配置、训练 data.yaml 必须完全一致；不要只改其中一处。
- 本阶段没有兵种/号码分类；`Armor::name` 仍是 `not_armor`，3v3 优先级仍不能依赖模型输出。
- 全帧 OBB 原始角点的 PnP 精度还没有真实数据结论；如果验收时测距误差偏大，优先级是检查标注/补数据/提高输入，局部边缘角点精修目前没有实现。
- 训练/导出依赖 Ultralytics（AGPL-3.0）；对外分发训练代码或模型前确认许可要求，见 [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md)。

---

## 9. 最小落地顺序

1. 看第 3 节，把相机调亮并冻结参数 → 用最终参数采集真实数据。
2. 标注、检查、按场次划分。
3. 训练机训练 960 模型，验证集看召回/误检；导出 768。
4. 把 IR + manifest 放 NUC，按第 6 节构建、离线回放、实车关闭开火测试。
5. 按第 7 节验收；通过后再把 YOLO 配置作为运行配置，传统后端保留用于回退。
