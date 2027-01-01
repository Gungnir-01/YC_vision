# 2026-12-31 亮场/白背景视频：自动抽帧、预标注与 v3 训练

> **后续**：再拍 bright_b/bright_c 后已训练 v4（b 入训、c 整段留出）；v3 在 c 独立
> 检出 80.0%，v4 97.0%。见 [OWN_BRIGHT_V4_20261231.md](OWN_BRIGHT_V4_20261231.md)。

> 用途：完整形态考核、只训练小装甲板。**v3 是当前候选模型**；不是正式比赛/独立场次
> 验收模型。数据含旧 16 ms 暗室 + 新 3 ms 亮场白背景两个曝光域。

## 1. 输入视频与曝光

`data/dataset/videos/20261231_bright_a.avi`：30 s、40 fps、1440×1080、**3 ms / 10 dB**、
`rotate_180` 已应用；画面均值 34–49/255、p99 92–124；目标在画面中心且较大，红/蓝板和
人手可见。此前两段 16 ms 视频（`20261231_a.avi`、`20261231b.avi`）均值 221、过曝，
自动检测率 2.7%/0.7%，**已判定无效、未入训、v2 未被污染**（自动生成的 5 帧数据集已删除）。

3 ms/10 dB 是当前亮场推荐档；5 ms/10 dB 对 v2 置信度偏低（0.34），16 ms 直接过曝。

## 2. 自动抽帧 + v2 预标注

脚本：`training/armor_obb/auto_continue_video.py`（5 fps、conf 0.5、iou 0.45、960）。

- 采样 150 帧：保留 **42 帧**（train 36 / val 6），生成 **43 个**自动框
- 检测率 **28.0%**；平均置信度 **0.598**；88 帧无检测（其中 22 帧重复）
- 自动框以正面/前板为主；side/边板大量漏检（v2 是暗室 16 ms 训练域，白色背景/亮场是
  新域；传统检测器在该视频上更低，仅 3.6%，不能替代）
- 合并旧 v2 灯条数据后：train **130 图 / 272 框**（蓝 114/红 158）；val **28 图 / 56 框**
  （蓝 28/红 28）；新视频尾部 20%（6 帧）作为新场次 val
- 数据集：`~/yc_vision_train/datasets/own_20261231_lightbar`
- 自动框/contact sheet：`C:\Users\Jesse\Desktop\20261230_lab\auto_lightbar_review\contact_sheet.jpg`
  （旧 v2 自动标注）与 `v3_contact.jpg`（v3 预测）；自动标签副本在
  `C:\Users\Jesse\Desktop\20261230_lab\labels_bright_20261231\`
- 注意：本视频的自动标签只来自 v2 的 42 帧；低检测率意味着新域样本很少。

## 3. v3 训练

- 初始化：v2 `lightbar_960_e40b/weights/best.pt`（`--init-weights`，新 run，不是 resume）
- `--imgsz 960 --epochs 40 --batch 8 --device 0 --workers 4 --seed 0 --patience 15 --close-mosaic 10 --cache ram`
- 训练机 RTX 4060 Laptop；40 epochs 约 1.6 分钟；**best epoch 38**
- 输出：`~/yc_vision_train/runs/own_lightbar/lightbar_v3_960_e40/weights/best.pt`
  - Windows 副本：`auto_lightbar_review\own_lightbar_v3_best.pt`
- 验证（best.pt，合并 val 28 图 / 56 实例；含旧 22 + 新 6 自动标签）：

| 类别 | P | R | mAP50 | mAP50-95 |
|---|---:|---:|---:|---:|
| all | 0.956 | 0.964 | **0.967** | **0.673** |
| blue_small | 0.950 | 0.964 | 0.947 | 0.637 |
| red_small | 0.961 | 0.964 | 0.988 | 0.708 |

（best epoch 38 results.csv：P 0.9556 / R 0.9643 / mAP50 0.9667 / mAP50-95 0.6748。）

## 4. v3 在新视频上的检测率

用 v3 对同一段 `20261231_bright_a.avi` 按相同 5 fps 采样推理：

| 模型 | 保留帧 | 框数 | 平均置信度 | 全视频检测率 |
|---|---:|---:|---:|---:|
| v2（未见过该视频） | 42 / 150 | 43 | 0.598 | **28.0%** |
| v3（训练含其中 36 帧） | 76 / 150 | 78 | 0.845 | **50.7%** |

**重要**：v3 的 50.7% 包含了训练用过的 36 帧（以及 6 帧 val），不能当作独立召回；
v3 在完全未见帧上的提升没有单独量化。新视频尾部 val 仅 6 帧且是 pseudo-label；
v3 的 mAP 也包含这 6 帧，指标偏乐观。真实独立场次验收仍需新视频。

## 5. 限制与下一步

1. 自动标签仅 42 帧、集中在正面；侧面/边板未覆盖。v3 对同一视频的整体检测率提高，
   但不能证明新场次泛化。
2. 白色背景是新的域；建议再录 **2–3 段**亮场视频（目标持续旋转/推拉、3 ms/10 dB、
   目标大且居中），其中至少一段**完全留作独立测试**，不要用于自动标注/训练。
3. 下一轮可用 **v3** 做预标注（比 v2 好），合并旧数据；再用独立视频验收 v4；或先人工
   抽查独立视频的 10–20 帧。
4. 曝光域：旧数据 16 ms 暗室 + 新数据 3 ms 亮场；若考核在当前亮场，部署相机必须用
   **3 ms/10 dB**；当前正式 `sentry_hik_yolo.yaml` 仍是 5 ms/10 dB，需要改。
5. 自制板灯条中心距约 128 mm；考核若看距离，`small_armor_width` 建议 0.128（当前 0.135）。
6. 尚未导出 ONNX/OpenVINO、未部署 NUC；v3 仍为 4 类头、big 类未训练。
7. 旧 v2/整板 pilot 仍保留作回退；v3 不是正式比赛模型。

## 6. 路径

| 项目 | 路径 |
|---|---|
| 亮场视频 | `data/dataset/videos/20261231_bright_a.avi` |
| 旧 v2 灯条数据 | `~/yc_vision_train/datasets/own_20261230_lightbar` |
| 新合并数据 | `~/yc_vision_train/datasets/own_20261231_lightbar` |
| v3 训练输出 | `~/yc_vision_train/runs/own_lightbar/lightbar_v3_960_e40` |
| v3 best.pt | `.../weights/best.pt`（Windows 副本见上） |
| v3 预测 contact sheet | `C:\Users\Jesse\Desktop\20261230_lab\auto_lightbar_review\v3_contact.jpg` |
| 自动标签（v2 产生的 train/val） | `C:\Users\Jesse\Desktop\20261230_lab\labels_bright_20261231\` |
| 已作废 16 ms 视频 | `20261231_a.avi`, `20261231b.avi`（未入训） |
