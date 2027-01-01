# 2026-12-31 亮场续训 v4：b 训练、c 独立留出

> 用途：完整形态考核、只训练小装甲板。**v4 是当前候选模型**；v3 保留作对照/回退。
> 不是正式比赛/人工独立场次验收模型。

## 1. 新拍的两段亮场视频

- `20261231_bright_b.avi`：60 s、40 fps、1440×1080、**3 ms / 10 dB**；均值 31–48；
  目标很近、正面大板占画面明显比例；红/蓝板、人手可见。
- `20261231_bright_c.avi`：60 s、40 fps、3 ms / 10 dB；均值 37–46；目标中等距离，
  4 块红/蓝板同时可见，人手在旁。
- 两段都明显好于此前 16 ms 过曝视频（均值 221，已作废、未入训）。

## 2. 先用 v3 独立检测（b、c 均未参与 v3 训练）

| 视频 | 采样帧 | v3 保留 | v3 框数 | v3 平均置信度 | v3 检测率 |
|---|---:|---:|---:|---:|---:|
| bright_b | 300 | 133（train 107/val 26） | 143 | 0.692 | 44.3% |
| bright_c | 300 | 240（train 194/val 46） | 396 | 0.758 | **80.0%** |

v3 对 c 的 80% 是真正的独立视频检出；b 的 44% 较低（目标很近/正面大板占满，且
b 里有较多重复/遮挡帧）。contact sheet 中 c 的框在灯条上，b 有侧板/前板框；b 的
检测仍不完整。

## 3. v4 训练：b 入训，c 完全不参与

- 训练数据：`own_20261231_v4` = v3 数据集（旧 v2 暗室 + 12/31 bright_a）+ 用 v3
  自动标注的 **bright_b**（train 107/val 26）
  - 合并后：train **237 图 / 384 框**（蓝 126、红 258）；val **54 图 / 87 框**
    （蓝 28、红 59）
  - **bright_c 整段未进入训练/val**；只作为独立测试
- 初始化：v3 `lightbar_v3_960_e40/weights/best.pt`（`--init-weights`，不是 resume）
- `--imgsz 960 --epochs 40 --batch 8 --device 0 --workers 4 --seed 0 --patience 15 --close-mosaic 10 --cache ram`
- 40 epochs，约 2.8 分钟；**best epoch 28**
- 输出：`~/yc_vision_train/runs/own_lightbar/lightbar_v4_960_e40/weights/best.pt`
  - Windows 副本：`C:\Users\Jesse\Desktop\20261230_lab\auto_lightbar_review\own_lightbar_v4_best.pt`
- 验证（best.pt，合并 val 54 图 / 87 实例；含旧 22 + bright_a 6 + b 26，全部用
  v2/v3 自动标签，指标乐观）：

| 类别 | P | R | mAP50 | mAP50-95 |
|---|---:|---:|---:|---:|
| all | 0.933 | 0.990 | **0.981** | **0.743** |
| blue_small | 0.933 | 0.996 | 0.969 | 0.673 |
| red_small | 0.934 | 0.983 | 0.994 | 0.812 |

（best epoch 28 results.csv：P 0.9334 / R 0.9894 / mAP50 0.9811 / mAP50-95 0.7408。）

## 4. v4 在独立留出 c 上的检测

用 v4 对 **完全未参与训练的 bright_c** 做相同 5 fps 采样推理：

| 模型 | 保留帧 | 框数 | 平均置信度 | c 检测率 |
|---|---:|---:|---:|---:|
| v3 | 240 / 300 | 396 | 0.758 | 80.0% |
| **v4** | **291 / 300** | **517** | **0.825** | **97.0%** |

- v4 在 c 上几乎每帧都检出，2–4 个框/帧，覆盖正面和侧面红/蓝板；contact sheet
  未见明显把地面反光/人手当装甲的框。
- **注意**：97.0% 是“至少一个框”的帧检出率，不是 mAP/精度；c 没有人工 GT，框的
  质量只做了 contact sheet 目视抽查。c 的 3 个无检测帧、6 个近重复帧未计入。
- b 已入训，c 未入训，因此 c 是独立场次；但 c 的 80%→97% 提升也不代表所有新场景。

## 5. 限制与下一步

1. v4 训练中的新亮场数据：bright_a 36 帧 + bright_b 107 帧；c 完全留出。亮场数据仍
   较少，且自动标签来自 v2/v3，不是人工精标；c 无人工 GT。
2. 完整形态考核如启用 v4：相机必须用 **3 ms / 10 dB**（当前 `sentry_hik_yolo.yaml`
   仍是 5 ms / 10 dB）；v4 尚未导出 ONNX/OpenVINO、未部署 NUC。
3. v4 仍是 4 类头、big 类未训练；128 mm 自制板看 PnP 距离时建议
   `small_armor_width=0.128`（当前 0.135）。
4. 若还要提升：把 c 也加入训练（现在 c 是独立测试，加入后需再留一段新视频做独立
   验收）；或直接以 v4 做 NUC 实车/考核验证，记录漏检/误检/测距。
5. 文件：c 的自动预测/contact sheet 在 `auto_lightbar_review\v4_c_contact.jpg`；
   v4 权重见上；训练数据 `~/yc_vision_train/datasets/own_20261231_v4`。旧 v2/v3
   保留作回退。

## 6. 路径速查

| 项目 | 路径 |
|---|---|
| 新视频 b / c | `data/dataset/videos/20261231_bright_b.avi`、`..._c.avi` |
| v4 训练数据 | `~/yc_vision_train/datasets/own_20261231_v4` |
| v4 训练输出 | `~/yc_vision_train/runs/own_lightbar/lightbar_v4_960_e40` |
| v4 best.pt | `.../weights/best.pt`（Windows 副本见上） |
| c 独立检测 contact sheet | `C:\Users\Jesse\Desktop\20261230_lab\auto_lightbar_review\v4_c_contact.jpg` |
| c 独立检测统计 | `...\auto_lightbar_review\v4_c_stats.json` |
| 旧 v3 报告 | [OWN_BRIGHT_20261231.md](OWN_BRIGHT_20261231.md) |
