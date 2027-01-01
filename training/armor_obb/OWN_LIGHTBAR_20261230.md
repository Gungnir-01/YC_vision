# 2026-12-30 自采数据：灯条 OBB 自动标注 + 小装甲板 v2 训练

> 用途：**完整形态考核**，只训练小装甲板，不要求大板/正式板；现有 128 mm 自制靶数据
> 全部合并使用。模型保留 4 类接口但只有 `blue_small`/`red_small` 标签，`blue_big`/
> `red_big` 未训练。**不是正式比赛/独立场次验收模型。**

## 1. 关键发现：OBB 应标灯条矩形，不是整块大暗板

原来的 117 张人工标注是 2 类 + 5 列 **整块暗板 AABB**（`blue_armour`/`red_armour`）。
但本仓库实际部署链路要求：

- C++ `Solver` 的 3D 模型由 `lightbar_length=0.056 m`、`small_armor_width=0.135 m`
  生成（`tasks/auto_aim/solver.cpp`），YOLO 输出的 `armor.points` 被直接作为灯条矩形角点；
- 公开 qdu/rmcv OBB 标签的宽高比中位数约 **2.0**，也是灯条矩形；
- 自制 128 mm 靶的大暗板高度远大于 56 mm 灯条；整板框训练后 PnP 会把暗板高度当灯条
  长度，距离/姿态会错。

因此本次不改原标注，而是保留原 AABB 的“实例/颜色/位置”，在框内自动拟合两根灯条，
生成**灯条外接矩形** 9 列 OBB。

- 脚本：`training/armor_obb/auto_annotate_lightbar.py`
- 源数据：117 图 / 298 个整板 AABB（146 蓝、152 红；1 张负样本）
- 输出：`~/yc_vision_train/datasets/own_20261230_lightbar`
  - 9 列 YOLO-OBB；`blue_small=0`、`red_small=2`；big 类为空
  - 285 个输出框：`two_bars` 177、`one_bar` 108（回退估计）、`one_bar_out_of_frame`
    12（跳过）、`no_bars` 1（跳过）
  - 1 张图（`armor_0038`，仅左边缘残缺板）整体跳过
  - train 94 图 / 235 框（蓝 112、红 123，含 1 张负样本）；val 22 图 / 50 框
    （蓝 28、红 22）
  - 同 session 按颜色分层随机划分；指标偏乐观，不是独立场次 hold-out
- Windows 侧已放：
  - `C:\Users\Jesse\Desktop\20261230_lab\labels_lightbar\{train,val}\*.txt` + `classes.txt`
  - `C:\Users\Jesse\Desktop\20261230_lab\auto_lightbar_review\contact_sheet.jpg`
    （绿/红细框=原整板 AABB；青/黄粗框=自动灯条 OBB）
  - `auto_lightbar_review\own_lightbar_best.pt`
  - 原始 `labels/` 和 `images/` 未修改
- 复核重点：**`one_bar`（侧面/近乎侧对）是估计值**，看 contact sheet；如果某些边板
  不需要，可删除对应框；`two_bars`（正面/双灯条）是可靠情况。

## 2. 训练

- 初始化：`--init-weights runs/public_pretrain/rmcv_4class_960_e40/weights/best.pt`
  （日志 `Transferred 495/495 items`；新 run，不是 `--resume`）
- 设置：`--imgsz 960 --epochs 40 --batch 8 --device 0 --workers 4 --seed 0 --patience 15 --close-mosaic 10 --cache ram`
- 训练机：RTX 4060 Laptop 8 GB；实际 32 epochs 早停（patience 15），best epoch 17；
  训练约 1.2 分钟
- 输出：`~/yc_vision_train/runs/own_lightbar/lightbar_960_e40b/`
  - `weights/best.pt`（sha256 前缀 `fc0b24b22c62fcd5ac5a93be`）
  - 日志：`~/yc_vision_train/runs/own_lightbar/launcher_b.log`
- 说明：第一次启动的 `lightbar_960_e40` 在 epoch 13 因 WSL tmux 会话中断而失败，
  已删除；之后在同 WSL 前景 SSH 会话中从头重跑 `lightbar_960_e40b` 成功。未使用
  `--resume` 续跑坏检查点。

### 验证（best.pt，22 图 / 50 实例，同 session）

| 类别 | 图片 | 实例 | P | R | mAP50 | mAP50-95 |
|---|---:|---:|---:|---:|---:|---:|
| all | 22 | 50 | 0.977 | 0.897 | **0.933** | **0.633** |
| blue_small | 13 | 28 | 0.959 | 0.840 | 0.915 | 0.605 |
| red_small | 11 | 22 | 0.995 | 0.955 | 0.950 | 0.662 |

（best epoch 17 时 results.csv 为 P 0.9758 / R 0.8951 / mAP50 0.9326 / mAP50-95 0.6382；
最终对 best.pt 的验证为 P 0.977 / R 0.897 / mAP50 0.933 / mAP50-95 0.633。）

与整板 pilot（`pilot_aabb_960_e40`，mAP50 0.920 / mAP50-95 0.530）相比，灯条 OBB
的几何更符合部署链路，mAP50-95 提高约 0.10。两组标签几何不同，不能直接当成同一
任务的严格对比；pilot 的全板模型不用于 PnP。

## 3. 仍需注意

1. **one_bar 108 框是回退估计**：侧面/近侧对板；contact sheet 需抽查。
2. **同 session val**：指标偏乐观；完整形态考核若要求独立验收，应另采一场 hold-out。
3. **曝光**：数据为 16 ms / 12 dB；当前 `sentry_hik_yolo.yaml` 是 5 ms / 10 dB（强光）。
   若考核在当前室内，部署相机应改为 16 ms / 12 dB；若在强光场地，需补强光数据。
4. **尺寸**：自制板灯条中心距实测 128 mm，当前部署 `small_armor_width=0.135`；如果
   考核用这套靶且看 PnP 距离，建议考核配置用 0.128（bench 报告）；新正式板若为
   135 mm 则保持 0.135。
5. **big 类**：无样本/无测试；模型输出 4 类接口，但不要依赖 big 类。
6. 目标仍是 128 mm 自制小板；正式比赛/新正式板需重新采标和验收。

## 4. 后续补充数据

可以继续用同一个逻辑迭代：

- 新数据如果仍是整板 AABB：把新 session 放到新的 `own_<date>_raw`，用
  `auto_annotate_lightbar.py` 生成灯条标签；再合并 v1+v2 重新训练。
- 新数据如果已经是正确灯条 OBB：直接走正常 9 列数据集路径。
- 新 run 用 `--init-weights ~/yc_vision_train/runs/own_lightbar/lightbar_960_e40b/weights/best.pt`；
  **不要用 `--resume` 换数据/换标注**；旧 train 继续参与，旧 val 不训练，新场次留 hold-out。
- 公开预训练 `best.pt` 保留作 big 类/退化回退；当前 v2 的 big 类没有训练过。

## 5. 路径速查

| 项目 | 路径 |
|---|---|
| 原始标注（Windows） | `C:\Users\Jesse\Desktop\20261230_lab` |
| WSL 原始快照 | `~/yc_vision_train/datasets/own_20261230_raw` |
| 灯条数据集 | `~/yc_vision_train/datasets/own_20261230_lightbar` |
| 自动标注脚本 | `training/armor_obb/auto_annotate_lightbar.py` |
| v2 训练输出 | `~/yc_vision_train/runs/own_lightbar/lightbar_960_e40b` |
| v2 best.pt | `.../weights/best.pt`（Windows 副本见 auto_lightbar_review） |
| 复核 contact sheet | `C:\Users\Jesse\Desktop\20261230_lab\auto_lightbar_review\contact_sheet.jpg` |

尚未导出 ONNX/OpenVINO，也未部署到 NUC；需要时再做 768/960 导出与 NUC C++ 验收。
