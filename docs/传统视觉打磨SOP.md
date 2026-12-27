# 传统视觉“打磨”到底在做什么

> 这篇文档只回答一个问题：**你每天具体要做什么？**
> 不讲大道理，只给动作、命令、指标和判断标准。

---

## 1. 一句话定义

**打磨传统视觉 = 用真实相机数据，找出“哪一帧、哪一步、为什么错”，然后按“标定 → 参数 → 代码”的顺序修，修完用同一批数据证明变好了。**

不是：

- 不是盯着 demo.avi 反复改阈值；
- 不是把参数调到“看起来能框住”；
- 不是一上来就改 EKF/上 YOLO；
- 不是只跑一次就结束。

是：

```text
采数据 → 跑基线 → 分类错误 → 改一个东西 → 跑同一批数据 → 对比 → 保留或回滚
```

---

## 2. 传统视觉有四个环节，分别看什么指标

| 环节 | 代码 | 你要回答的问题 | 指标 |
|---|---|---|---|
| 检测 | `Detector` | 灯条/装甲板有没有被找到？ | 检出率、误检数、漏检帧 |
| 解算 | `Solver` | 距离/角度准不准？ | PnP 距离 vs 卷尺、重投影 px |
| 跟踪 | `Tracker` | 会不会丢、会不会锁错？ | 跟踪率、丢失次数、关联跳变 |
| 瞄准 | `Aimer` | 提前量/开火判定对不对？ | fire 次数、命令角误差、离线命中 |

“打磨”就是把这 four 个环节逐项变好，不是笼统地“调视觉”。

---

## 3. 你具体要产出的东西

每次迭代准备四样东西：

1. **一段真实视频**：例如 `data/static_3m.avi`；
2. **真值**：3 m、5 m、角度、目标是否移动；
3. **一次基线运行结果**：检测率、平均重投影、平均距离、跟踪率、fire；
4. **一条结论**：这次是“参数问题/标定问题/代码问题”，下次改哪一个。

没有真值，就只能看“框住没框住”，不能算“准不准”。

---

## 4. 第一轮：先不要改代码，只采数据和测基线

### 4.1 采集数据

没有装甲板实物时，先用 [assets/targets/README.md](../assets/targets/README.md) 里的打印/SVG/HTML 目标：

- 小目标：灯条中心距 135 mm，灯条高 56 mm；
- 大目标：中心距 230 mm；
- 打印必须选“实际大小/100%”，显示必须用尺子调 scale 量准；
- 尺寸不一致时，把 `solver.small_armor_width` / `lightbar_length` 改成你目标的实际尺寸，否则 PnP 距离一定偏。

用 VM/Windows MVS 录：

| 文件名 | 内容 | 真值 |
|---|---|---|
| `static_2m.avi` | 靶在正前方 2 m，静止 | 卷尺 2.00 m |
| `static_3m.avi` | 3 m，静止 | 3.00 m |
| `static_5m.avi` | 5 m，静止 | 5.00 m |
| `moving.avi` | 目标横向/纵向移动 | 速度/轨迹尽量记录 |
| `negative.avi` | 没有装甲板的场景 | 0 个目标 |

要求：

- 锁曝光/增益/焦距；
- 记录当天曝光值、增益、距离、目标尺寸；
- 每个视频 300 帧左右；
- 步兵/哨兵同规格相机，一份数据可以共用；外参后面分开。

#### 没有 VM/NUC 时：直接用 Windows MVS 录制

这是目前最省事的采数据方式，**不需要在开发机装 MVS SDK，也不需要 USB 直通**：

1. Windows 装 MVS 客户端，接相机；
2. 设置 `1440x1080`、`BayerRG8`（或 MVS 推荐的彩色格式）、手动曝光/增益；
3. 打开 MVS 的录像/抓图功能（不同版本在“设置/录像抓图”或预览窗口的录像按钮），格式选 **AVI**、品质选最高/最佳；
4. 录 2/3/5 m 静止、moving、negative；
5. 录像默认通常在 MVS 的 `Data` 目录（以你的版本为准），拷到 `~/YC_vision/data/`；
6. 用 `detector_video_test` / `auto_aim_offline_test` 验证 OpenCV 能读、颜色/分辨率正确。

注意：

- MVS 录像可能丢帧/压缩，实际帧率看文件信息，不要假设一定 120 fps；
- 录像用于检测/PnP/跟踪调参没问题，但不适合用来标定“端到端延迟”；
- 如果 OpenCV 打不开 MVS 的 AVI，改用 MVS 的“连续抓图/PNG 序列”，或转成 MJPG AVI；
- 录完先跑一遍工具，确认 `total_frames`、分辨率、颜色正常，再开始标定/调参；
- **相机倒置安装时**：MVS 客户端直接录下的是原始倒置画面，回放时要在
  `detector_video_test` / `auto_aim_offline_test` / `visualize_video` 命令后加 `--rotate-180`；
  `camera_record_test` 录的视频已经由 `io::Camera` 翻正，**不要**加该参数。详见 README
  「相机倒置安装（`camera.rotate_180`）」。MVS 抓的 PNG 若用于内参标定，给
  `calibrate_camera.py` 加 `--input-inverted`。

官方功能说明：[海康 MVS 客户端（含实时预览、图片截取、录像存储）](https://www.hikrobotics.com/cn/machinevision/service/download/?map%5Bmodule%3A%5B0%5D%5D)

### 4.2 跑基线

```bash
./build/detector_video_test configs/infantry_hik.yaml data/static_3m.avi 300
./build/auto_aim_offline_test configs/infantry_hik.yaml data/static_3m.avi 300
# 旋转/动态目标看 11D/EKF/命令时按视频帧率生成时间戳并 paced（默认 realtime 会放大角速度/速度）
./build/auto_aim_offline_test configs/sentry_test.yaml data/rotating.avi 1200 --fixed-fps=40 --paced
# 逐帧看每块装甲板：类型/ratio/灯条像素长度/距离/重投影
./build/detector_video_test configs/infantry_hik.yaml data/static_3m.avi 300 --verbose
```

> 旋转靶车/多板目标的根因分析与 11D 验收方法见 [整车11维模型与旋转目标跟踪](<整车11维模型与旋转目标跟踪.md>)。

把输出抄到表里：

| 日期 | 视频 | 真值距离 | 检出率 | 平均重投影 | 平均 PnP 距离 | 偏差 | 跟踪率 | fire | 备注 |
|---|---|---|---|---|---|---|---|---|---|
| 11-30 | static_3m | 3.00 m |  |  |  |  |  |  |  |

**偏差 = 平均 PnP 距离 - 卷尺真值**。这比“框得准不准”重要。

### 4.3 一个真实例子：手机屏幕 + 桌面杂物

`data/test.avi` 是一段手机屏幕显示装甲图案的录像，桌面还有装订环/反光。第一次跑：

```text
detection_rate=96.3% avg_distance=10.45m avg_reproj=0.02px
```

看起来很好，但 `--verbose` 显示：

```text
frame=1 type=BIG ratio=4.31 bars=9.0/9.0 wpx=38.8 center=(1374,418) dist=10.45m reproj=0.02px
```

检测到的不是手机上的装甲图案，而是**画面右侧笔记本装订环的两条小反光**：

- 两条 9 px 的小灯条，中心距 38.8 px，ratio 4.31 → 被当成 BIG；
- 用 230 mm 大板模型解算，得到 10.45 m；
- 4 个点很小且干净，重投影只有 0.02 px。

把阈值从 150 降到 100 后，手机屏幕上的目标被检出：

```text
type=small bars=184/189px center≈(716,535) dist=0.49m reproj≈2.1px
```

但同时还有右侧反光：

```text
type=small bars=16px center≈(1375,420) dist=6.21m
```

再设置 `min_lightbar_area: 60`（过滤小面积反光）后：

```text
detection_rate=100% armors=301 solved=301 avg_distance=0.49m avg_reproj=2.26px
```

只剩下手机目标，距离 0.49 m，和实际距离量级一致。

这个例子说明“打磨”不是看平均距离：
1. 先怀疑数据/目标是否有效；
2. 用 `--verbose` 看每块装甲板的类型/灯条像素/位置；
3. 调阈值让真目标出现；
4. 加面积/几何过滤去掉反光；
5. 用同一段视频重跑对比。

但注意：手机屏幕不是真实反光装甲板，0.49 m 只能说明链路通了，**不能拿它做最终测距/标定**。

### 4.4 分类错误

跑完先不要改参数，先看视频/调试画面，把错误归类：

- 灯条直接没检测到；
- 检测到灯条但没配对成装甲板；
- 配对成装甲板但大小板判错；
- 检测/PnP 都对，但距离偏差大；
- 跟踪丢/锁错；
- 命令角对但 fire 不触发。

每类错误对应不同的下一步。

---

## 5. 诊断表：看到什么现象，先改什么

| 现象 | 最可能原因 | 先改什么 | 代码位置 |
|---|---|---|---|
| 灯条漏检 | 阈值/曝光/最短长度 | `detector.threshold`、`min_lightbar_length` | yaml |
| 灯条误检（反光/方框） | 阈值太低、几何太松、小高光 | 提高 threshold、收紧 ratio/角度、`min_lightbar_area` | yaml |
| 灯条总是断成两截 | 过曝/欠曝/反光 | 锁曝光、降低增益；形态学 | yaml，必要时 `detector.cpp` |
| 左右灯条不配对 | 配对阈值/颜色 | `min/max_armor_ratio`、`max_side_ratio`、`max_rectangular_error` | yaml |
| 大小板判错 | 距离/比例阈值 | `big_armor_ratio`、装甲板尺寸 | yaml + `solver` |
| 距离整体偏大/偏小 | 内参/外参/装甲板尺寸 | 重新标定；核对尺寸 | `transform.*`、`solver.*` |
| 距离抖动大 | 角点噪声/重投影阈值 | 先调 `refine_pnp`、`max_reprojection_error_px`；再考虑角点精修 | yaml + `solver.cpp` |
| PnP 跳变/错误解 | 平面姿态歧义 | 双解选择/时间连续性（改代码） | `solver.cpp` |
| 跟踪丢 | 关联半径/帧率/检测不稳 | `association_radius`、`max_temp_lost_count`、`min_detect_count` | yaml |
| 换板后跳 | 6 维匀速模型 | 先记录，后续升级整车模型（改代码） | `target.cpp`、`tracker.cpp` |
| fire 不触发 | 容差/延迟/目标本帧无效 | 看 `--log-level=debug`，调 `aimer` | yaml |
| 低速/高速都不准 | 延迟/弹道 | 标 `aim_delay`、弹速、offset | yaml |

---

## 6. 什么时候才需要改代码？

**参数和标定解决不了、且错误是系统性的**，才改代码。典型触发条件：

1. 阈值随光照变化，每次都要重调 → 自适应阈值/形态学/多阈值；
2. 远距离灯条角点抖动明显 → PCA/边缘拟合/亚像素精修（`detector.cpp`）；
3. PnP 距离反复跳变，重投影却很小 → 平面双解/连续性选解、yaw 重投影优化（`solver.cpp`）；
4. 目标一换板 EKF 就乱 → 整车旋转/装甲切换模型（`target.cpp`/`tracker.cpp`；哨兵 3v3 已于 2026-12-27 实现 11 维环模型，见新文档）；
5. 动态目标预测总滞后 → 运动模型/延迟补偿（`target.cpp`/`aimer.cpp`）；
6. 哨兵底盘旋转时世界系漂 → IMU 安装/时间同步（`transform.cpp`/`io/imu.cpp`）。

改代码前先写：

- 哪段视频、哪一帧、什么现象；
- 当前指标；
- 期望指标；
- 改完后用同一段视频对比。

---

## 7. 你这一周的具体动作

### Day 1：把相机跑起来

- VM 装 MVS 5.x，USB3 直通；
- MVS 客户端预览 1440×1080 BayerRG8；
- 编译仓库；
- 录一段 `static_3m.avi`，确认能跑 `detector_video_test`。

### Day 2：录基线数据

- 2/3/5 m 静止各 300 帧；
- 一段 moving；
- 一段 negative；
- 记录曝光/增益/距离。

### Day 3：填基线表

- 跑 `detector_video_test` / `auto_aim_offline_test`；
- 记录检出率、重投影、平均距离、偏差、跟踪率、fire；
- 看 `--display` 或逐帧 debug，归类错误；也可以生成浏览器可视化页面：

```bash
./build/visualize_video build/debug.yaml data/static_3m.avi 300 \
  --out visualization/static_3m --video visualization/static_3m/annotated.mp4
```

### Day 4：只调参数

- 一次只改一个参数；
- 用同一段视频对比；
- 保留改前/改后表；变差就回滚。

### Day 5：只调标定

- 打印棋盘格，标内参/畸变；
- 用卷尺验证 2/3/5 m 距离；
- 如果偏差是系统性的，优先标定，不要调 EKF。

### Day 6：处理一个系统性错误

- 从第 6 节挑一个代码问题；
- 改一个点，写测试/对比；
- 不改多个模块。

### Day 7：复盘

- 哪类错误最多；
- 哪些参数有效；
- 哪些必须改代码；
- 下一周继续。

---

## 8. 第一轮验收标准（建议）

| 指标 | 第一轮目标 |
|---|---|
| 静止 2/3/5 m 检出率 | ≥ 95% |
| 误检（negative 视频） | 尽量 0；至少不持续锁定 |
| PnP 距离相对误差 | ≤ 2%（有标定后） |
| 平均重投影 | ≤ 1~2 px（真实图像） |
| 跟踪率 | ≥ 95% |
| 参数改动 | 每次只改一个，且有改前/改后记录 |

达不到就继续分析，不要直接上 YOLO/EKF 大改。

---

## 9. 你不需要现在做的事

- 不需要 NUC：VM 就能采数据、调检测/PnP/跟踪；
- 不需要云台/IMU：先 `gimbal.mock: true`、`imu.name: mock`；
- 不需要先上 YOLO：传统视觉还没调到上限；
- 不需要一次改完：一次只改一个变量。

---

## 10. 一句话总结

**“打磨传统视觉”就是：用真实视频和卷尺真值，先测出检测/PnP/跟踪/瞄准的基线，再按“标定 → 参数 → 代码”的顺序，一次只改一个东西，用同一批数据证明它变好了。**

配套文档：

- [代码阅读指南](代码阅读指南.md)
- [待改进与精度提升](待改进与精度提升.md)
- [VM 相机开发环境](VM相机开发环境.md)
- [MVS SDK 安装指南](MVS_SDK安装指南.md)
