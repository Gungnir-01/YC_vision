# YC_vision

RoboMaster 第一年视觉系统（步兵 + 哨兵共用一套代码）。

本仓库按照工作区 `开发文档.md` 落地同济 SuperPower 四层架构，并完成 **Step 1 骨架 + 阶段一传统二值化视觉自瞄闭环**。默认使用 Mock 相机 / 串口 / IMU，无需硬件即可运行；真实 USB 相机、**海康 MV-CS016-10UC 工业相机**、串口和达妙/下位机 IMU 代码已接入，切换 yaml 即可。哨兵下位机 **WDU-Y-Crane-Sentry** 的 Seasky 串口与 C 板 EKF 姿态接口已接入（步兵仍用同济 SP 协议）。

> 文档索引：
> - [WDU 哨兵上下位机联调](<docs/WDU哨兵上下位机联调.md>)：Seasky 帧格式、模式/角度映射、SWB 控制权、安全边界与上电步骤
> - [相机内参标定](<docs/相机内参标定.md>)：ChArUco 打印板、采图、标定、验收与写入 config 的完整流程
> - [相机外参标定](<docs/相机外参标定.md>)：机械量 `t` + ChArUco 手眼标定 `R_camera2gimbal`/`t_camera2gimbal`、`R_gimbal2imubody` 与验收
> - [传统视觉打磨 SOP](<docs/传统视觉打磨SOP.md>)：每天具体做什么、怎么判断变好了
> - [无相机阶段行动清单](<docs/无相机阶段行动清单.md>)：相机接不上时，怎样继续提升赛场竞争力
> - [代码阅读指南](<docs/代码阅读指南.md>)：按顺序理解检测/解算/跟踪/瞄准
> - [弹道模型与空气阻力](<docs/弹道模型与空气阻力.md>)：线性阻力公式、k 标定、测试与后续升级
> - [待改进与精度提升](<docs/待改进与精度提升.md>)：量化指标、P0/P1/P2 路线
> - [整车 11 维模型与旋转目标跟踪](<docs/整车11维模型与旋转目标跟踪.md>)：哨兵 3v3 旋转靶车 yaw 反向偏转的根因、11 维模型/法向约定/关联/EKF/temp_lost 安全、离线验收与实车步骤
> - [MVS SDK 安装指南](<docs/MVS_SDK安装指南.md>)：海康相机环境从零安装与排查
> - [VM 相机开发环境](<docs/VM相机开发环境.md>)：暂时没有比赛上位机时，用 VMware Ubuntu 24.04 临时接相机采数据
> - [YOLO 装甲板检测插件](<docs/YOLO插件训练与部署.md>)：MobileNetV3-Small + YOLOv8-OBB、训练/导出、OpenVINO 部署与低照度相机配置
> - [公开数据预训练记录](<training/armor_obb/PRETRAIN_RMCV.md>)：rmcv/armor 的许可、四类映射、数据划分与预训练结果

---

## 1. 快速开始

环境要求（开发机 WSL 已核验；比赛上位机为 NUC 原生 Ubuntu，相机直连）：

| 项目 | 当前机器实测 | 代码要求 |
|---|---|---|
| 系统 | Ubuntu 24.04.5 LTS (noble), x86_64 / WSL2 | Linux / WSL2 |
| 编译器 | GCC 13.3.0 | GCC ≥ 9（C++17） |
| CMake | 3.28.3 | ≥ 3.16 |
| OpenCV | 4.6.0（FFMPEG=YES, GUI=QT5） | ≥ 4.5 |
| Eigen / yaml-cpp / fmt / spdlog | 未安装开发头文件 | **本方案不依赖** |
| 海康 MVS SDK | 5.1.1（SDK 4.9.0.3），`/opt/MVS` | 哨兵 MV-CS016-10UC 实车需要；可选 |
| OpenVINO runtime | 2026.5.1（用户级 venv：`~/yc_vision_deps`） | **可选**；YOLO 检测后端需要（CPU 推理），传统后端不依赖 |
| 相机 / 串口设备 | 比赛上位机（NUC 原生 Ubuntu）已就绪，海康 MV-CS016-10UC 直连；开发机 WSL 无相机、无串口 | 默认 Mock |

```bash
cd ~/YC_vision
./scripts/check_env.sh              # 环境自检，应输出 RESULT: PASS

cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"

ctest --test-dir build --output-on-failure

# 无硬件跑通全链路
./build/infantry_main configs/infantry.yaml --frames=600
./build/sentry_main  configs/sentry.yaml  --frames=600

# 查看编译时版本信息
./build/infantry_main --version
```

启用可选的 YOLO-OBB 检测后端（需要 OpenVINO；没有模型文件时不要选 `backend: yolo`）：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DYC_WITH_OPENVINO=ON \
  -DOpenVINO_DIR=/home/saobing/yc_vision_deps/venv/lib/python3.12/site-packages/openvino/cmake
cmake --build build -j"$(nproc)"
```

> 默认构建不依赖 OpenVINO。部署 YOLO 时请用上面的参数重新配置；模型训练与导出见 [YOLO 装甲板检测插件](<docs/YOLO插件训练与部署.md>)。

### VS Code 的 include 爆红怎么修

C/C++ 扩展（IntelliSense）**不读 CMakeLists.txt**，必须读编译数据库。仓库已经提供正确的 `.vscode/` 配置：

- `.vscode/c_cpp_properties.json` 指定 `compileCommands: build/compile_commands.json`；
- `.vscode/settings.json` 只保留 `C_Cpp.default.*` 等合法设置。

之前如果 include 爆红，常见原因是：

1. 把 `"configurations"` 写进了 `.vscode/settings.json`（这是无效位置，cpptools 不读），应该放在 `.vscode/c_cpp_properties.json`；
2. 没有先运行 CMake 配置，`build/compile_commands.json` 不存在；
3. VS Code 打开的是 `/home/jesse` 而不是 `/home/jesse/YC_vision`，导致 `${workspaceFolder}` 不对。
4. VS Code 连的是 Windows 本地而不是 WSL 远程；`/usr/include/opencv4` 和 g++ 只在 WSL 里，需 `Remote-WSL: Reopen Folder in WSL`。

修复步骤：

```bash
cd ~/YC_vision
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

然后在 VS Code 中打开 **~/YC_vision 文件夹**，执行 `Ctrl+Shift+P` → `C/C++: Reset IntelliSense Database`，必要时 `Developer: Reload Window`。如果使用 clangd，仓库根目录的 `.clangd` 也已指向 `build`。

确认 VS Code 右下角 C/C++ 配置选择的是 **Linux**（对应 `.vscode/c_cpp_properties.json` 里的 `name: "Linux"`），而不是 Windows/Mac 配置。

> 如果安装了海康 MVS SDK，重新跑一次 `cmake` 后，`compile_commands.json` 会自动带上 `/opt/MVS/include`，`MvCameraControl.h` 也不会爆红。

当前 Mock/离线基线：

| 测试 | 结果 |
|---|---|
| `unit_test` | PASS（YAML/format/数学/四元数/EKF/真空+阻力弹道/CRC（含 WDU CRC8/CRC16-Modbus）/Transform/版本/配置） |
| `yolo_obb_test` | PASS（letterbox、OBB 解码、类别无关 NMS、四角点顺序、类别映射） |
| `wdu_sentry_link_test` | PASS（下位机固定基准帧编解码/流解析/模式映射/姿态转换与插值/伪终端收发与断链超时） |
| `pipeline_test` 120 帧 | 检出率 100%，重投影 0.104 px，PnP 相对距离误差 0.36%，第 2 帧锁定，fire 正常触发（目标靠近中心时） |
| `infantry_mock` 300 帧 | PASS |
| `sentry_mock` 300 帧 | PASS |
| 同济 `demo.avi` 200 帧 | 检出率 92.5%，约 200 fps，平均重投影 3.17 px，平均距离 1.21 m |

> 以上是合成图/离线视频基线，**不代表实车命中率**。实车精度验证方法见改进文档。

---

## 2. 目录与四层架构

```text
src/                   应用层： infantry_main.cpp / sentry_main.cpp / aim_view.*（实时调试窗口）
tasks/auto_aim/        功能层： 识别器/分类器/估计器/决策器/坐标变换器
  armor.*              灯条、装甲板数据结构
  classifier.*         传统后端的红蓝颜色判断
  detector.*           检测门面：detector.backend = traditional | yolo
  traditional_detector.* 传统二值化检测：灯条 -> 配对装甲板
  yolo_detector.*      OpenVINO YOLO-OBB 检测插件（MNV3-Small 主干）
  yolo_obb.*           letterbox、OBB 解码、NMS、四角点排序
  solver.*             solvePnP + 重投影误差 + 相机/云台/世界坐标；小车/大板位姿候选 + 板外法向 yaw
  transform.*          坐标变换（步兵云台角 / 哨兵 IMU 四元数）
  target.*             世界系 6 维单板 EKF（cv6，1v1/回退）+ 11 维整车模型（vehicle，3v3）
  tracker.*            1v1 单目标状态机 + 3v3 多目标轨迹/优先级选目标；3v3 可切 vehicle 整车环关联
  aimer.*              决策器：提前量、线性阻力弹道、开火判定；temp_lost 提前量保护
io/                    硬件抽象层
  camera.*             采集线程 + 丢旧留新队列
  mock_camera.*        合成装甲板画面
  usb_camera.*         OpenCV V4L2 相机
  hikrobot_camera.*    海康 USB3 工业相机（MVS SDK，MV-CS016-10UC）
  serial.*             POSIX termios 串口
  gimbal.*             SP / WDU Seasky 双协议 + CRC + Mock
  wdu_sentry_protocol.* WDU 哨兵 Seasky 编解码与流式解析
  imu.*                Mock / 达妙 DM IMU / 下位机 Seasky IMU + 时间插值
tools/                 工具层
  yaml.*               轻量 YAML 子集解析器
  format.*             C++17 {} 格式化
  logger.*             控制台 + 文件日志
  math_tools.*         四元数、欧拉角、球坐标
  extended_kalman_filter.*
  trajectory.*         线性空气阻力/真空统一弹道
  crc.*                CRC16（同济 SP）/ CRC8 + CRC16-Modbus（WDU Seasky）
  thread_safe_queue.hpp
  runtime.*            OpenCV 线程数等运行期配置
  img_tools.* / exiter.* / version.*
  camera_orientation.* 相机倒置 180° 画面翻转 + 内参/畸变换算
tools/calibration/     相机内参标定：make_charuco_board.py / calibrate_camera.py
training/armor_obb/    YOLO-OBB 训练套件（MNV3-Small 模型定义 / train / export / 数据检查 / 公开数据转换；仅训练机需要 PyTorch）
configs/               infantry.yaml / infantry_hik.yaml / sentry.yaml / sentry_hik.yaml / sentry_hik_yolo.yaml
docs/                  相机内参标定 / 相机外参标定 / 打磨 SOP / 无相机行动 / 代码阅读 / 精度提升 / MVS SDK / VM 相机环境 / WDU 联调 / YOLO 插件
tests/                 unit_test / solver_pose_test / pipeline_test / camera_rotate_180_test / wdu_sentry_link_test / detector_video_test / yolo_obb_test / auto_aim_offline_test / camera_record_test / camera_snapshot_test / visualize_video
docs/                  精度提升与待改进文档
scripts/check_env.sh   环境检查
.vscode/               VS Code C/C++ IntelliSense 配置
.clangd                clangd 编译数据库配置
```

### 数据流

```text
相机采集线程 ──(容量 2，丢旧留新)──> 主循环
  帧 + 时间戳（camera.rotate_180=true 时在这里先旋转 180°，见「相机倒置安装」）
    → Detector（traditional: 灰度/二值化/灯条配对；yolo: OpenVINO OBB）→ list<Armor>
    → Solver:  IPPE + refineLM → 相机系→云台系→世界系
    → Tracker: 敌方颜色过滤、关联、EKF 状态机 → list<Target>
    → Aimer:   预测+线性阻力弹道+当前姿态 → Command(control/fire/yaw/pitch)
    → Gimbal:  按 gimbal.protocol 选择 SP 或 WDU Seasky 打包发送（Mock 记录）
```

---

## 3. 坐标系与角度约定

- **相机系**：OpenCV 约定，x 右、y 下、z 前。
- **云台系**：x 前、y 左、z 上。
- **世界系**：z 上；原点为云台旋转中心/机器人初始位置。静止目标在世界系中不动。
- **yaw**：左正（绕 +z 逆时针）；**pitch**：下正（命令与云台状态统一）。
- **弹道** `Trajectory::pitch`：抬头为正；命令 pitch 下正，所以 `pitch = -trajectory.pitch`（绝对模式）或取相对差值（相对模式）。`air_resistance_k` 是**参考环境**下的 `k_ref`（1/s，0=真空）；代码按当前 `air_temperature_c`、`air_pressure_kpa` 算干空气密度并修正为实际 `k_eff`，详见 [弹道模型与空气阻力](<docs/弹道模型与空气阻力.md>)。
- 哨兵：`R_gimbal2world = R_gimbal2imubody^T * R_imubody2world * R_gimbal2imubody`。
- 步兵：`R_gimbal2world = Rz(yaw) * Ry(pitch)`；没有 IMU，底盘旋转无法补偿，属于阶段二升级点。
- **任务视角**：哨兵在世界系做 EKF，再把预测点按当前姿态算成命令；步兵没有 IMU，用相对角度避免绝对角漂移。WDU 哨兵虽然在世界系预测，但下位机 `0x0001` 只接受相对增量，因此命令也用 relative。

### 串口协议

`gimbal.protocol` 选择下位机协议：`sp`（默认，步兵/同济电控）或 `seasky`（WDU-Y-Crane-Sentry 哨兵）。两种协议的帧格式、CRC 和角度语义完全不同，不能混用。

#### SP 协议（步兵）

小端、`#pragma pack(1)`，CRC16 覆盖除 `crc16` 外全部字节（算法：reflected poly 0x8408，init 0xFFFF）。

下位机 → 视觉 `GimbalToVision`：

| 字段 | 类型 | 说明 |
|---|---|---|
| head[2] | uint8 | `'S','P'` |
| mode | uint8 | 0 空闲 / 1 自瞄 / 2 小符 / 3 大符 |
| q[4] | float | IMU 四元数 wxyz（body→world） |
| yaw, yaw_vel | float | rad, rad/s |
| pitch, pitch_vel | float | rad, rad/s |
| bullet_speed | float | m/s |
| bullet_count | uint16 | 累计弹量 |
| crc16 | uint16 | 校验 |

视觉 → 下位机 `VisionToGimbal`：

| 字段 | 类型 | 说明 |
|---|---|---|
| head[2] | uint8 | `'S','P'` |
| mode | uint8 | 0 不控制 / 1 控制云台 / 2 控制并开火 |
| yaw, yaw_vel, yaw_acc | float | rad / rad/s / rad/s² |
| pitch, pitch_vel, pitch_acc | float | rad / rad/s / rad/s² |
| crc16 | uint16 | 校验 |

`gimbal.angle_mode`：
- `relative`（步兵默认，也是 WDU 哨兵的强制值）：yaw/pitch 为相对当前姿态的增量，下位机做 `当前角 + 命令`；下位机把收到的 yaw 叠加到 `YawTotalAngle`。
- `absolute`（仅 `protocol: sp`）：yaw/pitch 为世界系绝对角，下位机用 IMU 跟踪。`protocol: seasky` 配 `absolute` 会在构造 `Gimbal` 时直接报错。

> 以上是沿用的同济格式，**实车联调前必须与电控逐字段确认**帧头、波特率、CRC、角度符号和 mode 语义。

#### WDU Seasky 协议（哨兵）

`gimbal.protocol: seasky` 对接 `E:\rm\WDU-Y-Crane-Sentry` 的 USB VCP，帧格式是小端 Seasky：`0xA5 + data_length + CRC8`，数据段 `cmd_id + flags + float[]`，末尾 `CRC16`。**帧头 CRC8 是 SHT75（poly 0x31），整包 CRC16 是 Modbus（poly 0xA001），不是上面 SP 的 CCITT CRC16**。

- 上位机 → 下位机 `0x0001`（18 B）：`flags` 的 `bits[1:0]=fire_mode`、`bits[3:2]=target_state`；数据是 `pitch`（先）和 `yaw`（后）两个 float，单位为**度**，表示相对当前姿态的增量。当前下位机只用 yaw，pitch 和开火字段尚未执行。
- 下位机 → 上位机 `0x0002`（34 B）+ `0x0004`（14 B）连发，200 Hz：flags 用于连接状态，`bit[4]=ros_ctrl_active`、`bits[3:2]=work_mode`、`bits[15:8]=bullet_speed`；`ros_ctrl_active=0` 时一律 `IDLE`，为 1 时 `work_mode` 0/1/2 映射为 `AUTO_AIM`/`SMALL_BUFF`/`BIG_BUFF`（下位机编号与上位机不同，不能强转）。
- 控制权在下位机：SWA 是急停，SWB 下拨且 SWA 使能后下位机才上报接管；上位机没有“请求进入自瞄”的独立命令。无目标时上位机发 `target_state=0`，下位机会停在最后一个 Yaw 目标，**不会自动切回手动**。
- 下位机 `0x0002` 的 C 板 EKF 姿态（yaw/pitch/roll，200 Hz）可由 `imu.name: seasky` 直接作为哨兵 IMU，省去达妙 IMU 和一路串口。下位机 README 规定 C 板 RFU（+X 右 / +Y 前 / +Z 上），重建 `q_C = Rz(yaw) * Ry(roll) * Rx(pitch)` 后，Gimbal 内部按 `q_ros = Rz(-π/2) * q_C * Rz(+π/2)` 转成上位机云台 ROS 系（+X 前 / +Y 左 / +Z 上），并按帧到达时间 slerp 插值。C 板与云台正向安装，因此 `R_gimbal2imubody` 用单位阵；改用达妙 IMU 时需重新标定该矩阵。
- 超过 `gimbal.link_timeout_ms`（默认 500 ms）没有合法 `0x0002`，上位机把模式回落为 `IDLE`。
- 完整字节表、模式映射、安全边界和上电步骤见 [WDU 哨兵上下位机联调](<docs/WDU哨兵上下位机联调.md>)。

---

## 4. 配置说明

`configs/infantry.yaml`、`configs/sentry.yaml`（Mock）、`configs/infantry_hik.yaml`、`configs/sentry_hik.yaml`（海康 CS016 实车传统基线）以及 `configs/sentry_hik_yolo.yaml`（YOLO 后端 + 低照度起点）结构一致：

| 分组 | 关键项 |
|---|---|
| `enemy_color` | `blue` / `red`，Tracker 只跟踪敌方颜色 |
| `camera` | `name: mock|usb|hikrobot|mindvision`、`rotate_180`（相机倒置安装；见「相机倒置安装」）、`usb.*`、`hikrobot.*`、`mock.*`；低照度实测见 `sentry_hik_yolo.yaml` 的 40 fps / 16 ms / 12 dB |
| `transform` | 相机内参、畸变（`rotate_180=true` 时对应旋转后的正立画面）、`R_camera2gimbal`、`t_camera2gimbal`、`R_gimbal2imubody` |
| `detector` | `backend: traditional|yolo`；traditional 使用二值化阈值、灯条/装甲板几何阈值、大小板比例阈值（`big_armor_ratio`）；yolo 使用 `detector.yolo.*`（模型、输入尺寸、类别、阈值、NMS、线程） |
| `solver` | 灯条长度、大小板宽度、`refine_pnp`、`max_reprojection_error_px`、`pose_variants`（small/big × IPPE 双解候选，供整车关联） |
| `tracker` | 敌方颜色、`min_detect_count`、`max_temp_lost_count`、关联半径、`association_max_margin`、EKF 噪声、`battle_mode`（1v1/3v3）、`model: cv6|vehicle`；3v3 可用 `target_priority.{infantry,sentry,heavy}` 配置 `ArmorName` 到兵种优先级的映射；`vehicle.*` 为 11 维整车模型参数（`armor_num`、环半径先验/范围、关联门限、`type_prior`、`max_nis`、`lost_timeout_s`、`new_track_exclusion_dist` 等） |
| `aimer` | yaw/pitch 偏移、`aim_delay`、`auto_fire`、容差、`temp_lost_lead`（默认 false）、`max_lead_m`、`air_resistance_k`、`air_temperature_c`、`air_pressure_kpa`、参考温压 |
| `gimbal` | `mock`、`protocol: sp|seasky`、串口、波特率、`angle_mode`、`link_timeout_ms`、Mock 弹速 |
| `imu` | `name: seasky|dm|mock`（哨兵默认 seasky）、达妙串口、波特率、Mock 旋转速度 |
| `runtime` | 可选；`opencv_threads` 限制 OpenCV 线程数，避免和 OpenVINO 推理抢核 |
| `debug` | `show`、`log_level`、`max_frames`、`log_interval` |

> **3v3 多目标**：`tracker.battle_mode: 3v3`（哨兵配置）启用多轨迹跟踪与优先级选目标：步兵 > 哨兵 > 重装；优先级用 `tracker.target_priority.{infantry,sentry,heavy}` 配置 `ArmorName` 映射（当前代码默认 `infantry=[two,three,four,five]`、`sentry=[sentry]`、`heavy=[one]`，待赛项确认后按实际号数/图标调整）。同优先级保持当前锁定（滞回），仅当前目标丢失或更高优先级目标确认后切换；`1v1`（步兵）仍走原单目标逻辑。调试窗口在 3v3 下用蓝框显示其余被跟踪目标（`TRACK #id`），绿框仍为选中目标，HUD 显示 `tracks` 与选中目标编号/兵种；日志新增 `tracks`/`selected`。
>
> **11 维整车模型（哨兵 3v3，2026-12-27）**：`tracker.model: vehicle` 时，3v3 路径把 4 块装甲板作为同一个旋转环整体跟踪：状态 `[x,vx,y,vy,z,vz,a,w,r,l,h]`，支持换板关联、法向/位置/NIS 门限、类型先验与离群抑制；`solver.pose_variants: true` 提供 small/big 候选；`aimer.temp_lost_lead: false` + `max_lead_m` 防止 temp_lost 陈旧速度外推造成 yaw 尖峰。`sentry_test.yaml` / `sentry_hik*.yaml` 已启用；`configs/sentry.yaml`（Mock）与 `configs/infantry.yaml` 保持 `cv6`。原理、参数、已知局限（当前 `type_prior: small`、检测器阈值/跨板误配）与实车步骤见 [整车 11 维模型与旋转目标跟踪](<docs/整车11维模型与旋转目标跟踪.md>)。

### YOLO-OBB 检测后端

仓库已经接入第二条可切换的检测路径：`detector.backend: yolo` 使用 **MobileNetV3-Small 主干 + YOLOv8-OBB 旋转框头**，经 OpenVINO 在 NUC CPU 上推理，输出仍然是带四角点、红/蓝、大小板的 `Armor`，PnP/跟踪/瞄准不需要分支。传统二值化后端仍是默认，且保留为回退。

- 配置模板：`configs/sentry_hik_yolo.yaml`。`detector.yolo.model` 默认指向 `models/armor_obb_mnv3s_768/armor_obb.xml`；**仓库不包含训练好的权重**，必须先在训练机上用真实标注数据训练并导出，详见 [YOLO 装甲板检测插件](<docs/YOLO插件训练与部署.md>) 和 [training/armor_obb/README.md](<training/armor_obb/README.md>)。自采数据备齐前，可先用公开 `rmcv/armor` 训练 Bootstrap 权重（来源/许可/统计见 [PRETRAIN_RMCV.md](<training/armor_obb/PRETRAIN_RMCV.md>)），之后再用本队数据微调；公开数据的指标和权重不能作为实车验收依据。2026-12-27 已训练出第一版权重，放在 `models/pretrain_rmcv_768/`，试验配置为 `configs/sentry_hik_yolo_pretrain.yaml`（明确标注 BOOTSTRAP；正式配置仍是 `sentry_hik_yolo.yaml`）。
- 训练/转换只在另一台有 NVIDIA GPU 的机器上进行；NUC 只负责 OpenVINO 推理。使用时需要以 `-DYC_WITH_OPENVINO=ON` 重新配置（见第 1 节）。
- 当前 NUC 实测（OpenVINO FP32，随机权重只验证计算量）：960×960 输入 4 线程约 57 ms（约 17 fps），768×768 约 38 ms（约 25 fps）。因此配置默认采用 **768×768 输入 + 4 线程**；训练可先在 960 输入上做，导出时用 `--imgsz 768`，或者在训练时就选 768。2026-12-27 用公开预训练权重（`models/pretrain_rmcv_768/armor_obb_openvino.xml`，768/4 线程）在 NUC 上跑 qdu 测试视频：C++ `detect()` p50≈35.7 ms、p95≈40.3 ms，26.5 fps；**仍只是公开数据 Bootstrap，不是本队相机验收**。
- 相机实测（2026-12-27，暗实验室、无靶）：60 fps/8 ms/12 dB → 60 fps/12 ms/12 dB → **40 fps/16 ms/12 dB** → 30 fps/20 ms/12 dB，画面均值约为 27 → 40 → **55** → 68/255；相机增益写 18/24 dB 会被钳位在 12 dB。当前采用 **40 fps + 16 ms + 12 dB**（均值约 55，p99≈181，几乎无过曝），自动曝光/白平衡仍关闭。若目标运动拖影不可接受，可退回 60 fps/12 ms；若仍嫌暗且可接受更大拖影，可改 30 fps/20 ms。换场地后必须重新确认并重新采数据。
- 当前真实预览配置 `configs/sentry_test.yaml` 也已同步为同样的相机参数；其传统检测阈值从 20 初调到 200（新曝光下无靶测试未误检，有靶后仍需复核）。
- 模板默认 `gimbal.mock: true`、`aimer.auto_fire: false`，只用于无开火验证。实车上电时复制你的真实云台串口配置，并继续保持 `auto_fire: false`，直到通过文档里的延迟/漏检/测距验收。
- 本阶段 YOLO 只输出“红/蓝 × 大/小板”四类，不输出兵种/号码；`Armor::name` 仍为 `not_armor`。启动时如果模型缺失/形状不匹配/类别数不符，会直接报错，不会静默切回传统后端。

### 接真实硬件

1. **USB 相机**：`camera.name: usb`，确认 `camera.usb.device`、分辨率、fps；比赛必须锁曝光/增益（`auto_exposure: false`）。
2. **海康工业相机**：步兵用 `configs/infantry_hik.yaml`，哨兵用 `configs/sentry_hik.yaml`；相机直连比赛上位机（NUC 原生 Ubuntu），开发机 WSL 只用离线视频/Mock 验证。详见下面「海康 MV-CS016-10UC」一节。
3. **串口**：`gimbal.mock: false`，填 `gimbal.port` 和 `baud`；确认当前用户在 `dialout`/`video` 组。步兵用 `protocol: sp` / `angle_mode: relative`；WDU 哨兵用 `protocol: seasky` / `angle_mode: relative`，端口通常为下位机 USB VCP `/dev/ttyACM*`，建议用 `/dev/serial/by-id` 或 udev 固定。上电顺序、SWB 接管和已知限制见 [WDU 联调文档](<docs/WDU哨兵上下位机联调.md>)。
4. **哨兵 IMU**：默认 `imu.name: seasky`，直接使用下位机 `0x0002` 的 C 板 EKF 姿态（200 Hz，到达时间插值），不需要额外 IMU 串口；C 板与云台正向安装时 `R_gimbal2imubody` 为单位阵。若要改用达妙 IMU：设 `imu.name: dm`，填 `imu.port`/`baud` 与 `R_gimbal2imubody`，并确保 `imu.port` 不与下位机 `gimbal.port` 冲突。
5. **标定**：内参/畸变已在新相机 DB3862068 上重标（见「相机倒置安装」与 [相机内参标定](<docs/相机内参标定.md>)）；但 `R_camera2gimbal`、`t_camera2gimbal` 仍是占位值，必须用标定板/手眼或工装量准，否则 PnP 换到云台/世界系后仍有系统偏差。步骤、姿态采集、写入与验收见 [相机外参标定](<docs/相机外参标定.md>)。
6. **迈德威视**：当前工厂会给出明确错误；需要装 SDK 后按同样接口实现。

### 开发机 vs 上位机：MVS SDK 装哪里？

推荐分两套环境：开发机负责编码与离线验证，比赛上位机负责真实相机和实车联调。

| 环境 | 用途 | 是否装 MVS SDK | 是否接相机 |
|---|---|---|---|
| 开发机（当前 WSL） | 写代码、Mock、单元测试、离线回放、编译验证 | **可选**；装 Linux 版可用于编译 Hik 后端 | **不接相机**；用离线录像/合成数据 |
| 比赛上位机 NUC（原生 Ubuntu） | 真实取图、标定、动态测试、比赛 | **必须** | 相机、下位机直接插 USB 口 |

建议顺序：

1. **开发机先把不依赖相机的部分做完**：`ctest`、Mock 主程序、检测/跟踪/决策调参；这时不需要 MVS SDK。
2. **开发机最好装一次 Linux 版 MVS SDK 做编译验证**（不接相机也可以），确保海康后端能通过编译；装完重新 `cmake`，`compile_commands.json` 会带上 MVS 头文件。
3. **真实取图、曝光/像素格式确认、相机标定、实车精度测试，全部在比赛上位机（NUC 原生 Ubuntu）上做**；开发机 WSL 只用离线视频调参，不作为实车帧率/延迟依据。相机能力参考：同款 MV-CS016-10UC 此前在 Windows 原生 MVS 下验证过 1440×1080 BayerRG8 @ 120 fps，正式链路以比赛上位机直连实测为准。
4. 两台机器使用**同一版本 MVS SDK** 和尽量一致的 OpenCV/GCC，避免“开发机能跑、NUC 编译不过”。

### 海康 MV-CS016-10UC + MVL-HF0628M-6MPE

实车配置：步兵 `configs/infantry_hik.yaml`、哨兵 `configs/sentry_hik.yaml`（相机名 `hikrobot`），相机直连比赛上位机（NUC 原生 Ubuntu）。

**相机/镜头参数**：

- 相机：MV-CS016-10UC，Sony IMX273，1/2.9"，3.45 µm 像元，**1440×1080**，全局快门，彩色 BayerRG8；全分辨率最高约 249 fps（实际受 USB3/曝光/带宽影响）。
- 镜头：MVL-HF0628M-6MPE，6 mm 定焦；水平视场约 **45.0°**，垂直约 **34.6°**；手动光圈/对焦必须锁死。
- 本仓库默认 `fps: 120`、`exposure_us: 2000`、`gain_db: 0`、`pixel_format: BayerRG8`，避免 BGR8 占用过多 USB3 带宽。
- `transform.camera_matrix` 给的 `fx=fy≈1739.13`（6 mm / 3.45 µm）只是初始估计，**必须用标定板重标**；`R_camera2gimbal`/`t_camera2gimbal` 也是占位值。`R_gimbal2imubody` 在下位机 C 板与云台正向安装时为单位阵；若换达妙 IMU 或改变安装方向，必须重新标定。

**安装 MVS SDK（Linux）**：

> 版本建议：优先官网当前 **MVS Linux 5.x**；最低建议 **4.6.1+**；本项目代码已用 **MVS 4.1.2.2** 头/库编译通过。比赛上位机 NUC 推荐 Ubuntu 22.04/24.04。
> 完整步骤与排错见 [MVS SDK 安装指南](<docs/MVS_SDK安装指南.md>)；暂时没有比赛上位机时，可用 [VM 相机开发环境](<docs/VM相机开发环境.md>) 临时替代；开发机 WSL 只做编译验证/离线回放。

1. 从海康机器人官网下载 **完整 MVS Linux 安装包**（不是只装 SDK Runtime），默认路径 `/opt/MVS`。
2. 先用 **MVS 客户端**确认相机能正常预览、曝光/像素格式可改；程序运行前请关闭 MVS 客户端（相机会被独占）。
3. 重新配置并编译：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMVS_SDK_ROOT=/opt/MVS
cmake --build build -j"$(nproc)"
export LD_LIBRARY_PATH=/opt/MVS/lib/64:$LD_LIBRARY_PATH
./build/sentry_main configs/sentry_hik.yaml --frames=300
```

4. 如果 SDK 不在 `/opt/MVS`，用 `-DMVS_SDK_ROOT=/你的路径`；CMake 会打印是否找到。
5. 比赛上位机（NUC 原生 Ubuntu）直接插 USB3 口即可；确认用户在 `video`/`plugdev` 组，且 MVS 客户端没有占用相机。开发机 WSL 不接相机，只做编译验证与离线回放。

**相机端设置**（`configs/sentry_hik.yaml` 已包含）：

- `BayerRG8`、`Width=1440`、`Height=1080`、`AcquisitionMode=Continuous`、`TriggerMode=Off`；
- `ExposureAuto=Off`、`ExposureTime=2000 us`、`GainAuto=Off`、`Gain=0 dB`、`BalanceWhiteAuto=Off`；
- `AcquisitionFrameRate=120`（可在 NUC 实测后提高到 150~200，注意 USB3 带宽和 CPU）。

**上位机与实车注意**：

- **实机状态**：比赛上位机（NUC 原生 Ubuntu）已就绪，MV-CS016-10UC 直连；相机能力参考见上文「开发机 vs 上位机」，正式帧率/延迟以上位机直连实测为准。
- 实车配置统一用 `configs/infantry_hik.yaml` / `configs/sentry_hik.yaml`（相机名 `hikrobot`）；开发机 WSL 不接相机，用离线视频/Mock 验证。
- **实车只测云台追踪**：复制 `configs/sentry_hik.yaml` 为本地测试副本（如 `configs/sentry_test.yaml`，不要提交），在副本中设 `gimbal.mock: false`、`gimbal.port`、`imu.name: seasky`、`aimer.auto_fire: false`；低照度等场地特定参数也只在副本里调。相机与下位机均直连比赛上位机，运行 `./build/sentry_main configs/sentry_test.yaml`。注意不要直接运行未改过的 `configs/sentry_hik.yaml` 做实车测试（仓库默认 `gimbal.mock: true` 且 `aimer.auto_fire: true`）。步骤与实测经验见 [WDU 联调第 8 节](<docs/WDU哨兵上下位机联调.md>)。
- 用 `./scripts/check_env.sh` 看是否检测到 MVS SDK/海康 USB 设备。
- 若 `MV_CC_OpenDevice` 失败，先关闭 MVS 客户端，检查相机是否被其他进程占用；必要时重新插拔相机、换 USB3 口或检查供电。

### 相机倒置安装（`camera.rotate_180`）

机械结构需要把相机倒置安装时，在相机配置里加一行即可让画面恢复正立：

```yaml
camera:
  name: hikrobot
  rotate_180: true   # 相机物理倒置：采集线程把原始帧旋转 180° 再送检测/显示/录像
```

当前哨兵 Hik 配置（`configs/sentry_hik.yaml`、`sentry_hik_yolo.yaml`、`sentry_hik_yolo_pretrain.yaml` 以及本地测试副本 `sentry_test.yaml`）已开启；步兵/Mock 配置未开启。如果步兵相机也倒置，在对应配置加同一行，并按下面规则更新/重标内参。

> **新相机标定记录（2026-12-27）**：实车已更换新相机 **MV-CS016-10UC，serial `DB3862068`**（旧相机 `DB0159599` 的 2026-12-22 标定不再适用）。新相机在倒置安装 + `rotate_180: true` 下重新采图 60 张，剔除 10 张（8 张单张 RMS>0.5 px、2 张角点不足）后用 50 张完成标定：`data/calibration/calibration_fixk3.yaml`，9×7 ChArUco 27 mm，固定 k3=0，**RMS 0.2982 px**，最大板面倾角 46.4°，`fx=1829.34, fy=1814.46, cx=756.68, cy=481.72`。哨兵配置已写入该 K/D、`serial_number: DB3862068`；`data/calibration/` 保留原始图、剔除图和结果，标定采图用了临时配置 `data/calibration/config_calib.yaml`（80 ms/10 fps，仅提高曝光）。

**代码行为**：

- `io::Camera` 在采集线程拿到原始帧后、入队前统一调用 `tools::rotate_image_180()` 做 180° 翻转（等价上下 + 左右翻转）。因此 `sentry_main`/`infantry_main` 的检测、`aim_view` 调试画面、`camera_record_test` 录像、`camera_snapshot_test` 采图看到的都是正立画面。
- 没有用相机 SDK 的 `ReverseX/ReverseY` 做硬件翻转：BayerRG8 下硬件翻转可能改变 Bayer 相位、导致 R/B 通道互换；软件翻转在 Bayer→BGR 之后进行，颜色和坐标更可控。单帧翻转开销很小（整图拷贝量级）。
- `MockCamera` 也遵守 `camera.rotate_180`：先按正立画面绘制，再翻转成倒置原始帧返回，供 `camera_rotate_180_test` 做端到端回归。

**内参/外参口径（重要）**：

- `transform.camera_matrix`、`transform.distort_coeffs` 必须对应**旋转后送入算法的正立画面**，不是相机的原始倒置输出。若已有原始画面标定，按 180° 公式换算：

  ```text
  fx' = fx,  fy' = fy,  k1/k2/k3 不变
  cx' = (W-1) - cx,  cy' = (H-1) - cy
  p1' = -p1,  p2' = -p2
  ```

  该换算是自反的（再做一次回到原值），`tools/camera_orientation.cpp` 与 `unit_test` 的投影等价性测试覆盖了它。当前哨兵配置里的 K/D 是 2026-12-27 新相机在**旋转后正立画面**下直接标定的结果（不是换算值）；关闭 `rotate_180` 或切回正装时，按同一公式把当前 K/D 换算回原始画面，或直接重标。
- `transform.R_camera2gimbal`、`t_camera2gimbal` 对应旋转后（正立画面）相机系 → 云台系。相机倒置并用 `rotate_180` 把画面转回正立后，等效相机系与正装一致，原有正装外参可继续使用；但如果只是给一个**正装**相机加 180° 画面翻转（相机本身没倒置），等效相机系转了 180°，外参需要重标（或按 `R_raw * Rz(180°)` 换算）。机械倒置若还改变了相机原点位置，`t_camera2gimbal` 仍需重新标定。
- 切换 `rotate_180` 后不要沿用未换算的旧内参；改对焦/光圈/分辨率/ROI 或换镜头后仍必须重标。

**标定与数据采集**：

- `camera_snapshot_test` 保存的是旋转后的正立 PNG，与 `transform` 内参口径一致；`calibrate_camera.py` 的结果可直接粘贴进配置，不需要换算。
- 无显示器 / SSH / VS Code 远程时，可用浏览器采图页：`camera_snapshot_test ... --control-dir <dir>` 配合 `python3 tools/calibration/calibration_ui.py --control-dir <dir> --images-dir <图片目录> --port 8765`，页面提供实时画面与保存/撤销/结束按钮（详见 [docs/相机内参标定.md](docs/相机内参标定.md) 3.1.1）。
- 若标定图是相机直接保存的**原始倒置** PNG（例如 MVS 客户端未做翻转），运行 `calibrate_camera.py` 时加 `--input-inverted`，脚本会把输出换算成正立画面口径。
- `camera_record_test` 录下的是已翻转的正立视频，适合直接作为 YOLO/传统视觉数据；离线回放时用同一份配置，**不要**再加 `--rotate-180`。
- 回放相机直接录的原始倒置视频时，`detector_video_test` / `auto_aim_offline_test` / `visualize_video` 加 `--rotate-180` 把帧翻回正立（此时配置内参也应是正立画面口径）。
- 相机倒置**之前**用正装相机录的旧视频画面本来就是正立的，但对应旧的原始内参：回放它们请用旧配置/旧内参，不要加 `--rotate-180`（加了会把画面翻倒）。

**验证**：

- `ctest --test-dir build --output-on-failure` 新增 `camera_rotate_180_test`：用 Mock 生成倒置原始帧，经 `io::Camera` 翻转、检测、PnP，检查解出的云台系位置与 `rotate_180=false` 基准一致。
- 实车首次启用建议先 `--display` 确认画面正立、灯条红蓝正确、PnP 距离合理；再用标定板复测 2/3/5 m。
- 浏览器实时预览脚本 `scripts/gimbal_track_test.sh` 会链接 `build/io/libio.a`；脚本已改为在静态库更新后自动重编 `preview_serial`（也可 `--rebuild` 强制）。若手动运行旧 `preview_serial` 二进制，它不含 `rotate_180` 翻转，预览会倒置并与新内参错配。
- 本地测试副本（如 `sentry_test.yaml`）若从旧备份复制，必须同步 `rotate_180: true` 和换算后的 K/D；不要混用 `logs/` 下的旧配置备份或 `yc_live_bench/live.yaml` 等正装时期配置（旧内参会让 yaw/pitch 偏约 0.8~0.9° 而重投影几乎不变，很难从日志发现）。

### 安全

- `auto_fire` 默认开启，但只在“目标本帧有效 + 弹道可解 + 角度在容差内”时置 fire。
- 实车第一次联调建议先把 `aimer.auto_fire` 改为 `false`，确认云台跟随方向/符号正确后再开火。
- 识别不到目标时发送 `control=false`，下位机应切回手动或扫描。

---

## 5. 日志、调试与降级

- 日志同时写控制台和 `logs/YYYY-MM-DD_HH-MM-SS.log`；可用 `YC_LOG_DIR` 指定目录。
- 默认 1 秒一条摘要：fps、帧数、装甲板数、平均重投影、目标状态、距离、命令角、fire、采集延迟；若选中轨迹为 vehicle 模式，末尾追加 `veh=(x,y,z) w=... r=... plate=k/N`。
- `--display` 或 `debug.show: true` 打开实时调试窗口（需要 DISPLAY/WSLg），显示相机画面与锁定目标，详见下面「实时调试窗口」。
- 目标丢失：Tracker 进入 `temp_lost` 时仍可用预测继续控制，但 `updated=false` 时禁止开火；超过 `temp_lost` 超时/`max_temp_lost_count` 后发送不控制，下位机回手动。默认 `aimer.temp_lost_lead: false`：temp_lost 期间瞄准点保持在最后一次有效更新，**不再**按陈旧 EKF 速度外推；`max_lead_m` 限制预测点相对当前瞄准点的最大提前量（防止坏关联造成 yaw 尖峰）。
- 相机 2 秒无帧、串口错误、IMU 无数据都会限频告警，主循环不因单次错误崩溃。
- **Mock 云台状态是静态的**（不模拟低层动力学），所以 Mock 下只有目标接近云台中心时 `fire` 才为 true；这用于验证决策逻辑，不代表实车跟随效果。
- Mock 目标自身有横向和垂直正弦运动（±0.45 m / ±0.2 m），静态云台下 1 Hz 摘要经常刚好落在“命令角超过 2°/3° 容差”的时刻，所以日志里看到 `fire=false` 是正常的；`pipeline_test` 已经断言过 fire 能触发。
  想看逐帧开火判定：`./build/infantry_main configs/infantry.yaml --frames=120 --log-level=debug 2>&1 | grep Aimer`。

### 实时调试窗口（`--display`）

```bash
# 哨兵实车云台追踪（相机/下位机直连上位机；先按第 4 节准备测试副本 sentry_test.yaml，
# 副本中设 gimbal.mock=false、gimbal.port、aimer.auto_fire=false）
./build/sentry_main configs/sentry_test.yaml --display

# 步兵 / Mock / 离线视频回放
./build/infantry_main configs/infantry.yaml --display
./build/auto_aim_offline_test configs/sentry_hik.yaml data/xxx.avi 300 --display
```

窗口内容：

- **相机实时画面**（无相机时显示 Mock 合成图）；
- **细黄框**：所有已解算的候选装甲板；
- **粗绿框 + `LOCKED`**：当前锁定目标（`tracking`），含大小板类型与距离；
- **粗橙框 + `TEMP LOST`**：短暂丢失时保留的最后锁定位置；
- **顶部 HUD**：`SENTRY/INFANTRY | mode | FPS | latency | armors`，第二行 `TARGET: tracking/temp_lost/lost | dist | yaw | pitch | fire`；vehicle 模式下第三行 `VEH #id: c=(x,y,z) a=... w=... r=... plate k/N nis=...`；
- **右下角俯视雷达**（vehicle 模式）：世界 x 朝上、y 朝左，显示旋转中心/4 块板预测位置/选中板（绿）/车心/原点；
- **左下角**：`q / ESC: quit`。

使用说明：

- 按 `q` / `ESC` 或点击窗口关闭按钮退出；窗口默认缩到约 1200×900 并尽量移到可见区域，可拖拽缩放。
- 云台未进入 `AUTO_AIM`（IDLE）时也显示相机画面，HUD 提示等待 SWA+SWB 接管；此时不跑检测/跟踪。
- 窗口文字用 OpenCV 英文字体：`LOCKED`=已锁定，`TEMP LOST`=短暂丢失，`fire`=开火判定（`OFF` 表示不会开火）。
- 需要 `DISPLAY`（WSLg 下已实测）；无 `DISPLAY` 时只告警并退回无窗口运行。
- `auto_aim_offline_test --display` 共用同一套渲染；离线回放没有真实相机延迟，HUD 中 `latency` 显示 `--`。

![实时调试窗口（离线回放实拍蓝灯目标；实时模式 HUD 显示 SENTRY/INFANTRY 与真实 FPS/latency）](docs/images/sentry_tracking_window.png)

### 性能基线

- 当前合成图 1440×1080 下主循环约 120 fps（实测 118~121 fps，采集→当前延迟约 1~2 ms）。
- 同济 `demo.avi` 离线传统检测约 200 fps（Release，当前 CPU）。
- YOLO-OBB（OpenVINO CPU，结构权重只用于测计算量，4 线程）：768×768 输入下 `detect()` p50≈38 ms、p95≈40 ms，离线回放约 25 fps；960×960 约 p50≈57 ms（约 17 fps）。因此当前 4:3 相机配置选 768×768 部署，960 只作为更高输入分辨率、但帧率更低的备选（需重新验收）。
- 公开预训练真实权重（768 输入、4 线程、NUC C++/OpenVINO）在 `qdu_gimbal_0507` 40 帧视频上：p50≈35.7 ms、p95≈40.3 ms，整体 26.5 fps；60 TP / 1 FP / 1 FN（与标注按 IoU 0.5 核对）。用于验证公共数据链路，不是本队最终性能。
- 用结构权重 + Mock 相机跑 `sentry_main`（768×768、4 线程）约 25.7 fps；日志 `latency` 约 51.8 ms（包含相机队列/等待）。真实相机上线前必须重新测。
- 日志中的 `latency` 是“图像采集时间戳 → 当前处理完”的耗时，不包含串口传输和下位机响应。

---

## 6. 测试

```bash
# 全部自动测试
ctest --test-dir build --output-on-failure

# 单独运行
./build/unit_test
./build/solver_pose_test           # 位姿候选 small/big × IPPE 双解 + 板外法向 yaw 独立测试
./build/pipeline_test
./build/camera_rotate_180_test    # 相机倒置 rotate_180：Mock 倒置帧 -> 翻转 -> 检测/PnP
./build/yolo_obb_test             # YOLO OBB 预处理/解码/NMS/角点顺序
./build/wdu_sentry_link_test      # Seasky 固定基准帧 + 伪终端链路测试
./build/infantry_main configs/infantry.yaml --frames=300
./build/sentry_main  configs/sentry.yaml  --frames=300

# 真实视频检测/测距（手动，不依赖相机）
./build/detector_video_test configs/infantry.yaml \
  /mnt/e/rm/sp_vision_25-main/assets/demo/demo.avi 200

# 逐帧看每块装甲板的类型/ratio/灯条像素长度/距离，排查误检
./build/detector_video_test configs/infantry_hik.yaml data/test.avi 300 --verbose

# YOLO 后端离线回放：需要模型文件与已启用的 OpenVINO 构建；--dump-jsonl 供一致性对比
./build/detector_video_test configs/sentry_hik_yolo.yaml data/test.avi 300 --dump-jsonl /tmp/yolo.jsonl

# 回放“倒置相机直接录下的原始倒置视频”（未旋转）时加 --rotate-180 翻回正立；
# camera_record_test 录的视频已经翻转，回放时不要再加此参数（否则翻两次）
./build/detector_video_test configs/sentry_hik.yaml data/raw_inverted.avi 300 --rotate-180

# 真实视频全链路回放（检测 -> PnP -> 跟踪 -> 瞄准/开火判定）
./build/auto_aim_offline_test configs/infantry.yaml \
  /mnt/e/rm/sp_vision_25-main/assets/demo/demo.avi 200

# 哨兵 3v3 旋转靶车 11 维回放（必须按视频 40fps 固定时间戳并 paced；默认 realtime
# 会因回放约 200+fps 把角速度/速度放大数倍，不能用于动力学验收）
./build/auto_aim_offline_test configs/sentry_test.yaml \
  data/rotating_armor_2m_2p5rads_40fps_20261227.avi 1200 --fixed-fps=40 --paced
# 输出含 tracks all_ids/confirmed_ids/selected_changes、tracking/temp_lost/lost 帧数、
# yaw_cmd max/>5°/>10°；详细对比见 docs/整车11维模型与旋转目标跟踪.md

# 用当前相机后端录数据（NUC 上配 sentry_hik.yaml；开发机可先用 Mock 验证）
./build/camera_record_test configs/sentry_hik.yaml data/capture_3m.avi 300 120

# 标定采图：保存无损 PNG（交互 s=保存 / u=撤销 / q=退出；详见 docs/相机内参标定.md）
./build/camera_snapshot_test configs/sentry_hik.yaml data/calibration/images board

# 生成浏览器可视化页面 + 直接可播放的标注 MP4
./build/visualize_video configs/infantry_hik.yaml data/test.avi 300 \
  --out visualization/test --video visualization/test/annotated.mp4
# 打开 visualization/test/index.html 或 visualization/test/annotated.mp4
```

当前开发机 WSL 没有 `/dev/video*`、`/dev/ttyUSB*`、`/dev/ttyACM*`，不接相机和串口；比赛上位机（NUC 原生 Ubuntu）已就绪，海康 MV-CS016-10UC 直连上位机。真实 UVC 相机、步兵 SP 串口云台、达妙 IMU 仍只做了编译/接口验证；WDU 哨兵下位机已实车联调，见 [WDU 联调第 8 节](<docs/WDU哨兵上下位机联调.md>)。

### 浏览器可视化识别过程

```bash
./build/visualize_video configs/infantry_hik.yaml data/test.avi 300 \
  --out visualization/test --video visualization/test/annotated.mp4
```

生成：

- `visualization/test/annotated.mp4`：直接双击播放的标注视频；
- `visualization/test/index.html`：逐帧/单步播放页面；
- `visualization/test/frames/*.jpg`：逐帧图片。

- 左图：原图 + 黄色灯条 + 蓝色候选装甲板 + 绿色最终装甲板 + 距离/重投影；
- 右图：二值化阈值图；
- 顶部：帧号、装甲板数、跟踪状态、命令角、fire。

WSL 里可直接用 Windows 资源管理器打开：
`\\wsl.localhost\Ubuntu\home\jesse\YC_vision\visualization\test\index.html`

或者：

```bash
cd visualization/test
python3 -m http.server 8000
# 浏览器打开 http://localhost:8000
```

### 没有装甲板实物时

仓库提供可打印/可显示的替代目标：

- [assets/targets/README.md](assets/targets/README.md)
- `small_armor_blue.svg` / `small_armor_red.svg`：A4 实际大小打印，中心距 135 mm、灯条高 56 mm；
- `big_armor_blue.svg`：A3 打印，中心距 230 mm；
- `armor_target.html`：显示器/平板/手机全屏显示，带缩放调节，用尺子量准中心距和灯条高度。

替代目标只能用于检测/PnP/跟踪链路和调参，不能代替真实反光装甲板做最终精度/命中率验收。

### 在开发机上打磨传统视觉

推荐走“**比赛上位机/相机端录视频 → 开发机离线调算法**”的闭环：

1. 在比赛上位机（NUC 原生 Ubuntu）上用本仓库的相机后端录真实相机视频（推荐），或直接用 Windows MVS 客户端录像（AVI 默认在 MVS 的 Data 目录，拷到 `data/` 即可）：
   ```bash
   ./build/camera_record_test configs/sentry_hik.yaml data/capture_3m.avi 300 120
   ```
   1440×1080、锁曝光/增益，尽量包含静止/移动/远近/不同光照/负样本；存在 `data/`（已 gitignore）。
   > 相机倒置安装（`camera.rotate_180: true`）时：`camera_record_test` 录出的视频已经由采集线程翻正，回放时**不要**加 `--rotate-180`；如果是 MVS 客户端直接录的原始倒置视频，回放时给 `detector_video_test` / `auto_aim_offline_test` / `visualize_video` 加 `--rotate-180`（见「相机倒置安装」一节）。
2. 把视频拷到开发机 `~/YC_vision/data/`。
3. 先用 `detector_video_test` 看检测率、PnP 距离、重投影：
   ```bash
   ./build/detector_video_test configs/sentry_hik.yaml data/capture_3m.avi 300
   ```
4. 用 `auto_aim_offline_test` 跑全链路，观察跟踪/瞄准/fire：
   ```bash
   ./build/auto_aim_offline_test configs/sentry_hik.yaml data/capture_3m.avi 300
   # 看 11D/EKF/命令时加 --fixed-fps=40 --paced（按视频帧率生成时间戳并 sleep）
   ./build/auto_aim_offline_test configs/sentry_test.yaml data/capture.avi 300 --fixed-fps=40 --paced
   ```
5. 用同一段视频对比改前/改后配置；不要只看 demo.avi，也不要只调阈值。
6. 真实标定、动态/实弹测试仍回比赛上位机做。

> 当前 `auto_aim_offline_test` 默认云台姿态恒等（适合相机固定、云台不动的录像），且默认用主机实时时间而非视频帧时间。做 11D/EKF/命令回放时必须加 `--fixed-fps=N --paced`；只看 tracker 指标可加 `--fixed-fps=N`（不 sleep，Aimer 的 now() 会与帧时间不一致，不适合看命令角）。如果录像包含云台旋转，需要额外提供姿态/IMU 时间序列；这属于下一步工具，不要直接把旋转视频的离线 fire 结果当实车精度。

---

## 7. 代码风格与参考

- 采用同济 `/mnt/e/rm/sp_vision_25-main` 的四层结构、命名和注释习惯；仓库内 `.clang-format` 直接取自同济。
- 2 空格缩进、Allman 大括号、类名 CamelCase、函数/成员 `snake_case`、成员变量尾下划线、头文件保护 `AUTO_AIM__...`。
- 参考 `armor.*`、`traditional_detector.*` 传统视觉、`yolo_detector.*` / `yolo_obb.*` 检测插件、`solver.cpp` PnP、`gimbal` 协议/CRC、`math_tools`、`trajectory`、`thread_safe_queue`、`extended_kalman_filter`、`logger`、`yaml`、`img_tools` 等实现。参考代码为 MIT License（TongjiSuperPower/sp_vision_25），本仓库文件头已注明来源。
- 完整 MIT 许可与版权声明见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。
- 为适配当前机器并兼容 NUC，代码使用 **C++17 + OpenCV + 标准库**，不依赖 Eigen/yaml-cpp/fmt/spdlog；用 `tools::format` 保持同济风格的 `{}` 日志。
- 核心源码已补充“为什么/坐标系/公式/失败条件”级别中文注释；建议配合 [代码阅读指南](<docs/代码阅读指南.md>) 从 `detector.cpp` 开始读。

---

## 8. 当前限制与下一步

**阶段一已实现**：传统二值化检测、颜色分类、IPPE+LM PnP、重投影过滤、世界系 6 维 CV-EKF、1v1 单目标跟踪、**3v3 多目标并行跟踪与优先级选目标**、线性空气阻力弹道、开火判定、步兵/哨兵双入口、Mock/USB/海康工业相机/串口/DM IMU 接口、WDU 哨兵 Seasky 下位机接口（含下位机 IMU 姿态源）；**可切换的 YOLO-OBB/OpenVINO 检测后端基础设施已接入**（传统后端仍为默认）。

**明确未实现 / 需后续补**：

- WDU 下位机当前只执行 `0x0001` 的 Yaw 增量；Pitch、开火字段已由上位机发送但下位机尚未接线（详见 [WDU 联调文档](<docs/WDU哨兵上下位机联调.md>)）；

- YOLO-OBB 后端还没有用真实数据训练出的权重；真实采集、标注、训练、性能/测距验收和阈值标定待完成；兵种/号码分类仍未接入（`Armor::name` 仍为 `not_armor`）；
- 整车旋转/装甲切换模型（当前多目标按装甲板中心跟踪，换板/同车多板仍可能形成多条轨迹）；
- 线性阻力弹道已实现，但 `air_resistance_k`/弹速/枪管偏移仍待实测标定；二次阻力、风、自旋未实现；
- 海康 MV-CS016-10UC 直连比赛上位机；相机→云台外参、弹道与枪管偏移等仍待实车标定；迈德威视 SDK 实机后端未实现；
- 实车标定、动态测试、场地调参。

优先级、量化指标和验证方法见 **[docs/待改进与精度提升.md](docs/待改进与精度提升.md)**。

---

## 9. 说明

- 本仓库不修改 `开发文档.md`，不主动 git commit。
- 发现版本不匹配时先跑 `./scripts/check_env.sh`，再核对 `./build/infantry_main --version`。
- 当前 `logs/`、`build/` 已在 `.gitignore` 中忽略。
