# YC_vision

RoboMaster 第一年视觉系统（步兵 + 哨兵共用一套代码）。

本仓库按照工作区 `开发文档.md` 落地同济 SuperPower 四层架构，并完成 **Step 1 骨架 + 阶段一传统二值化视觉自瞄闭环**。默认使用 Mock 相机 / 串口 / IMU，无需硬件即可运行；真实 USB 相机、**海康 MV-CS016-10UC 工业相机**、串口和达妙/下位机 IMU 代码已接入，切换 yaml 即可。哨兵下位机 **WDU-Y-Crane-Sentry** 的 Seasky 串口与 C 板 EKF 姿态接口已接入（步兵仍用同济 SP 协议）。

> 文档索引：
> - [WDU 哨兵上下位机联调](<docs/WDU哨兵上下位机联调.md>)：Seasky 帧格式、模式/角度映射、SWB 控制权、安全边界与上电步骤
> - [相机内参标定](<docs/相机内参标定.md>)：ChArUco 打印板、采图、标定、验收与写入 config 的完整流程
> - [传统视觉打磨 SOP](<docs/传统视觉打磨SOP.md>)：每天具体做什么、怎么判断变好了
> - [无相机阶段行动清单](<docs/无相机阶段行动清单.md>)：相机接不上时，怎样继续提升赛场竞争力
> - [代码阅读指南](<docs/代码阅读指南.md>)：按顺序理解检测/解算/跟踪/瞄准
> - [弹道模型与空气阻力](<docs/弹道模型与空气阻力.md>)：线性阻力公式、k 标定、测试与后续升级
> - [待改进与精度提升](<docs/待改进与精度提升.md>)：量化指标、P0/P1/P2 路线
> - [MVS SDK 安装指南](<docs/MVS_SDK安装指南.md>)：海康相机环境从零安装与排查
> - [VM 相机开发环境](<docs/VM相机开发环境.md>)：没有 NUC 时用 VMware Ubuntu 24.04 接相机采数据
> - [WSL 相机桥接](<docs/WSL相机桥接.md>)：usbipd 直连失败的原因、实测记录与 Windows→WSL 取图方案

---

## 1. 快速开始

环境要求（当前开发机已核验通过）：

| 项目 | 当前机器实测 | 代码要求 |
|---|---|---|
| 系统 | Ubuntu 24.04.5 LTS (noble), x86_64 / WSL2 | Linux / WSL2 |
| 编译器 | GCC 13.3.0 | GCC ≥ 9（C++17） |
| CMake | 3.28.3 | ≥ 3.16 |
| OpenCV | 4.6.0（FFMPEG=YES, GUI=QT5） | ≥ 4.5 |
| Eigen / yaml-cpp / fmt / spdlog | 未安装开发头文件 | **本方案不依赖** |
| 海康 MVS SDK | 5.1.1（SDK 4.9.0.3），`/opt/MVS` | 哨兵 MV-CS016-10UC 实车需要；可选 |
| 相机 / 串口设备 | 海康 MV-CS016-10UC 已接入（Windows 原生 120 fps；WSL 用 `winbridge`）/ 无串口 | 默认 Mock |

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
| `unit_test` | PASS（YAML/format/数学/四元数/EKF/真空+阻力弹道/CRC（含 WDU CRC8/CRC16-Modbus）/Transform/版本） |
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
  classifier.*         阶段一：红蓝颜色判断
  detector.*           传统二值化检测：灯条 -> 配对装甲板
  solver.*             solvePnP + 重投影误差 + 相机/云台/世界坐标
  transform.*          坐标变换（步兵云台角 / 哨兵 IMU 四元数）
  target.*             世界系 6 维匀速 EKF
  tracker.*            单目标关联 + lost/tracking/temp_lost 状态机
  aimer.*              决策器：提前量、线性阻力弹道、开火判定
io/                    硬件抽象层
  camera.*             采集线程 + 丢旧留新队列
  mock_camera.*        合成装甲板画面
  usb_camera.*         OpenCV V4L2 相机
  hikrobot_camera.*    海康 USB3 工业相机（MVS SDK，MV-CS016-10UC）
  winbridge_camera.*   Windows MVS 取图 -> TCP -> WSL 相机桥接（见 docs/WSL相机桥接.md）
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
  img_tools.* / exiter.* / version.*
tools/calibration/     相机内参标定：make_charuco_board.py / calibrate_camera.py
configs/               infantry.yaml / infantry_hik.yaml / sentry.yaml / sentry_hik.yaml
docs/                  相机内参标定 / 打磨 SOP / 无相机行动 / 代码阅读 / 精度提升 / MVS SDK / VM 相机环境 / WDU 联调
tests/                 unit_test / pipeline_test / wdu_sentry_link_test / detector_video_test / auto_aim_offline_test / camera_record_test / camera_snapshot_test / visualize_video
docs/                  精度提升与待改进文档
scripts/check_env.sh   环境检查
.vscode/               VS Code C/C++ IntelliSense 配置
.clangd                clangd 编译数据库配置
```

### 数据流

```text
相机采集线程 ──(容量 2，丢旧留新)──> 主循环
  帧 + 时间戳
    → Detector: 灰度/二值化/轮廓/灯条/配对 → list<Armor>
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

`configs/infantry.yaml`、`configs/sentry.yaml`（Mock）与 `configs/infantry_hik.yaml`、`configs/sentry_hik.yaml`（海康 CS016 实车）、`configs/infantry_winbridge.yaml`、`configs/sentry_winbridge.yaml`（WSL 桥接）、`configs/sentry_track_winbridge.yaml`（WSL 实车云台追踪）结构一致：

| 分组 | 关键项 |
|---|---|
| `enemy_color` | `blue` / `red`，Tracker 只跟踪敌方颜色 |
| `camera` | `name: mock|usb|hikrobot|winbridge|mindvision`、`usb.*`、`hikrobot.*`、`winbridge.*`、`mock.*` |
| `transform` | 相机内参、畸变、`R_camera2gimbal`、`t_camera2gimbal`、`R_gimbal2imubody` |
| `detector` | 二值化阈值、灯条/装甲板几何阈值、大小板比例阈值 |
| `solver` | 灯条长度、大小板宽度、`refine_pnp`、`max_reprojection_error_px` |
| `tracker` | 敌方颜色、`min_detect_count`、`max_temp_lost_count`、关联半径、EKF 噪声、`battle_mode` |
| `aimer` | yaw/pitch 偏移、`aim_delay`、`auto_fire`、容差、`air_resistance_k`、`air_temperature_c`、`air_pressure_kpa`、参考温压 |
| `gimbal` | `mock`、`protocol: sp|seasky`、串口、波特率、`angle_mode`、`link_timeout_ms`、Mock 弹速 |
| `imu` | `name: seasky|dm|mock`（哨兵默认 seasky）、达妙串口、波特率、Mock 旋转速度 |
| `debug` | `show`、`log_level`、`max_frames`、`log_interval` |

### 接真实硬件

1. **USB 相机**：`camera.name: usb`，确认 `camera.usb.device`、分辨率、fps；比赛必须锁曝光/增益（`auto_exposure: false`）。
2. **海康工业相机**：步兵用 `configs/infantry_hik.yaml`，哨兵用 `configs/sentry_hik.yaml`；WSL 联调用 `configs/infantry_winbridge.yaml` / `configs/sentry_winbridge.yaml`（Windows 侧取图，见 [WSL 相机桥接](<docs/WSL相机桥接.md>)）。详见下面「海康 MV-CS016-10UC」一节。
3. **串口**：`gimbal.mock: false`，填 `gimbal.port` 和 `baud`；确认当前用户在 `dialout`/`video` 组。步兵用 `protocol: sp` / `angle_mode: relative`；WDU 哨兵用 `protocol: seasky` / `angle_mode: relative`，端口通常为下位机 USB VCP `/dev/ttyACM*`，建议用 `/dev/serial/by-id` 或 udev 固定。上电顺序、SWB 接管和已知限制见 [WDU 联调文档](<docs/WDU哨兵上下位机联调.md>)。
4. **哨兵 IMU**：默认 `imu.name: seasky`，直接使用下位机 `0x0002` 的 C 板 EKF 姿态（200 Hz，到达时间插值），不需要额外 IMU 串口；C 板与云台正向安装时 `R_gimbal2imubody` 为单位阵。若要改用达妙 IMU：设 `imu.name: dm`，填 `imu.port`/`baud` 与 `R_gimbal2imubody`，并确保 `imu.port` 不与下位机 `gimbal.port` 冲突。
5. **标定**：`transform.*` 中的数值是占位值，必须用自家相机重新标定内参/畸变，并手工量准 `R_camera2gimbal`、`t_camera2gimbal`。否则 PnP 距离和角度一定不准。内参/畸变流程见 [相机内参标定](<docs/相机内参标定.md>)（含可打印标定板、`camera_snapshot_test` 采图和 `calibrate_camera.py`）。
6. **迈德威视**：当前工厂会给出明确错误；需要装 SDK 后按同样接口实现。

### 开发机 vs 上位机：MVS SDK 装哪里？

推荐分两套环境，避免把 WSL 的 USB 转发问题带进实车：

| 环境 | 用途 | 是否装 MVS SDK | 是否接相机 |
|---|---|---|---|
| 开发机（当前 WSL） | 写代码、Mock、单元测试、编译验证、`winbridge` 联调 | **可选**；装 Linux 版可用于编译 Hik 后端 | **不建议 usbipd 直连**（U3V 打开失败）；用 `winbridge` 或离线录制 |
| 上位机 NUC（原生 Ubuntu） | 真实取图、标定、动态测试、比赛 | **必须** | 直接插 USB3 口 |

建议顺序：

1. **开发机先把不依赖相机的部分做完**：`ctest`、Mock 主程序、检测/跟踪/决策调参；这时不需要 MVS SDK。
2. **开发机最好装一次 Linux 版 MVS SDK 做编译验证**（不接相机也可以），确保海康后端能通过编译；装完重新 `cmake`，`compile_commands.json` 会带上 MVS 头文件。
3. **真实取图、曝光/像素格式确认、相机标定、实车精度测试，全部在 NUC 原生 Ubuntu 上做**；WSL 的 USB 转发在 120~249 fps 下不适合作为精度依据。
   本机实测：`usbipd-win` 5.3.0 能把相机转发进 WSL 并枚举，但 `MV_CC_OpenDevice` 在 U3V 引导命令处超时（`0x80000301`）；Windows 原生 MVS 正常 120 fps。WSL 联调请用 `winbridge`，详见 [WSL 相机桥接](<docs/WSL相机桥接.md>)。
4. 两台机器使用**同一版本 MVS SDK** 和尽量一致的 OpenCV/GCC，避免“开发机能跑、NUC 编译不过”。

### 海康 MV-CS016-10UC + MVL-HF0628M-6MPE

实车配置：步兵 `configs/infantry_hik.yaml`、哨兵 `configs/sentry_hik.yaml`（相机名 `hikrobot`）。
WSL 联调配置：步兵 `configs/infantry_winbridge.yaml`、哨兵 `configs/sentry_winbridge.yaml`（相机名 `winbridge`，取图在 Windows 侧完成）。

**相机/镜头参数**：

- 相机：MV-CS016-10UC，Sony IMX273，1/2.9"，3.45 µm 像元，**1440×1080**，全局快门，彩色 BayerRG8；全分辨率最高约 249 fps（实际受 USB3/曝光/带宽影响）。
- 镜头：MVL-HF0628M-6MPE，6 mm 定焦；水平视场约 **45.0°**，垂直约 **34.6°**；手动光圈/对焦必须锁死。
- 本仓库默认 `fps: 120`、`exposure_us: 2000`、`gain_db: 0`、`pixel_format: BayerRG8`，避免 BGR8 占用过多 USB3 带宽。
- `transform.camera_matrix` 给的 `fx=fy≈1739.13`（6 mm / 3.45 µm）只是初始估计，**必须用标定板重标**；`R_camera2gimbal`/`t_camera2gimbal` 也是占位值。`R_gimbal2imubody` 在下位机 C 板与云台正向安装时为单位阵；若换达妙 IMU 或改变安装方向，必须重新标定。

**安装 MVS SDK（Linux/WSL）**：

> 版本建议：优先官网当前 **MVS Linux 5.x**；最低建议 **4.6.1+**；本项目代码已用 **MVS 4.1.2.2** 头/库编译通过。NUC 推荐 Ubuntu 22.04/24.04。
> 完整步骤、WSL 转发和排错见 [MVS SDK 安装指南](<docs/MVS_SDK安装指南.md>)；没有 NUC 时可用 [VM 相机开发环境](<docs/VM相机开发环境.md>)。
> **WSL 直连已实测失败**：usbipd 转发后 MVS 在 `MV_CC_OpenDevice` 报 `0x80000301`（U3V 命令通道超时），且 detach 后需物理重插相机才能恢复 Windows。WSL 联调请走 [WSL 相机桥接](<docs/WSL相机桥接.md>)。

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
5. NUC 原生 Ubuntu 直接插 USB3 口即可。WSL 直连需 `usbipd-win`，但本机实测 U3V 相机在 `MV_CC_OpenDevice` 处失败；WSL 请改用 `winbridge` 桥接或先在 Windows 录制。确认用户在 `video`/`plugdev` 组，且 MVS 客户端没有占用相机。

**相机端设置**（`configs/sentry_hik.yaml` 已包含）：

- `BayerRG8`、`Width=1440`、`Height=1080`、`AcquisitionMode=Continuous`、`TriggerMode=Off`；
- `ExposureAuto=Off`、`ExposureTime=2000 us`、`GainAuto=Off`、`Gain=0 dB`、`BalanceWhiteAuto=Off`；
- `AcquisitionFrameRate=120`（可在 NUC 实测后提高到 150~200，注意 USB3 带宽和 CPU）。

**WSL/实车注意**：

- **实机结论**：Windows 原生 MVS 已验证可取图（1440×1080 BayerRG8 @ 120 fps）；WSL 经 usbipd 直连会在 `MV_CC_OpenDevice` 报 `0x80000301`（U3V 24 字节 bulk OUT 超时），且 attach/detach 后需物理重插相机才能恢复 Windows。详见 [WSL 相机桥接](<docs/WSL相机桥接.md>)。
- WSL 联调用 `configs/*_winbridge.yaml` + `tools/wsl_camera_bridge/win_camera_feed.py`；Windows 原生/最终实车用 `configs/*_hik.yaml`。
- **实车只测云台追踪**：`./build/sentry_main configs/sentry_track_winbridge.yaml`（真实 WDU 下位机、`auto_fire=false`；需先只把下位机串口 attach 到 WSL，并启动 Windows 取图；步骤与实测见 [WDU 联调第 8 节](<docs/WDU哨兵上下位机联调.md>)）。
- 用 `./scripts/check_env.sh` 看是否检测到 MVS SDK/海康 USB 设备。
- 若 `MV_CC_OpenDevice` 失败，先关闭 MVS 客户端，检查相机是否被其他进程占用；若刚做过 `usbipd attach/detach`，物理重插相机或换 USB3 口。

### 安全

- `auto_fire` 默认开启，但只在“目标本帧有效 + 弹道可解 + 角度在容差内”时置 fire。
- 实车第一次联调建议先把 `aimer.auto_fire` 改为 `false`，确认云台跟随方向/符号正确后再开火。
- 识别不到目标时发送 `control=false`，下位机应切回手动或扫描。

---

## 5. 日志、调试与降级

- 日志同时写控制台和 `logs/YYYY-MM-DD_HH-MM-SS.log`；可用 `YC_LOG_DIR` 指定目录。
- 默认 1 秒一条摘要：fps、帧数、装甲板数、平均重投影、目标状态、距离、命令角、fire、采集延迟。
- `--display` 或 `debug.show: true` 打开实时调试窗口（需要 DISPLAY/WSLg），显示相机画面与锁定目标，详见下面「实时调试窗口」。
- 目标丢失：Tracker 进入 `temp_lost` 时仍可用预测继续控制，但 `updated=false` 时禁止开火；超过 `max_temp_lost_count` 后发送不控制，下位机回手动。
- 相机 2 秒无帧、串口错误、IMU 无数据都会限频告警，主循环不因单次错误崩溃。
- **Mock 云台状态是静态的**（不模拟低层动力学），所以 Mock 下只有目标接近云台中心时 `fire` 才为 true；这用于验证决策逻辑，不代表实车跟随效果。
- Mock 目标自身有横向和垂直正弦运动（±0.45 m / ±0.2 m），静态云台下 1 Hz 摘要经常刚好落在“命令角超过 2°/3° 容差”的时刻，所以日志里看到 `fire=false` 是正常的；`pipeline_test` 已经断言过 fire 能触发。
  想看逐帧开火判定：`./build/infantry_main configs/infantry.yaml --frames=120 --log-level=debug 2>&1 | grep Aimer`。

### 实时调试窗口（`--display`）

```bash
# 哨兵实车云台追踪（Windows 先运行 tools\wsl_camera_bridge\win_camera_feed.py）
./build/sentry_main configs/sentry_track_winbridge.yaml --display

# 步兵 / Mock / 离线视频回放
./build/infantry_main configs/infantry.yaml --display
./build/auto_aim_offline_test configs/sentry_track_winbridge.yaml data/xxx.avi 300 --display
```

窗口内容：

- **相机实时画面**（无相机时显示 Mock 合成图）；
- **细黄框**：所有已解算的候选装甲板；
- **粗绿框 + `LOCKED`**：当前锁定目标（`tracking`），含大小板类型与距离；
- **粗橙框 + `TEMP LOST`**：短暂丢失时保留的最后锁定位置；
- **顶部 HUD**：`SENTRY/INFANTRY | mode | FPS | latency | armors`，第二行 `TARGET: tracking/temp_lost/lost | dist | yaw | pitch | fire`；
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
- 日志中的 `latency` 是“图像采集时间戳 → 当前处理完”的耗时，不包含串口传输和下位机响应。

---

## 6. 测试

```bash
# 全部自动测试
ctest --test-dir build --output-on-failure

# 单独运行
./build/unit_test
./build/pipeline_test
./build/wdu_sentry_link_test      # Seasky 固定基准帧 + 伪终端链路测试
./build/infantry_main configs/infantry.yaml --frames=300
./build/sentry_main  configs/sentry.yaml  --frames=300

# 真实视频检测/测距（手动，不依赖相机）
./build/detector_video_test configs/infantry.yaml \
  /mnt/e/rm/sp_vision_25-main/assets/demo/demo.avi 200

# 逐帧看每块装甲板的类型/ratio/灯条像素长度/距离，排查误检
./build/detector_video_test configs/infantry_hik.yaml data/test.avi 300 --verbose

# 真实视频全链路回放（检测 -> PnP -> 跟踪 -> 瞄准/开火判定）
./build/auto_aim_offline_test configs/infantry.yaml \
  /mnt/e/rm/sp_vision_25-main/assets/demo/demo.avi 200

# 用当前相机后端录数据（NUC 上配 sentry_hik.yaml；开发机可先用 Mock 验证）
./build/camera_record_test configs/sentry_hik.yaml data/capture_3m.avi 300 120

# 标定采图：保存无损 PNG（交互 s=保存 / u=撤销 / q=退出；详见 docs/相机内参标定.md）
./build/camera_snapshot_test configs/sentry_hik.yaml data/calibration/images board

# WSL 桥接录数据：先在 Windows 端启动 tools/wsl_camera_bridge/win_camera_feed.py，
# 再在 WSL 运行（详见 docs/WSL相机桥接.md）
./build/camera_record_test configs/infantry_winbridge.yaml data/winbridge_cap.avi 300 120

# 生成浏览器可视化页面 + 直接可播放的标注 MP4
./build/visualize_video configs/infantry_hik.yaml data/test.avi 300 \
  --out visualization/test --video visualization/test/annotated.mp4
# 打开 visualization/test/index.html 或 visualization/test/annotated.mp4
```

当前机器没有 `/dev/video*`、`/dev/ttyUSB*`、`/dev/ttyACM*`。海康 MV-CS016-10UC 已实机联调：Windows 原生 MVS 实测 120 fps；WSL 直连受 usbipd U3V 限制，已提供 `winbridge` 桥接并实测 120 fps 接收（见 [WSL 相机桥接](<docs/WSL相机桥接.md>)）。真实 UVC 相机、串口云台、达妙 IMU 仍只做了编译/接口验证；NUC 实车取图与标定仍待完成。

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

推荐走“**NUC/相机端录视频 → 开发机离线调算法**”的闭环，而不是在 WSL 里长期接相机：

1. 在 NUC 上用本仓库的相机后端录真实相机视频（推荐），或直接用 Windows MVS 客户端录像（AVI 默认在 MVS 的 Data 目录，拷到 `data/` 即可）：
   ```bash
   ./build/camera_record_test configs/sentry_hik.yaml data/capture_3m.avi 300 120
   ```
   WSL 联调时可用 `winbridge` 录制：先启动 Windows 端 `python tools\wsl_camera_bridge\win_camera_feed.py --frames 300`，再运行 `./build/camera_record_test configs/infantry_winbridge.yaml data/capture_3m.avi 300 120`。
   1440×1080、锁曝光/增益，尽量包含静止/移动/远近/不同光照/负样本；存在 `data/`（已 gitignore）。
2. 把视频拷到开发机 `~/YC_vision/data/`。
3. 先用 `detector_video_test` 看检测率、PnP 距离、重投影：
   ```bash
   ./build/detector_video_test configs/sentry_hik.yaml data/capture_3m.avi 300
   ```
4. 用 `auto_aim_offline_test` 跑全链路，观察跟踪/瞄准/fire：
   ```bash
   ./build/auto_aim_offline_test configs/sentry_hik.yaml data/capture_3m.avi 300
   ```
5. 用同一段视频对比改前/改后配置；不要只看 demo.avi，也不要只调阈值。
6. 真实标定、动态/实弹测试仍回 NUC 做。

> 当前 `auto_aim_offline_test` 默认云台姿态恒等（适合相机固定、云台不动的录像）。如果录像包含云台旋转，需要额外提供姿态/IMU 时间序列；这属于下一步工具，不要直接把旋转视频的离线 fire 结果当实车精度。

---

## 7. 代码风格与参考

- 采用同济 `/mnt/e/rm/sp_vision_25-main` 的四层结构、命名和注释习惯；仓库内 `.clang-format` 直接取自同济。
- 2 空格缩进、Allman 大括号、类名 CamelCase、函数/成员 `snake_case`、成员变量尾下划线、头文件保护 `AUTO_AIM__...`。
- 参考 `armor.*`、`detector.cpp` 传统视觉、`solver.cpp` PnP、`gimbal` 协议/CRC、`math_tools`、`trajectory`、`thread_safe_queue`、`extended_kalman_filter`、`logger`、`yaml`、`img_tools` 等实现。参考代码为 MIT License（TongjiSuperPower/sp_vision_25），本仓库文件头已注明来源。
- 完整 MIT 许可与版权声明见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。
- 为适配当前机器并兼容 NUC，代码使用 **C++17 + OpenCV + 标准库**，不依赖 Eigen/yaml-cpp/fmt/spdlog；用 `tools::format` 保持同济风格的 `{}` 日志。
- 核心源码已补充“为什么/坐标系/公式/失败条件”级别中文注释；建议配合 [代码阅读指南](<docs/代码阅读指南.md>) 从 `detector.cpp` 开始读。

---

## 8. 当前限制与下一步

**阶段一已实现**：传统二值化检测、颜色分类、IPPE+LM PnP、重投影过滤、世界系 6 维 CV-EKF、单目标跟踪、线性空气阻力弹道、开火判定、步兵/哨兵双入口、Mock/USB/海康工业相机/串口/DM IMU 接口、WDU 哨兵 Seasky 下位机接口（含下位机 IMU 姿态源）。

**明确未实现 / 需后续补**：

- WDU 下位机当前只执行 `0x0001` 的 Yaw 增量；Pitch、开火字段已由上位机发送但下位机尚未接线（详见 [WDU 联调文档](<docs/WDU哨兵上下位机联调.md>)）；

- 数字/兵种分类、YOLOv5/v8n + OpenVINO；
- 整车旋转/装甲切换模型（当前跟踪装甲板中心，装甲切换会跳变）；
- 线性阻力弹道已实现，但 `air_resistance_k`/弹速/枪管偏移仍待实测标定；二次阻力、风、自旋未实现；
- 海康 MV-CS016-10UC 实机取图/标定未在当前环境验证；迈德威视 SDK 实机后端未实现；
- 3v3 真正的多目标并行跟踪（当前是单目标 + 多候选筛选）；
- 实车标定、动态测试、场地调参。

优先级、量化指标和验证方法见 **[docs/待改进与精度提升.md](docs/待改进与精度提升.md)**。

---

## 9. 说明

- 本仓库不修改 `开发文档.md`，不主动 git commit。
- 发现版本不匹配时先跑 `./scripts/check_env.sh`，再核对 `./build/infantry_main --version`。
- 当前 `logs/`、`build/` 已在 `.gitignore` 中忽略。
