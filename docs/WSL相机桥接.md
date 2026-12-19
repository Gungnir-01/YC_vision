# WSL 相机接入测试与桥接方案

> 测试对象：海康机器人 **MV-CS016-10UC**（USB3 Vision，序列号 `DB0159599`）
> 测试日期：2026-12-19
> 目标：把插在笔记本 USB 口的相机接入 WSL2，作为视觉上位机取图环境。

## 0. 结论（先看这里）

1. **`usbipd-win` 能把相机转发进 WSL，WSL 能看到 `2bdf:0001`，但 MVS 打不开相机**：`MV_CC_OpenDevice` 返回 `0x80000301`（`MV_E_USB_WRITE`），失败点是 U3V 引导命令的 24 字节 bulk OUT 在虚拟 USB 总线上 1 秒超时。
2. **相机本身正常**：同一台相机在 Windows 原生 MVS 下可以稳定取图，实测 **1440×1080 BayerRG8 @ 120.0 fps**（60 帧 / 0.492 s）。
3. **这不是 WSL 缺驱动或权限问题**：`/dev/bus/usb` 可访问、MVS 能枚举设备；U3V 走用户态 libusb，卡在 usbipd 的 USB/IP 传输层。上游 [usbipd-win#699](https://github.com/dorssel/usbipd-win/issues/699) 从 2023 年至今仍是 open，现象一致（U3V `read_memory` 在 EP1 超时）。
4. **另一个副作用**：相机 attach 到 WSL 再 detach 后，Windows MVS 也会打不开（同样 `0x80000301`），**必须物理重插/换口**才能恢复。每次尝试 WSL 直连后都要重插，体验很差。
5. **可用方案**：不要把 USB 直通给 WSL，改为 **Windows 原生 MVS 取图 → TCP → WSL 算法**。仓库新增了 `camera.name: winbridge` 后端，实测：
   - Windows 发送 240 帧耗时 2.001 s，**119.96 fps**，186.54 MB/s；
   - WSL 接收 120.54 fps（平均间隔 8.30 ms，最大 23.27 ms）；
   - `camera_record_test` 成功录制 120 帧 AVI，`infantry_main` 成功跑通。
6. 直连 USB3 用于**正式精度/实时性测试**仍应回到 NUC 原生 Ubuntu 或 VM 直通；WSL 桥接适合算法联调、录数据、功能验证。

---

## 1. 测试环境

| 项目 | 实测值 |
|---|---|
| 笔记本系统 | Windows 11 家庭版中文版，Build 26300 |
| WSL | Ubuntu 24.04.5 LTS，WSL2，内核 `6.18.58.1-microsoft-standard-WSL2` |
| usbipd-win | 5.3.0（服务运行中） |
| 海康 MVS | 5.1.1 Build 20261015；SDK `4.9.0.3`（Windows 与 Linux 一致） |
| 相机 | MV-CS016-10UC，VID:PID `2bdf:0001`，S/N `DB0159599`，固件 `V4.5.3` |
| 相机 USB 链路 | SuperSpeed 5000 Mbps，U3V 3 个接口（`ef/05/00`、`ef/05/01`、`ef/05/02`） |
| 关键系统状态 | Windows 原生 MVS 正常；WSL 内 `lsusb` 可见；`/dev/bus/usb` 可读写 |

> 测试中相机 busid 随换口变化：`2-3`（直连根集线器）→ `4-2` → `4-3`（经 Realtek SuperSpeed Hub）。**不要把 busid 写死**，每次以 `usbipd list` 的 `2bdf:0001` 为准。

---

## 2. 测试结果

### 2.1 usbipd 转发与 WSL 枚举：通过

Windows 侧 `usbipd list` 中相机为 `Shared`，执行：

```powershell
usbipd attach --wsl --busid 4-2
```

WSL 侧：

```text
$ lsusb
Bus 002 Device 003: ID 2bdf:0001 Hikrobot MV-CS016-10UC
```

`/dev/bus/usb/002/003` 权限为 `crw-rw-r-- root plugdev`，当前用户在 `plugdev` 组；MVS 安装的 udev 规则 `80-drivers-SDK-2bdf.rules` 也在。相机以 `speed=5000` 的 SuperSpeed 设备出现，说明 USB/IP 转发和枚举是通的。

### 2.2 WSL 内 MVS 打开：失败（核心问题）

用项目自带工具直接取图：

```bash
./build/camera_record_test configs/infantry_hik.yaml /tmp/test.avi 60 120
```

结果：

```text
[Hikrobot] MVS SDK version 4.9.0.3
[Hikrobot] found 1 USB device(s)
[Hikrobot] device[0] model='MV-CS016-10UC' serial='DB0159599'
[record] fatal: MV_CC_OpenDevice (检查相机是否被 MVS 客户端占用) failed, MVS error code=-2147482879
```

`-2147482879` 即 `0x80000301`；按 `/opt/MVS/include/MvErrorDefine.h`：

| 错误码 | 名称 | 含义 |
|---|---|---|
| `0x80000301` | `MV_E_USB_WRITE` | 写 USB 失败 |
| `0x80000302` | `MV_E_USB_DEVICE` | 设备异常（枚举阶段常见于设备节点不可访问） |
| `0x80000304` | `MV_E_USB_BANDWIDTH` | 带宽不足 |
| `0x80000305` | `MV_E_USB_DRIVER` | 驱动不匹配/未安装 |

MVS SDK 日志（`/var/log/MVS/MvSdkLog/SDK_00.log`）：

```text
[ConnectDevice]Connect Device begin
[ReadMemUnit]Write Sync Data failed! RetLen[-7], SendLen[24]
[ReadMemUnit]Write Sync Data failed! RetLen[-7], SendLen[24]
[ConnectDevice]Get MaxDeviceResponseTime failed, Ret[0x80000301]
[ConnectDevice]Connect device failed, Ret[0x80000301]
[OpenDevice]Open device failed! ... Ret[0x80000301]
```

`RetLen[-7]` 对应 libusb 的 `LIBUSB_ERROR_TIMEOUT = -7`。打开设备时的 libusb debug 顺序：

1. 枚举成功，打开 `2.3`；
2. `libusb_claim_interface(0)` 成功；
3. `libusb_reset_device()`；
4. 重新 claim interface 0，`libusb_clear_halt(0x83)`；
5. 提交第一个 24 字节 bulk OUT（U3V 的 `READMEM` 引导命令，读取 `MaxDeviceResponseTime`）；
6. 1 秒后超时取消；`dmesg` 显示 `vhci_hcd: unlink->seqnum ... urb->status -104`。

也就是说：**设备描述符、配置、控制传输都能过；第一个 U3V 命令 bulk OUT 卡死**。

补充实验（均无效）：

| 实验 | 结果 |
|---|---|
| 跳过 `libusb_reset_device()` | 仍超时 |
| 跳过 `libusb_clear_halt()` | 仍超时 |
| 同时跳过 reset + clear_halt | 仍超时 |
| reset 后额外等待 1.5 s | 仍超时 |
| 关闭残留 MVS 客户端/进程 | 仍超时 |
| 相机换到经 Hub 的另一个 USB3 口 | 仍超时（Windows 原生正常） |

### 2.3 Windows 原生基线：通过

用 MVS 5.1.1 自带 Python Wrapper 在 Windows 上直接打开同一台相机并取证（脚本见 `logs/wsl_camera_diag/win_mvs_baseline.py`）：

```text
device[0] model='MV-CS016-10UC' serial='DB0159599'
MV_CC_OpenDevice ret=0x00000000
MV_CC_StartGrabbing ret=0x00000000
first frame: 1440x1080, frame_len=1555200, pixel_type=0x01080009 (BayerRG8)
got 60 frames in 0.492s, avg 120.0 fps
min/avg/max interval = 8.278 / 8.335 / 8.418 ms
```

配置与实车 YAML 一致：`BayerRG8`、`1440×1080`、`ExposureAuto=Off`、`ExposureTime=2000 us`、`GainAuto=Off`、`Gain=0 dB`、`AcquisitionFrameRate=120`。

结论：**相机、镜头、USB3 线、Windows MVS 和曝光/增益设置都正常**；问题只在 USB/IP 转发路径。

> 说明：首次接触相机时 Windows 原生 MVS 也报过 `0x80000301`，当时相机处于此前 USB/IP 实验后的“卡住”状态。物理重插/换口后恢复。见 2.4。

### 2.4 attach/detach 后相机状态：需要物理重插

实测流程：

1. Windows 原生 MVS 正常（120 fps）；
2. `usbipd attach` 到 WSL，WSL 打开失败（2.2）；
3. `usbipd detach`，相机回到 Windows；
4. **不物理重插**，直接跑 Windows 原生 MVS：`MV_CC_OpenDevice` 返回 `0x80000301`；
5. 物理重插/换口后，Windows 原生 MVS 恢复 120 fps。

因此：**每次尝试 USB/IP 直连后，都要物理重插相机才能恢复 Windows 使用**。这一点对“反复试验 WSL 直连”很不友好，也和上游 UVC 相机 detach 后需要重插的 #1556 类似；U3V 下具体根因未在公开 issue 中确认，但现象可稳定复现。

### 2.5 Windows→WSL 桥接：通过

采用“Windows 取图，WSL 做算法”的方向，实测结果：

| 指标 | 结果 |
|---|---|
| 发送帧数 | 240 |
| Windows 发送耗时 | 2.001 s |
| 发送帧率 | **119.96 fps** |
| 发送带宽 | **186.54 MB/s**（每帧 1,555,200 B） |
| WSL 接收帧率 | **120.54 fps** |
| WSL 到达间隔 | min/avg/max = 1.06 / 8.30 / 23.27 ms |
| 丢帧/坏帧 | 0 |
| `camera_record_test` | 120 帧，AVI（Motion JPEG，1440×1080）生成成功 |
| `infantry_main` | 120 帧跑通，无崩溃（画面为暗场/镜头盖，检测 0 属正常） |
| `sentry_main` | 60 帧跑通，无崩溃 |
| 单元/集成测试 | `ctest` 5/5 通过 |

网络条件：Windows 连接 WSL 的 `127.0.0.1:5720`（WSL2 localhost forwarding），实测 TCP 吞吐 > 500 MB/s，120 fps 原始 Bayer 带宽约 187 MB/s，余量充足。方向为 **Windows 主动连 WSL 监听端口**，因此不需要改 Windows 入站防火墙。

### 2.6 实车哨兵云台追踪补充（2026-12-19）

- 新增 `configs/sentry_track_winbridge.yaml`：真实 WDU 下位机、`gimbal.mock: false`、`aimer.auto_fire: false`，只测 Yaw 追踪。
- 实测：相机约 30 fps；下位机串口按 by-id 打开；日志出现 `target=tracking`、`armors=1`、Yaw 命令约 `-1.7~-3.5°`，实车确认**跟随方向正确**，`fire=false`。完整步骤、串口 by-id 和日志见 [WDU 哨兵上下位机联调](WDU哨兵上下位机联调.md)。
- 实时窗口：`./build/sentry_main configs/sentry_track_winbridge.yaml --display` 会显示相机画面、候选框、绿色 `LOCKED` 锁定框（短暂丢失为橙色 `TEMP LOST`）和 HUD；`q`/`ESC` 退出。画面可离线用 `auto_aim_offline_test ... --display` 复用同一渲染。
- 联调中发现并修复：**Bayer 顺序**。`BayerRG8`（RGGB）必须映射到 OpenCV `COLOR_BayerBG2BGR`；原 `COLOR_BayerRG2BGR` 会把 R/B 互换，使蓝色灯条显示成红色。`io/hikrobot_camera.cpp` 和 `io/winbridge_camera.cpp` 已同步修正。
- 本次低照度环境：2 ms/0 dB 全黑，需 30 ms/10 dB；纯蓝灯灰度仅约 20~29，测试配置临时用 `detector.threshold: 20`。**该曝光/阈值只适用于本次环境，换场地后必须重调。**

---

## 3. 问题根因分析

### 3.1 直接原因：U3V 命令通道在 usbipd 下超时

MV-CS016-10UC 是 USB3 Vision 相机。U3V 打开流程不是“打开 V4L2 节点”，而是：

1. libusb 打开设备、claim interface；
2. 通过 bulk OUT 发送 `READMEM` 等 U3V 控制命令，读取相机引导寄存器；
3. 再建立 GenICam/事件/取流通道。

第 2 步的 24 字节 bulk OUT 在 `vhci_hcd` 虚拟总线上 1 s 内没有完成，导致 `Get MaxDeviceResponseTime` 失败，MVS 报 `MV_E_USB_WRITE`。

上游对应问题：

- [dorssel/usbipd-win#699](https://github.com/dorssel/usbipd-win/issues/699)：USB3 Vision 相机经 usbipd 后，Aravis 在 `UvDevice::read_memory` 报 `LIBUSB_ERROR_TIMEOUT`，debug 包同样是 24 字节 `READMEM_CMD`；维护者确认“配置后写 endpoint 1 命令超时”，2023 年至今 open，无修复。
- [#1278](https://github.com/dorssel/usbipd-win/issues/1278)：Basler U3V 相机经 usbipd 可枚举但取流失败。
- [#1542](https://github.com/dorssel/usbipd-win/issues/1542)：SuperSpeed 设备在 `SET_CONFIGURATION` 后控制传输超时，说明 SuperSpeed 配置后的传输问题在 5.3.0 仍存在。
- 也有少量 U3V 成功个例（如 Basler 在 WSL2 的 pypylon 讨论），但没找到 Hikrobot/MVS 经 usbipd 的公开成功案例，也没有可复现的通用配置。

### 3.2 排除项

- **不是权限**：`/dev/bus/usb` 可读写，用户组/udev 正常；如果 MVS 枚举阶段报 `0x80000302`，才优先查设备节点访问。本次测试的代理沙箱曾拦截 `/dev/bus/usb` 访问，放开后枚举立即成功；普通 WSL 终端不会经过该沙箱。
- **不是 WSL 没装 USB 驱动**：U3V 用用户态 libusb，不依赖 V4L2 内核驱动；`vhci_hcd` 已由 usbipd 自动加载。
- **不是相机故障**：Windows 原生 120 fps 已证。
- **不是 MVS 客户端占用**：已关闭 MVS GUI/残留进程，仍失败。
- **USBPcap**：Windows 相机设备栈中确实有 `\Driver\USBPcap`（`usbipd` 也提示不兼容），但本次按用户要求未卸载；上游 #924 报告移除 USBPcap 后 U3V bulk 问题仍在，因此它不是主因。若要做对照实验，可临时移除，但不要把它当作首选修复。
- **USB2 降速**：本机未做；#699 的相机很可能已经在 USB2 总线（Bus 001）上仍超时，因此不作为推荐方案。

### 3.3 相机卡住的可能原因

usbipd detach 时，设备没有像正常关闭那样被重置/停流。U3V 相机在异常释放后可能停在无法响应引导命令的状态，Windows 重新枚举后仍不恢复，直到断电重插。这与 usbipd 对 UVC 相机 detach 后“必须物理重插”的已知问题（#1556 / PR #1555）表现一致；U3V 场景尚未见上游修复。

---

## 4. 解决方案

### 4.1 推荐：WSL 侧用 `winbridge` 后端（已实现并实测）

数据流：

```text
Windows 原生 MVS SDK（相机 120 fps、BayerRG8、锁曝光/增益）
  └─ tools\wsl_camera_bridge\win_camera_feed.py
       └─ TCP 127.0.0.1:5720（WSL2 localhost forwarding）
            └─ WSL: io::WinBridgeCamera → Camera → Detector/Solver/Tracker/Aimer
```

**Windows 端**（Windows Python 3.12，MVS 已安装；关闭 Windows MVS 客户端）：

```powershell
cd \\wsl.localhost\Ubuntu-24.04\home\jesse\YC_vision
C:\Users\Jesse\AppData\Local\Programs\Python\Python312\python.exe `
  tools\wsl_camera_bridge\win_camera_feed.py
```

- 脚本会打开相机、设置 `1440×1080 / BayerRG8 / 120 fps / 2000 us / 0 dB`，然后在 `127.0.0.1:5720` 等待 WSL 程序监听。
- 可用 `--frames 120` 发完自动退出；`--frames 0`（默认）持续发送到 `Ctrl-C`。
- 可用 `--fps`、`--exposure-us`、`--gain`、`--serial`、`--port`、`--mvs-root` 调整。
- 启动顺序：**先启动 Windows 端脚本，再启动 WSL 程序**；脚本会重试连接（默认 30 s），所以反过来只要在超时内启动也可。

**WSL 端**（使用新配置）：

```bash
# 步兵/哨兵实时识别
./build/infantry_main configs/infantry_winbridge.yaml
./build/sentry_main   configs/sentry_winbridge.yaml

# 录数据（录制期间 Windows 脚本需持续运行；发完 --frames 后脚本退出）
./build/camera_record_test configs/infantry_winbridge.yaml data/winbridge_cap.avi 300 120
```

配置项（`configs/*_winbridge.yaml`）：

```yaml
camera:
  name: winbridge
  winbridge:
    port: 5720
    width: 1440
    height: 1080
    pixel_format: BayerRG8   # BayerRG8/GR8/GB8/BG8
    timeout_ms: 1000
```

- `winbridge` 只替代“取图”；检测、PnP、跟踪、瞄准、串口和 Mock 逻辑与 `hikrobot` 配置完全一致。
- 曝光/增益/帧率由 Windows 端脚本参数决定，**不在 YAML 里生效**；如需改曝光，改 Windows 命令参数。后续可扩展为协议下发参数。
- 只支持 8-bit Bayer，单客户端；`timestamp` 是 WSL 收到帧后的 `steady_clock` 时间（与现有 Hik 后端“取到帧后打时间戳”的口径一致，不是曝光起点）。

**已验证的日志/产物**：

- `logs/wsl_camera_diag/win_mvs_baseline3.log`、`win_baseline3/win_mvs_baseline.json`：Windows 原生 120 fps 基线；
- `logs/wsl_camera_diag/wsl_camera_record_test_after_replug.log`、`wsl_libusb_debug.log`：WSL 直连失败证据；
- `logs/wsl_camera_diag/win_camera_feed_run3.log` / `bridge_run3/`：240 帧桥接吞吐；
- `logs/wsl_camera_diag/winbridge_capture.avi`、`wsl_winbridge_camera_record.log`、`wsl_winbridge_infantry_main.log`、`wsl_winbridge_sentry_main.log`：集成验证。

### 4.2 离线录制流程

如果只是调传统视觉，不需要实时桥接：在 Windows 上用 MVS 客户端或 `win_camera_feed.py` 录成 AVI/原始帧，再拷到 WSL `data/`，用现有 `detector_video_test` / `auto_aim_offline_test` 离线调参。这是最稳、最不影响相机状态的路线。

### 4.3 想要“真正直连 USB3”的场景

- **NUC 原生 Ubuntu**：最终实车、标定、动态/实弹测试按原计划走原生 USB3；这是最可靠的。
- **VMware Ubuntu 24.04 直通**：仓库已有 [VM 相机开发环境](<VM相机开发环境.md>)，VM 的 USB3 直通在部分机器上可用，但同样可能受 USB 控制器/相机兼容性影响；可用来对比。
- **WSL 直连**：建议持续关注 usbipd-win 对 SuperSpeed/U3V 的修复（如 VBoxUSB bulk 相关 PR）；版本更新后可重新测试。不建议把正式比赛链路建立在 usbipd U3V 上。

### 4.4 如果仍想尝试直连（排查/实验用）

管理员 PowerShell：

```powershell
usbipd list
# 若 USBPcap 警告导致无法 bind，按提示加 --force
usbipd bind --busid <BUSID> --force
usbipd attach --wsl --busid <BUSID>
```

WSL：

```bash
lsusb | grep -i 2bdf
./build/camera_record_test configs/infantry_hik.yaml data/direct_test.avi 60 120
```

测试完/恢复 Windows：

```powershell
usbipd detach --busid <BUSID>
# 若 Windows MVS 报 0x80000301，物理拔插相机或换 USB3 口
```

可选对照（不保证有效，且需要管理员）：

- 临时移除 USBPcap（先备份/可恢复）；
- 把相机接到 USB2 Hub/口（降到 480 Mbps；#699 提示可能无效）；
- 更新 MVS 到 5.1.2 / 尝试其他版本；
- 换一台 Windows 电脑验证相机与线缆。

---

## 5. 复现命令与测试方法

### 5.1 Windows 原生基线

```powershell
# 在 Windows 上，使用 MVS 自带 Python Wrapper
C:\Users\Jesse\AppData\Local\Programs\Python\Python312\python.exe `
  logs\wsl_camera_diag\win_mvs_baseline.py `
  C:\Users\Jesse\AppData\Local\Temp\wsl_camera_diag
```

> 该脚本会打印 SDK 版本、设备模型/序列号、各配置项返回码、60 帧间隔与平均 fps。

### 5.2 WSL 直连失败复现

```bash
./build/camera_record_test configs/infantry_hik.yaml data/direct_test.avi 60 120
tail -n 30 /var/log/MVS/MvSdkLog/SDK_00.log
dmesg | tail -n 20
```

### 5.3 桥接复现

```powershell
# 终端 A（Windows）：先启动，等待 WSL 监听
python tools\wsl_camera_bridge\win_camera_feed.py --frames 240 --fps 120
```

```bash
# 终端 B（WSL）
./build/camera_record_test configs/infantry_winbridge.yaml data/winbridge_cap.avi 240 120
```

期望：Windows 端 `send_fps≈120`、约 186 MB/s；WSL 端 `camera_record_test` 保存 240 帧，无报错。

---

## 6. 限制与后续改进

- **不是真 USB 直通**：相机在 Windows 侧被 MVS 独占，WSL 不能同时用 MVS/GUI 打开；Windows 侧必须保持登录/唤醒。
- **时延/抖动**：实测 120 fps 吞吐和间隔足够；但未测“曝光起点→算法”的端到端时延，且 WSL 虚拟化/调度与 NUC 原生不同，**不能替代最终实时性/精度验收**。
- **配置分散**：曝光/增益/帧率目前由 Windows 脚本参数控制，YAML 中仅注释说明；后续可在协议里下发给 Windows 端。
- **单客户端/仅 8-bit Bayer**：满足 CS016 当前需求；如需其他像素格式/多相机，需要扩展协议。
- **连接/退出语义**：WSL 程序退出后，Windows 端会因对端关闭而结束；再次测试需重启脚本。`camera_record_test` 的 `--frames` 应不大于 Windows 端 `--frames`（否则录不够帧）。
- **上游修复**：若未来 usbipd-win 修复 U3V bulk 传输，可重新评估 `configs/*_hik.yaml` 直连；届时应重新做 120/249 fps 的丢帧、时延和稳定性测试。

---

## 7. 参考

- Microsoft WSL USB 文档：<https://learn.microsoft.com/windows/wsl/connect-usb>
- usbipd-win：#699（U3V read_memory 超时）、#1278（Basler U3V 失败）、#1542（SuperSpeed 配置后超时）、#924（USBPcap/VBoxUSB bulk）
- Basler pypylon #581（U3V 在 WSL2 的成功个例）
- 仓库内：[MVS SDK 安装指南](<MVS_SDK安装指南.md>)、[VM 相机开发环境](<VM相机开发环境.md>)、[WSL 桥接工具](../tools/wsl_camera_bridge/README.md)
