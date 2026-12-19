# 海康 MVS SDK 安装指南（Linux / WSL）

> 适用相机：海康机器人 **MV-CS016-10UC**（USB3.0，IMX273，1440×1080，BayerRG8）
> 适用项目：`YC_vision` 的 `io/hikrobot_camera.*`
> 相机硬件手册：你提供的《USB3.0 工业面阵相机用户手册 V3.0.3》是**相机使用手册**，不是 MVS SDK 的版本号；SDK 以海康官网下载中心为准。

---

## 1. 版本选择结论

| 项目 | 建议 |
|---|---|
| 操作系统 | **NUC 原生 Ubuntu 22.04 / 24.04** 最稳；当前开发机是 WSL Ubuntu 24.04（MVS 5.1.1 已安装，但 usbipd 直连 U3V 失败，见 [WSL 相机桥接](<WSL相机桥接.md>)） |
| SDK 大版本 | 官网当前 **MVS Linux 5.x**（例如 MVS V5.1.1 / Build 2026 年；下载页会持续更新） |
| 最低可用 | **MVS 4.6.1 及以上**；本项目代码已用 **MVS 4.1.2.2** 的头文件/库编译通过，说明所用 API 在 4.1.2.2 已存在 |
| 不建议 | 2.x / 3.x 老版本；Ubuntu 26.04 上强行装旧包；只装 Runtime 不装完整 MVS |
| 架构 | **Linux x86_64**（NUC/开发机都是 x86_64） |
| 两端一致性 | 如果开发机和 NUC 都装，尽量用**同一版本** MVS |
| 安装包 | 优先下载**完整 MVS Linux 安装包**（客户端 + SDK + 头文件 + 库 + Demo），不要只装 SDK Runtime 组件 |

> 为什么推荐新版本：MVS 5.x 对新相机/新固件、Ubuntu 22.04/24.04 支持更完整；本项目用到的 `MV_CC_GetImageBuffer`、`MV_CC_FreeImageBuffer`、`MV_CC_GetIntValueEx`、`MV_CC_SetIntValueEx` 等接口在 4.1.2.2 就已存在，所以新版本不存在“接口不够”的问题。

**官方下载入口**：[海康机器人机器视觉下载中心](https://www.hikrobotics.com/cn/machinevision/service/download/?map%5Bmodule%3A%5B0%5D%5D)

> 下载页是动态加载的；在“软件 → 操作系统 Linux → 产品系列（面阵相机/全部）”里找 **MVS**，选择 Linux x86_64 安装包。不要从第三方网盘下载来路不明的 SDK。

---

> 没有 NUC、只有一台笔记本 + VMware 的情况，见 [VM 相机开发环境](VM相机开发环境.md)。

## 2. 推荐安装位置

### 2.1 首选：NUC 原生 Ubuntu

真实取图、曝光确认、标定、动态/实弹测试都在 NUC 上做。

原因：

- 相机是 USB3 Vision，带宽 1440×1080 BayerRG8 @120 fps ≈ 187 MB/s，@200 fps ≈ 311 MB/s；
- WSL 的 USB/IP 转发带宽和延迟不稳定，不适合做精度测试；本机实测 U3V 相机甚至无法在 WSL 内 `OpenDevice`（`0x80000301`）；
- NUC 原生 Ubuntu 直接插 USB3 口，MVS 驱动/udev 支持最好。

### 2.2 开发机 WSL：编译验证 + winbridge 联调

当前开发机是 WSL Ubuntu 24.04，MVS 5.1.1（SDK 4.9.0.3）已安装，可参与编译；Windows 原生 MVS 已实测 120 fps。**WSL 内通过 usbipd 直连 U3V 相机会在 `MV_CC_OpenDevice` 处超时**，联调请用 [WSL 相机桥接](<WSL相机桥接.md>)（`winbridge`）。**不要把 WSL 的取图结果当作实车精度依据**。

如果开发机只是写代码/跑 Mock/离线视频，**完全不需要装 MVS SDK**；跑 `winbridge` 只需要 Windows 侧 MVS。

---

## 3. NUC 安装步骤（推荐路径）

### 3.1 确认系统

```bash
lsb_release -a
uname -m          # 应为 x86_64
g++ --version     # >= 9
cmake --version   # >= 3.16
pkg-config --modversion opencv4   # >= 4.5
```

### 3.2 安装编译依赖

```bash
sudo apt update
sudo apt install -y build-essential cmake libopencv-dev
```

### 3.3 安装 MVS Linux 包

从官网下载 Linux x86_64 MVS 安装包，按包类型安装（不同 MVS 版本可能是 `.deb`、`.run` 或 `.tar.gz`）：

**deb：**

```bash
sudo dpkg -i ./MVS-*.deb
sudo apt-get -f install
```

**run：**

```bash
chmod +x ./MVS-*.run
sudo ./MVS-*.run
```

**tar.gz：**

```bash
tar -xzf ./MVS-*.tar.gz
cd MVS-*
sudo ./install.sh     # 以包内实际脚本名为准
```

默认安装路径通常是 `/opt/MVS`。

### 3.4 验证安装

```bash
ls /opt/MVS/include/MvCameraControl.h
ls /opt/MVS/lib/64/libMvCameraControl.so
ls /opt/MVS/bin/MVS 2>/dev/null || true
```

设置运行库路径（建议写入 `~/.bashrc`）：

```bash
export LD_LIBRARY_PATH=/opt/MVS/lib/64:$LD_LIBRARY_PATH
export MVCAM_COMMON_RUNENV=/opt/MVS/lib/64
```

重新登录或 `source ~/.bashrc`。

### 3.5 确认相机被枚举

1. 用 USB3 线把相机接到 NUC 的 USB3 口（不要接 USB2 Hub）；
2. 运行 MVS 客户端（应用菜单或 `/opt/MVS/bin/MVS`，以实际路径为准）；
3. 能枚举、能预览、能改曝光/像素格式 → SDK/驱动正常；
4. 关闭 MVS 客户端（相机会被独占）。

如果找不到相机：

```bash
lsusb | grep -iE '2bdf|hikrobot|hikvision'
```

没有设备：检查 USB3 线/供电/端口；WSL 需要 `usbipd` 转发。

### 3.6 编译本仓库

```bash
cd ~/YC_vision
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMVS_SDK_ROOT=/opt/MVS
cmake --build build -j"$(nproc)"
./scripts/check_env.sh
```

CMake 应打印：

```text
Hikrobot MVS SDK found
  include: /opt/MVS/include
  library: /opt/MVS/lib/64/libMvCameraControl.so
```

### 3.7 先验证取图，再接云台/IMU

[configs/sentry_hik.yaml](../configs/sentry_hik.yaml) 默认：

- `camera.name: hikrobot`
- `gimbal.mock: true`
- `imu.name: seasky`（`gimbal.mock: true` 时姿态为恒等；接实车需 `gimbal.mock: false`）

先只验证相机：

```bash
mkdir -p data
./build/camera_record_test configs/sentry_hik.yaml data/capture_test.avi 120 120
./build/sentry_main configs/sentry_hik.yaml --frames=300
```

日志应包含：

```text
[Hikrobot] opened model='MV-CS016-10UC' ...
[Hikrobot] ... 1440x1080 format=BayerRG8 exposure=2000 us gain=0.0 dB fps=120.0
```

确认图像颜色、曝光和 120 fps 稳定后，再改：

```yaml
gimbal:
  mock: false
imu:
  name: dm
```

---

## 4. 开发机 WSL 安装（可选）

### 4.1 只编译、不接相机

如果只是想让 `io/hikrobot_camera.cpp` 参与编译：

```bash
# 在 WSL 中安装 Linux 版 MVS，默认 /opt/MVS
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMVS_SDK_ROOT=/opt/MVS
cmake --build build -j"$(nproc)"
```

没有相机或相机未接入 WSL 时运行 `sentry_hik.yaml` 会报 `MV_CC_EnumDevices` 失败，这是**预期**，不影响编译验证；本机 WSL 联调请用 `configs/*_winbridge.yaml`。

### 4.2 WSL 直连 USB3 相机（本机实测失败；改用 winbridge）

> **实测结论（2026-12-19，MV-CS016-10UC + usbipd-win 5.3.0 + WSL2 Ubuntu 24.04）**：
> usbipd 能绑定/attach，`lsusb` 能看到 `2bdf:0001`，MVS 也能枚举；但 `MV_CC_OpenDevice` 在 U3V 引导命令的 24 字节 bulk OUT 处超时，返回 `0x80000301`（`MV_E_USB_WRITE`）。同一台相机在 Windows 原生 MVS 下正常 120 fps。attach 后再 detach，Windows MVS 也会暂时打不开，需要物理重插相机才能恢复。
>
> 失败原因与可用替代方案见 [WSL 相机桥接](<WSL相机桥接.md>)；WSL 联调请使用 `configs/*_winbridge.yaml` + `tools/wsl_camera_bridge/win_camera_feed.py`，不要把正式链路建立在 usbipd U3V 上。

如需复现/排查，Windows 管理员 PowerShell：

```powershell
usbipd list
usbipd bind --busid <相机的BUSID> --force   # USBPcap 警告时按提示加 --force
usbipd attach --wsl --busid <相机的BUSID>
```

WSL 内：

```bash
lsusb               # 应看到 Hikrobot / 2bdf
./build/camera_record_test configs/sentry_hik.yaml data/quick.avi 120 60   # 本机会报 0x80000301
```

测试后恢复 Windows：

```powershell
usbipd detach --busid <相机的BUSID>
# 若 MVS 仍报 0x80000301：物理拔插相机或换 USB3 口
```

> 真实精度/实时性测试仍回 NUC 原生 Ubuntu；WSL 侧用 winbridge 只做联调与录数据。

---

## 5. 为什么不能只装 “SDK Runtime”？

海康的下载页可能同时提供：

- **MVS 客户端**：相机调试、预览、固件升级；
- **SDK Runtime 组件**：运行库更新；
- **SDK 开发包**：头文件、库、Demo。

编译需要：

- `MvCameraControl.h` 等头文件；
- `libMvCameraControl.so`；
- CMake 能找到它们。

最稳的做法是安装**完整 MVS Linux 包**；如果只装 Runtime 组件，可能只有运行库没有头文件，导致 CMake 找不到 `MvCameraControl.h`。

---

## 6. 常见问题

| 现象 | 排查 |
|---|---|
| CMake 打印 `MVS not found` | 确认 `/opt/MVS/include/MvCameraControl.h` 存在；用 `-DMVS_SDK_ROOT=/opt/MVS` 重新 configure |
| `MV_CC_EnumDevices` 失败（负数错误码） | USB3 线/供电/USB3 口；`lsusb`；WSL 用 usbipd；MVS 客户端是否占用；`LD_LIBRARY_PATH` 是否包含 `/opt/MVS/lib/64` |
| `MV_CC_OpenDevice` 失败 | 关闭 MVS 客户端；检查权限/udev；换 USB3 口 |
| 能预览但程序取流失败 | 程序启动前关闭 MVS 客户端；确认 `camera.hikrobot.pixel_format: BayerRG8` |
| 图像颜色红蓝反了 | 检查 Bayer 模式/白平衡；本代码按 `PixelType_Gvsp_BayerRG8` 转 BGR |
| 只有几帧/花屏 | 降低 fps/ROI；检查 USB3 带宽；MJPG 与 Bayer 带宽不同 |
| 头文件在 VS Code 仍红 | 重新 `cmake` 生成 `compile_commands.json`，重置 IntelliSense；确认选择 Linux 配置 |
| NUC 上编译找不到 OpenCV | 安装 `libopencv-dev`，确认 `pkg-config --modversion opencv4 >= 4.5` |

---

## 7. 版本与代码的对应关系

本项目 Hik 后端使用：

- `MV_CC_EnumDevices` / `MV_CC_CreateHandle` / `MV_CC_OpenDevice`
- `MV_CC_SetEnumValueByString` / `MV_CC_SetIntValueEx` / `MV_CC_SetFloatValue` / `MV_CC_SetBoolValue`
- `MV_CC_SetImageNodeNum` / `MV_CC_StartGrabbing`
- `MV_CC_GetImageBuffer` / `MV_CC_FreeImageBuffer`
- `MV_CC_GetIntValueEx` / `MV_CC_GetFloatValue`

这些接口在 **MVS 4.1.2.2** 已可用；当前代码也已在参考 SDK 4.1.2.2 上编译通过。推荐新版本是为了新相机兼容性和系统支持，而不是代码硬性要求 5.x。

启动相机时日志会打印 `MV_CC_GetSDKVersion()` 解析出的 SDK 版本，方便现场确认装的是哪一版。

---

## 8. 一句话流程

```text
NUC 原生 Ubuntu 22.04/24.04
  → 安装官方完整 MVS Linux x86_64（推荐当前 5.x，最低 4.6.1+）
  → /opt/MVS 验证头文件+库
  → cmake -DMVS_SDK_ROOT=/opt/MVS
  → MVS 客户端预览，关闭客户端
  → camera_record_test / sentry_main 验证取图
  → 关 gimbal.mock、确认 imu.name=seasky（下位机 IMU；达妙可选 dm）
  → 标定内参/外参
```

开发机则可以继续 **Mock + 离线视频** 打磨传统视觉，不强制安装 MVS。
