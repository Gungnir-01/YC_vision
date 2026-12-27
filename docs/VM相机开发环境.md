# VM（Ubuntu 24.04）相机开发环境指南

> 场景：现在已有比赛使用的上位机（NUC 原生 Ubuntu），海康 MV-CS016-10UC 相机直接接上位机；开发机是 WSL，电脑上有 VMware + Ubuntu 24.04 虚拟机。
>
> 结论：**已有比赛上位机时，优先把相机直接接到上位机（NUC 原生 Ubuntu）完成采集、标定与复测。** 本文的 VM 方案仅作为**暂时没有上位机**时的临时替代，用来接相机、录数据、打磨传统视觉；最终精度/实时性仍要回上位机复测。
>
> 2026-12-19 更新：当时本机实测 **WSL 直连 U3V 相机失败**（`MV_CC_OpenDevice` 报 `0x80000301`，且 detach 后需物理重插相机），因此 WSL 不用于相机采集；现在相机采集、标定与实车联调统一在比赛上位机直连完成，VM 直通方案仅作无上位机时的临时替代。

---

## 1. 什么时候用 VM，而不是直连上位机？

| 方案 | 相机接入 | 适合 |
|---|---|---|
| **比赛上位机（NUC 原生 Ubuntu）** | USB3 直插 | **首选：正式采集、标定、实时性/精度测试、比赛** |
| **VMware/VirtualBox + Ubuntu 24.04** | USB3 直通 | **暂时没有上位机时的临时替代：采数据、调传统视觉、做静态实验** |
| WSL | 不接相机（直连 U3V 实测失败） | 编码、Mock、离线/编译验证 |

**已有比赛上位机时，把相机直接接在上位机上，不需要开 VM。** 只有在暂时拿不到上位机、手上又有 Ubuntu 24.04 VM 时，才把 **VM 当作临时“相机开发机”**：

```text
Windows 宿主机
  └─ VMware + Ubuntu 24.04 + MVS Linux 5.x
       └─ USB3 直通 MV-CS016-10UC
            ├─ MVS 客户端预览
            ├─ camera_record_test 录数据
            └─ sentry_main / offline_test 跑算法
```

---

## 2. VM 软件与硬件设置

### 2.1 VMware Workstation/Player

1. 关闭 VM；
2. 编辑虚拟机设置：
   - **USB 控制器**：勾选 USB 3.1（或 USB 3.0/xHCI），不要只留 USB 2.0；
   - 处理器：≥ 4 核（建议 8 核）；
   - 内存：≥ 8 GB；
   - 硬盘：≥ 40 GB（录像会占空间）；
   - 3D 加速：可以关闭或保持默认，相机取图不依赖它；
3. 启动 Ubuntu 24.04；
4. 安装 VMware Tools / open-vm-tools：

```bash
sudo apt update
sudo apt install -y open-vm-tools open-vm-tools-desktop
```

5. 确认系统：

```bash
lsb_release -a          # Ubuntu 24.04
uname -m                # x86_64
```

### 2.2 宿主机准备

- 关闭 Windows 上的 MVS 客户端（如果装了），避免占用相机；
- 相机接笔记本 **USB3 口**，不要接 USB2 Hub；
- 记下相机型号/序列号（MVS 里能看）。

### 2.3 把相机接进 VM

1. 相机插在宿主机 USB3 口；
2. 在 VMware 菜单：`VM` → `Removable Devices` → 找到 `Hikrobot Camera` / `MV-CS016-10UC` → `Connect (Disconnect from Host)`；
3. VM 内执行：

```bash
lsusb | grep -iE '2bdf|hikrobot|hikvision'
```

应看到 Hikrobot（VID 通常是 `2bdf`）。

如果 VMware 菜单里看不到设备：

- 确认 VM 的 USB 控制器是 USB 3.1；
- 换一个 USB3 口；
- 关闭宿主机 MVS 客户端/相机相关进程；
- 重新插拔相机；
- 更新 VMware Tools。

---

## 3. 在 Ubuntu 24.04 中安装 MVS

版本选择：

- 官网当前 **MVS Linux 5.x**（x86_64 完整包）优先；
- 最低建议 4.6.1+；
- 本项目代码已用 **MVS 4.1.2.2** 头/库编译通过，所以 API 不是问题；
- 完整安装包路径默认 `/opt/MVS`。

下载：[海康机器人下载中心](https://www.hikrobotics.com/cn/machinevision/service/download/?map%5Bmodule%3A%5B0%5D%5D)

安装：

```bash
# 依赖
sudo apt update
sudo apt install -y build-essential cmake libopencv-dev

# .deb
sudo dpkg -i ./MVS-*.deb
sudo apt-get -f install

# .run
# chmod +x ./MVS-*.run && sudo ./MVS-*.run

# .tar.gz（以包内 install.sh 为准）
# tar -xzf ./MVS-*.tar.gz && cd MVS-* && sudo ./install.sh
```

验证：

```bash
ls /opt/MVS/include/MvCameraControl.h
ls /opt/MVS/lib/64/libMvCameraControl.so

export LD_LIBRARY_PATH=/opt/MVS/lib/64:$LD_LIBRARY_PATH
export MVCAM_COMMON_RUNENV=/opt/MVS/lib/64
```

建议写入 `~/.bashrc`。

---

## 4. 在 VM 里确认相机

1. 打开 MVS 客户端（应用菜单或 `/opt/MVS/bin/MVS`，以实际安装为准）；
2. 确认能枚举 MV-CS016-10UC、能预览；
3. 设 `1440x1080`、`BayerRG8`、手动曝光、增益 0；
4. 关闭 MVS 客户端（程序运行时相机会被独占）。

如果 `lsusb` 能看到但 MVS 打不开：

```bash
# 确认当前用户组
groups
# 常见：video/plugdev
sudo usermod -aG video,plugdev "$USER"
# 重新登录后生效
```

MVS 安装包通常会装 udev 规则；如果仍被占用，先关闭宿主机/VM 内的 MVS 客户端。

---

## 5. 在 VM 里编译本仓库

把代码放进 VM（任选一种）：

```bash
# A. 从 WSL/宿主拷贝
scp -r ~/YC_vision user@vm-ip:~/YC_vision

# B. VM 和宿主共享文件夹后复制
# C. 如果仓库已推到 GitHub，直接 clone
```

编译：

```bash
cd ~/YC_vision
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMVS_SDK_ROOT=/opt/MVS
cmake --build build -j"$(nproc)"
./scripts/check_env.sh
```

启动相机后日志应看到：

```text
[Hikrobot] MVS SDK version 5.x.x.x
[Hikrobot] opened model='MV-CS016-10UC' ... 1440x1080 format=BayerRG8 ...
```

---

## 6. 实时识别（不接云台/IMU）

相机能在 VM 里出图、仓库编译通过后，可以直接跑主程序做实时识别：

```bash
# 步兵：云台走 Mock（IMU 为恒等姿态），只验证相机 + 检测/解算/跟踪/瞄准
./build/infantry_main configs/infantry_hik.yaml --display

# 哨兵：云台走 Mock（IMU 源为下位机 seasky，但 Mock 云台时返回恒等姿态）
./build/sentry_main configs/sentry_hik.yaml --display
```

当前 `infantry_hik.yaml` / `sentry_hik.yaml` 默认：

```yaml
gimbal:
  mock: true
imu:
  name: seasky   # 下位机 C 板 IMU；Mock 云台时返回恒等姿态
```

所以：

- 相机：**真实 Hikrobot 相机**；
- 云台：Mock，只记录命令，不真的转；
- IMU：下位机 C 板姿态源，但 Mock 云台下为恒等姿态，不参与转动补偿；
- 窗口：显示检测框、距离、重投影、命令角和 fire；
- 终端：每秒打印 fps/检测数/目标状态/延迟。

按 `Ctrl-C` 退出（`tools::Exiter` 会处理 SIGINT）。

如果无法弹出窗口：

```bash
echo $DISPLAY          # 应为 :0 之类
sudo apt install -y libopencv-dev
```

仍不行就说明 VM 没跑桌面会话，或当前是 SSH/headless；可以先用日志确认识别是否工作，或者用 `--display` 之外的离线工具。

### 实时识别能验证什么

- 真实相机取图、BayerRG8→BGR、曝光/增益；
- Detector 在真实光照/反光下的检出/误检；
- Solver 的真实 PnP 距离/重投影；
- Tracker 的实时锁定；
- Aimer 输出（但云台 Mock 不会跟随，fire 可能不触发）。

### 实时识别不能验证什么

- 真实云台跟随/PID；
- 真实 IMU 旋转补偿；
- 端到端延迟/实弹命中；
- VM USB 直通的实时性不代表 NUC。

这些仍要等 NUC/实车。

## 7. 录数据与离线调传统视觉

先录一段静态测试：

```bash
mkdir -p data
# 步兵/哨兵相机同规格，录一份数据两边都能用；外参配置分别填
./build/camera_record_test configs/infantry_hik.yaml data/capture_3m.avi 300 120
# 或 configs/sentry_hik.yaml
```

> 相机倒置安装（`camera.rotate_180: true`）时，`camera_record_test` 录下的视频已经翻正，
> 回放不加 `--rotate-180`；若用 MVS 客户端直接录原始倒置视频，回放时给 `detector_video_test` /
> `auto_aim_offline_test` 加 `--rotate-180`。详见 README「相机倒置安装（camera.rotate_180）」。

如果 VM USB 直通不稳/丢帧，把 `configs/sentry_hik.yaml` 的 `fps` 降到 60，录制参数也用 60：

```bash
./build/camera_record_test configs/sentry_hik.yaml data/capture_3m_60.avi 300 60
```

建议数据集：

- 2/3/4/5/6 m 静止靶；
- 横向/纵向移动、远近变化；
- 不同曝光/场地光；
- 无目标负样本；
- 步兵/哨兵共用同一台相机，所以检测/PnP 数据可以共用；**外参不同**。

然后在 VM 或开发机跑离线：

```bash
./build/detector_video_test configs/sentry_hik.yaml data/capture_3m.avi 300
./build/auto_aim_offline_test configs/sentry_hik.yaml data/capture_3m.avi 300
```

VM 里能直接看结果；也可以把 `data/` 拷回 WSL，用更强的开发环境调。

---

## 8. 步兵/哨兵共用一台相机的注意事项

相机和镜头相同，所以：

- **内参 `camera_matrix`、畸变 `distort_coeffs` 可以共用**（前提：同一镜头、对焦/光圈锁定后标定）；
- **相机→云台外参 `R_camera2gimbal` / `t_camera2gimbal` 不能共用**：步兵/哨兵的安装位置和角度不同，必须在各自云台上标定；
- **`R_gimbal2imubody` 不能共用**：下位机 C 板正向安装时为单位阵；改用达妙 IMU 时按哨兵安装方向标定；
- 配置分开：步兵 `configs/infantry_hik.yaml`、哨兵 `configs/sentry_hik.yaml`；算法代码完全共用（`tasks/auto_aim`）。

只有一台相机、且暂时没有上位机时，建议：

1. 先在 VM 上锁死镜头，标定一次内参，保存结果；
2. 用同一套内参分别做步兵/哨兵的离线/台架实验；
3. 等有各自云台后，再分别标定外参；
4. 有上位机后尽快在上位机上复测（VM 的 USB 直通延迟/带宽不代表实车）。

---

## 9. VM 的局限（必须知道）

- USB3 直通经过虚拟化层，**带宽/延迟/稳定性不如 NUC 原生 USB3**；
- 120~249 fps 全分辨率可能丢帧；先用 60 fps 调算法，再上 NUC 验证 120+；
- VM 的时钟/调度有抖动，**不能作为端到端延迟/实弹精度的最终依据**；
- 3D 加速/CPU 争用可能影响 OpenCV 处理速度；
- 相机在宿主机与 VM 之间切换时，必须确保只有一个系统占用。

结论：**VM 只在没有上位机时作为临时方案，适合采数据 + 调传统视觉 + 做静态标定；已有上位机时优先直连上位机，最终部署和精度验收回 NUC。**

---

## 10. 如果 VMware USB 直通失败

备选顺序：

1. **改在比赛上位机上做**：已有 NUC 上位机时，直接用原生 Ubuntu + USB3 直连，避开虚拟化层，采集、标定和复测都在上位机上完成。
2. **VirtualBox**：安装 Extension Pack，启用 USB 3.0 (xHCI)，添加 Hikrobot USB 过滤器；宿主机用户加入 `vboxusers`。
3. **Ubuntu 24.04 Live USB / 双系统**：直接原生 USB3，性能最好；不装双系统也可以用 U 盘启动临时采集。
4. **Windows MVS 客户端录制**：如果 MVS 客户端支持保存图像/录像，录完拷到上位机或开发机；注意压缩/像素格式。相机倒置安装时 MVS 保存的是原始倒置画面：原始录像回放加 `--rotate-180`，原始 PNG 标定加 `--input-inverted`（`camera_record_test` / `camera_snapshot_test` 已自动翻正，不加这些参数）。

---

## 11. 推荐执行清单

**已有比赛上位机时，优先直接在上位机上执行采集、标定与复测；本清单只用于没有上位机时的 VM 临时方案：**

```text
[ ] VMware VM：Ubuntu 24.04，4~8 核，8 GB+，USB 3.1
[ ] 安装 MVS Linux 5.x（完整包，/opt/MVS）
[ ] 相机直通 VM，lsusb 看到 2bdf
[ ] MVS 客户端预览 1440x1080 BayerRG8
[ ] 编译 YC_vision -DMVS_SDK_ROOT=/opt/MVS
[ ] camera_record_test 录 2/3/4/5/6 m 数据
[ ] detector_video_test / auto_aim_offline_test 调传统视觉
[ ] 标定内参（镜头锁死）
[ ] 有云台后分别标步兵/哨兵外参
[ ] 有上位机后最终 NUC 原生 Ubuntu 复测
```

相关文档：

- [MVS SDK 安装指南](MVS_SDK安装指南.md)
- [传统视觉打磨 SOP](传统视觉打磨SOP.md)
- [代码阅读指南](代码阅读指南.md)
- [待改进与精度提升](待改进与精度提升.md)
