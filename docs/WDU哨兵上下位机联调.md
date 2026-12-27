# WDU-Y-Crane-Sentry 哨兵上下位机联调

本文档说明本仓库（YC_vision 上位机）如何接入
`E:\rm\WDU-Y-Crane-Sentry`（STM32F407 哨兵下位机）当前的 USB VCP 接口。

- 步兵仍使用同济 **SP** 协议（`gimbal.protocol: sp`）。
- WDU 哨兵使用下位机的 **Seasky** 协议（`gimbal.protocol: seasky`）。
- 哨兵 IMU 默认用下位机 `0x0002` 的 C 板 EKF 姿态（`imu.name: seasky`），达妙 IMU 变为可选。
- 下位机当前仍只执行 `0x0001` 的 **Yaw 增量**，Pitch 被忽略，发射机构尚未接入；详见第 7 节。

> 下位机侧相关代码：`modules/master_machine/master_process.{c,h}`、
> `modules/master_machine/seasky_protocol.{c,h}`、`modules/algorithm/crc8.c`、
> `modules/algorithm/crc16.c`、`application/cmd/robot_cmd.c`。

---

## 1. 物理连接与设备名

下位机使用 USB CDC 虚拟串口（`VISION_USE_VCP`），Linux 下通常枚举为
`/dev/ttyACM*`。协议文档标称 921600，但对 USB VCP **波特率设置不生效**，
上位机仍按 921600 打开即可。

```bash
ls -l /dev/serial/by-id/
ls -l /dev/ttyACM* /dev/ttyUSB*
```

- 请优先使用 `/dev/serial/by-id/` 或 udev 固定名，不要依赖 `ttyACM0/ttyACM1`
  的上电顺序。
- 默认使用下位机 IMU，不需要额外的 IMU 串口。只有主动改回达妙 IMU 时，才需要把
  `imu.port` 与 `gimbal.port` 区分开（配置里的 `/dev/ttyACM1` 只是示例）。

udev 模板（把 VID/PID 换成 `udevadm info -a -n /dev/ttyACM0` 查到的值）：

```text
# /etc/udev/rules.d/99-wdu-sentry.rules
SUBSYSTEM=="tty", ATTRS{idVendor}=="xxxx", ATTRS{idProduct}=="yyyy", SYMLINK+="wdu-sentry"
```

然后 `sudo udevadm control --reload-rules && sudo udevadm trigger`，把
`gimbal.port` 改成 `/dev/wdu-sentry`。
- 同一个 VCP 不能同时被 ROS 2 导航节点和 YC_vision 打开；需要同时使用时必须增加
  串口复用/仲裁，并处理第 7 节提到的看门狗问题。

---

## 2. 配置

`sentry.yaml` / `sentry_hik.yaml` 中与下位机相关的配置：

```yaml
gimbal:
  mock: true                # 接电控后改为 false
  protocol: seasky
  port: /dev/ttyACM0
  baud: 921600
  angle_mode: relative      # 必须
  link_timeout_ms: 500
  mock_bullet_speed: 25.0

imu:
  name: seasky              # 默认：下位机 0x0002 的 C 板 EKF 姿态；dm/mock 可选

transform:
  R_gimbal2imubody: [1, 0, 0, 0, 1, 0, 0, 0, 1]  # C 板与云台正向安装
```

- `protocol: seasky` 但 `angle_mode` 不是 `relative` 时，`Gimbal` 构造会直接报错：
  下位机把 `0x0001` 的 yaw 当作相对当前 YawTotalAngle 的增量，收到绝对角会越转越偏。
- `link_timeout_ms`：超过该时间没有收到合法的 `0x0002` 状态帧，上位机把
  `GimbalState.mode` 回落为 `IDLE`，避免下位机断链后上位机仍以为处于自瞄接管。
- `imu.name: seasky` 直接复用 `Gimbal` 收线程里的 `0x0002` 姿态，不额外打开串口；
  若改用 `imu.name: dm`，需要填 `imu.port`/`baud` 并把 `R_gimbal2imubody` 换成达妙
  IMU 的安装标定结果。
- 首次上台建议先把 `aimer.auto_fire` 设为 `false`；当前下位机不会执行开火，但后续
  接入发射机构时该开关才会真正生效。

---

## 3. 下位机接口（Seasky）

所有多字节整数和 IEEE-754 float 都是**小端**。

| 项目 | 规则 |
|---|---|
| 帧头 | `0xA5` + `uint16 data_length` + `CRC8` |
| 帧尾 | `uint16 CRC16`，覆盖 CRC 之前的全部字节 |
| 帧头 CRC8 | SHT75，多项式 `0x31`，初值 `0x00` |
| 整包 CRC16 | Modbus，反射多项式 `0xA001`，初值 `0xFFFF` |
| `data_length` | `2 + 4 * float 个数`，范围 2..66 |

> 注意：下位机的 CRC16 是 **Modbus**；上位机原 SP 接口里的
> `tools::get_crc16()` 是 CCITT（`0x8408`），两者不能混用。

### 3.1 下位机 → 上位机

下位机 200 Hz 连续发送两帧（共 48 字节）：

| cmd_id | 总长 | 内容 |
|---|---|---|
| `0x0002` | 34 B | flags + 6 float：`yaw, pitch, roll, real_vx, real_vy, real_wz` |
| `0x0004` | 14 B | flags bit0=有效，float `gimbal_rel_yaw`（rad） |

`0x0002` 的 flags 用于模式/弹速；前三个 float（C 板 EKF 姿态）也作为
`imu.name: seasky` 的姿态来源：

| flags 位 | 含义 | 上位机用途 |
|---|---|---|
| `bits[3:2]` | `work_mode`：0 自瞄 / 1 小符 / 2 大符 | 映射为 `GimbalMode`，映射关系见下表 |
| `bit[4]` | `ros_ctrl_active`：1 表示 SWA 使能且 SWB 处于上位机接管 | 未接管时一律 `IDLE` |
| `bits[15:8]` | `bullet_speed`（整数 m/s） | 写入 `GimbalState.bullet_speed`；0 表示保留旧值 |

模式映射（下位机编号与上位机不同，不能直接强转）：

| 下位机状态 | 上位机 `GimbalMode` |
|---|---|
| `ros_ctrl_active=0` | `IDLE` |
| active + `work_mode=0` | `AUTO_AIM` |
| active + `work_mode=1` | `SMALL_BUFF` |
| active + `work_mode=2` | `BIG_BUFF` |
| active + 其他 | `IDLE` |

`0x0004` 以及未知 `cmd_id` 的合法帧会被消费后忽略，不会破坏后续帧解析。

**姿态坐标系与四元数重建**（按最新下位机 README 实车标定说明）：

- C 板物理安装坐标系为 RFU（右手系）：`+X`=枪管右方、`+Y`=枪管前方、`+Z`=竖直向上；
- 欧拉角：`yaw` 绕 `+Z`（左转/逆时针为正）、`pitch` 绕 `+X`（枪管抬头为正）、
  `roll` 绕 `+Y`（车体右倾为正）；
- 下位机按内旋顺序反解，重建 C 板原生四元数：
  `q_C = Rz(yaw) * Ry(roll) * Rx(pitch)`；
- 对齐到上位机云台的 ROS REP-103 系（+X 前、+Y 左、+Z 上）：
  `q_ros = Rz(-π/2) * q_C * Rz(+π/2)`；
- C 板与云台正向安装、无额外物理旋转，因此上位机 `R_gimbal2imubody` 使用单位阵；
- `Gimbal` 对 200 Hz 的 `0x0002` 样本按接收时间戳做 slerp 插值，供 `sentry_main`
  在相机时间戳附近查询。

实车手转验证结果：

- **Yaw**：物理右转时下位机 `yaw` 减小、回程增大，与上位机“左正/逆时针为正”一致，
  因此 `0x0001` 的 Yaw 增量不需要取反。
- **Pitch**：手动抬头时下位机 `pitch` 增大（约从 -4° 到 +10°），上位机
  `q_ros` 的 `pitch_down` 相应变为负值（约 -10°）；手动低头时相反。Pitch 轴和符号与
  README 一致。
- **Roll**：是整车倾斜轴，出于倾倒风险没有做实车手转验证；符号由上述四元数组合和
  单元测试覆盖，若后续有稳定工装可补测。

### 3.2 上位机 → 下位机

上位机每个相机帧最多发送一帧 18 字节的 `0x0001`：

| 偏移 | 字段 | 说明 |
|---|---|---|
| `[4..5]` | cmd_id | `0x0001` |
| `[6..7]` | flags | `bits[1:0]=fire_mode`，`bits[3:2]=target_state`，`bits[15:8]=target_type(0)` |
| `[8..11]` | float pitch | 相对 Pitch 增量（度），上位机约定**下正** |
| `[12..15]` | float yaw | 相对 Yaw 增量（度），**逆时针为正** |

> 字段顺序是 **pitch 在前、yaw 在后**（下位机代码：
> `rx_floats[0] -> pitch, rx_floats[1] -> yaw`）。

flags 映射：

| 上位机 `Command` | `target_state` | `fire_mode` |
|---|---|---|
| `control=false` | `NO_TARGET(0)` | `NO_FIRE(0)` |
| `control=true, fire=false` | `TARGET_CONVERGING(1)` | `AUTO_AIM(2)` |
| `control=true, fire=true` | `READY_TO_FIRE(2)` | `AUTO_FIRE(1)` |

- `control=false` 时 yaw/pitch 传 0。
- 每次 `send()` 只写一帧，不重发同一个增量；下位机每消费一帧就叠加一次。
- 下位机当前只读取 yaw 并执行：
  `gimbal_cmd_send.yaw = YawTotalAngle + Δyaw`；pitch 和 `fire_mode` 仅解析、尚未使用。

### 3.3 为什么哨兵用 relative

哨兵仍在上位机做世界系 EKF 和目标预测，只是在最后一步用当前姿态求
“目标方向 − 当前云台方向”的相对误差，交给下位机执行。下位机的 Yaw 环自己维护
连续 `YawTotalAngle`，因此多圈和底盘旋转由下位机处理。这与步兵把相对误差交给
云台的做法一致，只是哨兵的世界系由 IMU 提供。

---

## 4. 控制权与安全

- **SWA（急停）**：上拨卸力，优先级最高；下位机上报 `ros_ctrl_active=0`。
- **SWB（手动 / 上位机接管）**：上拨=遥控器手动，此时上位机看到 `IDLE`；
  下拨且 SWA 使能后，下位机上报 `ros_ctrl_active=1`，上位机进入 `AUTO_AIM`。
  当前下位机没有“由上位机请求进入自瞄”的独立命令，**控制权选择在下位机**。
- **无目标**：上位机发送 `target_state=0`。下位机停止接受新的 Yaw 目标，
  但**不会自动切回手动**，会保持上一次目标位置；只有 SWB 上拨才回到手动。
- **Pitch / 开火**：上位机仍会发送相应字段，但下位机当前不执行，不能把上位机的
  `fire=true` 当作已发弹。
- **断链**：上位机超过 `link_timeout_ms` 未收到合法 `0x0002` 即回落 `IDLE`；
  下位机自身有 100 ms 看门狗，断链时会清零底盘速度并清除待消费自瞄包。
- **底盘**：YC_vision 不发送 `0x0003`，不控制底盘。下位机用同一个在线看门狗
  同时覆盖 `0x0001`/`0x0003`：若曾由其他程序下发过非零底盘速度，随后仅由视觉
  保持串口在线，旧速度可能不会自动清零。使用视觉上位机时不要同时混用导航进程，
  或等第 7 节的下位机看门狗改造完成后再混用。
- **串口错误**：上位机解析器对半包、粘包、CRC 错、非法长度和帧前垃圾都能恢复；
  读取线程遇到不可恢复的串口错误会标记 `IDLE` 并退出，不会在后台继续假装在线。
  本轮不做串口自动重连，USB 拔插后需要重启 `sentry_main`。

---

## 5. 上电联调步骤

1. 下位机烧录当前固件，确认 `robot_def.h` 中启用 `VISION_USE_VCP`；SWA 保持上拨急停。
2. 用 `ls -l /dev/serial/by-id/` 确认真实设备路径，填入 `gimbal.port`；
   默认 `imu.name: seasky` 不需要额外 IMU 串口。若改接达妙 IMU，另填 `imu.port`。
3. 上位机配置：`gimbal.mock: false`、`gimbal.protocol: seasky`、
   `gimbal.angle_mode: relative`、`imu.name: seasky`；`aimer.auto_fire: false`。
4. 构建并启动：

   ```bash
   cmake --build build -j"$(nproc)"
   ./build/sentry_main configs/sentry_hik.yaml --log-level debug
   ```

   启动后先下拨 SWA 使能整车，再把 SWB 下拨到上位机接管。

5. 正常日志应包含：

   ```text
   [Gimbal] protocol=seasky serial /dev/ttyACM0 opened at 921600 baud, link_timeout=500 ms
   [Imu] WDU lower IMU source: 0x0002 EKF attitude, arrival-time slerp interpolation
   [main] gimbal mode -> 1
   ```

   若一直看不到 `gimbal mode -> 1`：检查 SWA 是否下拨、SWB 是否下拨（或是否正在手动模式）、
   设备路径是否正确、下位机是否确实在发 `0x0002`。
6. 让目标出现在视野中，确认 Yaw 朝目标方向转动、方向正确；若反向或发散，先停下检查
   上位机 IMU 安装矩阵、下位机 yaw 符号和串口数据，不要直接打开 `auto_fire`。
7. 遮挡目标确认：上位机发 `target_state=0`，下位机停在最后一次 Yaw 目标（SWB 上拨回手动）。
8. 拔掉下位机 USB，确认上位机约 500 ms 后日志显示模式回落 `IDLE`，并且进程不崩溃。
9. 自动化测试：

   ```bash
   ctest --test-dir build --output-on-failure
   ```

---

## 6. 自动化测试覆盖

- `unit_test`：新增 CRC8（下位机实际帧头 `A5 0A 00 -> 0x2D`）与 CRC16/Modbus 向量。
- `wdu_sentry_link_test`：
  - 用下位机源码生成的固定字节校验 `0x0001` / `0x0002` / `0x0004` 编解码；
  - 半包、粘包、帧前垃圾、CRC8/CRC16 错、非法长度、未知 `cmd_id` 后的恢复；
  - `Command` 到 flags / pitch-first / 度的映射；
  - 0x0002 姿态到 `q_ros` 的转换（yaw/pitch/roll 各轴符号与 README 约定）；
  - 用 POSIX 伪终端模拟下位机，驱动真实 `io::Gimbal` 和 `io::Imu`，验证收帧、发帧、
    姿态接收与时间插值、500 ms 级超时回落 `IDLE` 和重连恢复。

这些测试验证的是**协议与上位机链路**；实车方向、ID 和发射机构仍需按第 5 节上电确认。

---

## 7. 已知限制与下位机后续项

本次不改下位机，以下情况需要下位机侧继续处理：

1. **Pitch**：`0x0001` 的 pitch 被解析但未作用到云台；Pitch 指令当前使用上位机的
   下正约定。下位机云台反馈已改为 IMU `Pitch`（绕 C 板 X 轴）与 `Gyro[0]`，启用
   Pitch 控制时仍需确认最终轴与符号。
2. **开火**：`fire_mode`、`target_state` 已解析但未接到摩擦轮/拨盘；接入后需复核
   上位机 `auto_fire` 与下位机安全开关的关系。
3. **看门狗**：`0x0001`/`0x0002`/`0x0003` 共用一个在线看门狗，导航与视觉共用时
   需要拆分或增加指令级超时。
4. **姿态采样**：当前使用 200 Hz 到达时间插值，USB 传输延迟未单独补偿；若高速旋转下
   精度不足，可提高下位机上报频率或直接上报 `INS.q` 四元数。
5. **0x0004**：当前为 ROS 导航里程计融合使用，视觉自瞄暂不消费。

---

## 8. 上位机直连实车云台追踪

> 适用：比赛上位机（NUC 原生 Ubuntu），相机与 WDU 下位机都直接插在上位机 USB 口；
> 只验证哨兵实车 Yaw 追踪/方向，不验证开火、弹道和底盘。
> 配置：复制 `configs/sentry_hik.yaml` 为本地测试副本（如 `configs/sentry_test.yaml`，不要提交），
> 在副本中设 `gimbal.mock: false`、`imu.name: seasky`、`aimer.auto_fire: false`；低照度等
> 场地特定参数也只在副本里调，不要改乱仓库默认配置。**不要直接运行未改过的
> `configs/sentry_hik.yaml` 做实车测试**（仓库默认 `gimbal.mock: true`、`aimer.auto_fire: true`）。
> 完整上电与协议细节见第 1~5 节，本节只补充直连后的实车云台追踪步骤与调试经验。

**设备与配置**：

| 项 | 配置/实测值 |
|---|---|
| 相机 | MV-CS016-10UC，`2bdf:0001`，USB3 直连上位机；`camera.name: hikrobot` |
| 下位机 VCP | STM32 `0483:00ca`，直连上位机，Linux 下枚举为 `/dev/ttyACM*` |
| 上位机 | 比赛用 NUC，原生 Ubuntu |
| 配置 | 复制 `configs/sentry_hik.yaml` 为测试副本（如 `configs/sentry_test.yaml`，不要提交），副本中设 `gimbal.mock=false`、`gimbal.port`（实际串口）、`imu.name=seasky`、`aimer.auto_fire=false` |

**操作步骤**：

1. 相机 USB3 与下位机 USB VCP 都直连比赛上位机；关闭 MVS 客户端，确认相机未被占用。
2. 确认串口路径并写入 `gimbal.port`（换线/换板后按实际路径改）：
   ```bash
   ls -l /dev/serial/by-id/ /dev/ttyACM*
   ```
   默认 `imu.name: seasky` 不需要额外 IMU 串口；若改接达妙 IMU，另填 `imu.port`。
3. 复制 `configs/sentry_hik.yaml` 为本地测试副本（如 `configs/sentry_test.yaml`，不要提交），
   在副本中设置：`gimbal.mock: false`、`gimbal.protocol: seasky`、`gimbal.angle_mode: relative`、
   `gimbal.port`（上一步确认的串口路径）、`imu.name: seasky`、`aimer.auto_fire: false`。
   低照度场地按需调 `camera.hikrobot.exposure_us`、`gain_db`、`fps` 与 `detector.threshold`
   （见下文经验）。
4. 用测试副本启动（加 `--display` 打开实时画面窗口；`q`/`ESC` 退出）：
   ```bash
   ./build/sentry_main configs/sentry_test.yaml --display
   ```
   先保持 SWA 上拨；确认日志出现 `Gimbal protocol=seasky ... opened`、
   `Imu WDU lower IMU source` 后，再按本文第 4/5 节下拨 SWA/SWB 使能接管。

   窗口会显示：相机画面、候选装甲板（细黄框）、锁定目标（粗绿框 + `LOCKED` + 距离）、
   短暂丢失时保留的最后目标（粗橙框 + `TEMP LOST`），以及顶部 HUD（模式/FPS/延迟/距离/
   Yaw·Pitch 命令/开火状态）。未接管（IDLE）时也显示相机画面并提示等待 SWA+SWB。
   窗口文字为 OpenCV 英文字体；下图是离线回放同一段实拍蓝灯目标的窗口效果，
   实时模式下 HUD 会显示 `SENTRY` 和真实 FPS/latency：

   ![实车追踪调试窗口（离线回放实拍目标）](images/sentry_tracking_window.png)

**已有实车验证结论（2026-12-19 首次实车云台追踪验证）**：

> 该次验证的相机取图链路与当前上位机直连不同，仅继承 Yaw 方向与跟踪效果结论；
> 当前直连线下的帧率、延迟、丢帧和稳定性尚未实测，需在上位机重新验证。

- 下位机串口/IMU 正常，`gimbal mode -> 1` 接管成功；实车确认 **Yaw 跟随方向正确**；
- 目标进入视野后出现 `target acquired type=small, distance=...`，连续帧
  `armors=1 / target=tracking`、`fire=false`；
- 目标距离过近/移出视野时偶有 `temp_lost`（约 0.4~0.6 m），属正常现象；
  退出时日志 `gimbal mode -> 0`；
- 运行时以比赛上位机直连的 `sentry_main` 日志（FPS/latency/丢帧）为准。

**实车调试经验与已修复问题**：

1. **Bayer 顺序**：`BayerRG8`（RGGB）之前错误映射到 OpenCV `COLOR_BayerRG2BGR`，
   会 R/B 互换，蓝色灯条显示成红色，`enemy_color: blue` 永远配不上。已在
   `io/hikrobot_camera.cpp` 改为 `COLOR_BayerBG2BGR`（OpenCV 2BGR 命名与
   Hikrobot/MVS 相反）。修复后蓝灯正确显示为蓝色。
2. **低照度曝光**：本车测试环境 2 ms/0 dB 画面近乎全黑；30 ms/10 dB 才稳定。
   直连测试时按需把 `camera.hikrobot.exposure_us` 设为 30000、`gain_db` 设为 10，
   并相应降低 `fps`（如 30；曝光拉长后帧率会下降），保持 `ExposureAuto=Off`。
3. **检测阈值**：纯蓝灯在灰度图中仅约 20~29（蓝通道灰度权重低），默认
   `threshold: 150` 完全检不出；本测试配置设为 `threshold: 20`，离线回放 30 帧检出率 100%。
   **换场地/灯光/曝光后必须重新标定阈值；该 20 不是通用值。**
4. 以上曝光/增益/阈值均属场地特定参数，建议只在测试副本里改；`configs/sentry_hik.yaml`
   的默认值（120 fps、2000 µs、0 dB、`threshold: 150`）留给常规场地使用。
5. **相机倒置 + 新相机重标（2026-12-27）**：实车已更换新相机 **DB3862068**，旧相机
   DB0159599 的 2026-12-22 标定不再适用。配置已设 `camera.rotate_180: true`、
   `serial_number: DB3862068`；`transform` 的 `camera_matrix`/`distort_coeffs` 是
   **在新相机倒置 + 旋转后正立画面下直接重新标定**的（`data/calibration/calibration_fixk3.yaml`，
   50/60 张有效，固定 k3=0，RMS 0.2982 px，最大倾角 46.4°）：
   `fx=1829.34, fy=1814.46, cx=756.68, cy=481.72`，`k1=-0.05337, k2=0.15314,
   p1=-0.00531, p2=-0.00120`。首次启动务必看日志
   `[Camera] camera.rotate_180=true ...` 与 `--display` 画面是否正立、灯条红蓝是否正确；
   本地 `sentry_test.yaml` 若从旧备份复制，要同步 `rotate_180: true`、`serial_number` 和上面的新 K/D，
   不要混用 `logs/` 或 `yc_live_bench/live.yaml` 等旧相机/旧正装配置（旧内参会让 yaw/pitch 明显偏
   且重投影几乎不变，很难从数字上发现）。
   - 用 `scripts/gimbal_track_test.sh` 的浏览器预览时，`preview_serial` 会链接
     `build/io/libio.a`；相机翻转改动后必须重编（脚本现已比较静态库 mtime，必要时自动重编，
     也可 `--rebuild` 强制），否则旧二进制不翻转画面，会与新的旋转后内参错配。
   - 详见 README「相机倒置安装（`camera.rotate_180`）」；离线回放与标定口径见该节。

**停止与恢复**：

- 结束测试：先 `Ctrl-C` 停 `sentry_main`，再按需上拨 SWA；相机与下位机均为直连，
  无需其他取图或串口工具。
- 若之后要拔插相机或下位机：先退出 `sentry_main` 并关闭 MVS 客户端；下位机 USB 拔插后
  当前不做串口自动重连，需要重启 `sentry_main`（见第 4 节）。
- 下次再测：确认相机与下位机仍直连上位机、设备路径未变后，重复步骤 2~4。
