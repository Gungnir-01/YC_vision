# WDU-Y-Crane-Sentry 哨兵上下位机联调

本文档说明本仓库（YC_vision 上位机）如何接入
`E:\rm\WDU-Y-Crane-Sentry`（STM32F407 哨兵下位机）当前的 USB VCP 接口。
当前对接下位机固件基线为 **`b37f761`**（含 `5457a55` 的 Pitch 控制）：
`0x0001` 的 Yaw/Pitch 增量与 `fire_mode` 均已接入云台/发射机构。

- 步兵仍使用同济 **SP** 协议（`gimbal.protocol: sp`）。
- WDU 哨兵使用下位机的 **Seasky** 协议（`gimbal.protocol: seasky`）。
- 哨兵 IMU 默认用下位机 `0x0002` 的 C 板 EKF 姿态（`imu.name: seasky`），达妙 IMU 变为可选。
- 下位机执行 `0x0001` 的 **Yaw + Pitch 增量**与 `fire_mode`（摩擦轮/连发拨弹）；
  **Pitch 当前仍有符号约定差异**（见 §3.2/§4/§7），直接 `sentry_main` 控制前必须先对齐。
  下位机没有弹量/热量/摩擦轮/拨弹反馈，开火为开环控制。
- 上位机侧有 `FireController`（最短保持/迟滞/换目标硬停/保摩擦轮）与
  `Gimbal` 链路心跳保活（§3.4）；预览/实车 bench 与安全步骤见 §8。
- 实车验证状态：Yaw 追踪/方向（2026-12-19）与 Pitch 方向/闭环（2026-12-25，下位机
  `5457a55` 接入 Pitch，配 `--invert-pitch`/`--pitch-sign invert`）已做过台架验证；
  **`b37f761` 新增的 `fire_mode` 摩擦轮/拨弹接线尚未实车验证**（本轮未做 SWA/SWB 接管、
  未做空弹 dry-run、未做实弹），仅完成只读预览（真实相机 IDLE 抓图）与离线/Mock 渲染。
  本文档不宣称任何实弹/命中结果；按 §8.1 顺序先只读预览 → 方向/无开火 → 空弹 dry-run。

> 下位机侧相关代码：`modules/master_machine/master_process.{c,h}`、
> `modules/master_machine/seasky_protocol.{c,h}`、`modules/algorithm/crc8.c`、
> `modules/algorithm/crc16.c`、`application/cmd/robot_cmd.c`、`application/shoot/shoot.c`。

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
  heartbeat_after_ms: 60    # 主循环卡顿超过该时间后发安全保活帧
  heartbeat_interval_ms: 40 # 保活帧重复间隔
  link_timeout_ms: 500
  mock_bullet_speed: 25.0

imu:
  name: seasky              # 默认：下位机 0x0002 的 C 板 EKF 姿态；dm/mock 可选

fire_controller:
  enabled: true             # 仅 WDU Seasky 生效；SP 原样透传
  keep_friction: true       # 接管期间保持摩擦轮（无目标/不开火也保活）
  min_on_ms: 250            # AUTO_FIRE 最短保持：10 发/s 约 2~3 发
  release_tolerance_deg: 4.0 # 保持结束后的开火迟滞
  abort_tolerance_deg: 8.0   # 保持期内的紧急停火角误差

aimer:
  auto_fire: false          # 常规实车 bench 保持 false；见 §8 开关流程

transform:
  R_gimbal2imubody: [1, 0, 0, 0, 1, 0, 0, 0, 1]  # C 板与云台正向安装
```

- `protocol: seasky` 但 `angle_mode` 不是 `relative` 时，`Gimbal` 构造会直接报错：
  下位机把 `0x0001` 的 yaw 当作相对当前 YawTotalAngle 的增量，收到绝对角会越转越偏。
- `heartbeat_after_ms`（默认 60，最大夹到 90 ms）/`heartbeat_interval_ms`（默认 40，最小 5 ms）：
  仅 Seasky 非 Mock 时后台线程生效；接管期间主循环超过 `heartbeat_after_ms` 未发 `0x0001`
  时，每 `heartbeat_interval_ms` 补发 `0x0002`（AUTO_AIM+NO_TARGET）保链路/保摩擦轮/停拨弹；
  `heartbeat_after_ms<=0` 关闭心跳线程（见 §3.4）。
- `fire_controller.*`：WDU 开火门控与摩擦轮保活策略；默认值即上表，细节见 §3.4。
- `link_timeout_ms`：超过该时间没有收到合法的 `0x0002` 状态帧，上位机把
  `GimbalState.mode` 回落为 `IDLE`，避免下位机断链后上位机仍以为处于自瞄接管。
- `imu.name: seasky` 直接复用 `Gimbal` 收线程里的 `0x0002` 姿态，不额外打开串口；
  若改用 `imu.name: dm`，需要填 `imu.port`/`baud` 并把 `R_gimbal2imubody` 换成达妙
  IMU 的安装标定结果。
- **`aimer.auto_fire=false` 不等于摩擦轮停转**：只要处于 `AUTO_AIM` 接管且
  `fire_controller.keep_friction=true`，上位机就会发 `0x0006`/`0x0002`（AUTO_AIM），
  下位机保持摩擦轮 ON、拨弹 STOP；只有 `IDLE`（发 `0x0000`）、SWA 急停或断链才关摩擦轮。
  因此无开火 bench 时也应远离摩擦轮/拨弹口。
- `configs/sentry_hik*.yaml` 与本地 `sentry_test.yaml` 的 `aimer.auto_fire` 当前均为 `false`
  （11D 验证阶段）；`sentry.yaml`（Mock）为 `true`。`scripts/gimbal_track_test.sh` 默认强制
  `auto_fire=false`，只有显式 `--allow-fire` 才放行 `true`。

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
| `bit[4]` | `ros_ctrl_active`：1 表示 SWA 下拨使能且 SWB 下拨到上位机接管（`robot_state==READY && SWB down`） | 未接管/急停/离线时一律 `IDLE` |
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
> `rx_floats[0] -> pitch, rx_floats[1] -> yaw`）。`target_type` 当前恒为 0；
> `control=false` 或任一角度非有限（NaN/Inf）时两轴角度写 0。

**上位机 `Command` → flags 映射**（`io::wdu::aim_flags()` / `encode_aim()`）：

| 上位机 `Command` | `fire_mode` | `target_state` | flags | 下位机预期动作（b37f761） |
|---|---|---|---|---|
| `control=false, keep_friction=false`（含 `fire=true` 无效） | `NO_FIRE(0)` | `NO_TARGET(0)` | `0x0000` | 摩擦轮软停、拨弹停、云台目标角不动 |
| `control=false, keep_friction=true` | `AUTO_AIM(2)` | `NO_TARGET(0)` | `0x0002` | 保摩擦轮、拨弹停、云台目标角冻结（保活帧） |
| `control=true, fire=false` | `AUTO_AIM(2)` | `CONVERGING(1)` | `0x0006` | 摩擦轮 ON、拨弹停、按 Δyaw/Δpitch 更新云台目标角 |
| `control=true, fire=true` | `AUTO_FIRE(1)` | `READY_TO_FIRE(2)` | `0x0009` | 摩擦轮 ON、连发拨弹 10 发/s、更新云台目标角 |

- `keep_friction` 只对 `control=false` 的帧生效；`0x0006`/`0x0009` 本身就是保摩擦轮的瞄准帧。
- 每次 `send()` 只写一帧，不重发同一个增量；下位机每消费一帧就叠加一次。
- `fire_controller.enabled=false` 或 SP 协议时，不套用上表门控，原样透传（见 §3.4）。

**下位机 b37f761 实际执行语义**（对应 `application/cmd/robot_cmd.c` 与 `application/shoot/shoot.c`）：

1. **云台**：要求 `ros_ctrl_active=1`；仅当 `target_state != NO_TARGET` 时消费新 `0x0001`
   并更新目标角：
   - Yaw：`gimbal_cmd_send.yaw = YawTotalAngle + Δyaw`，单帧 Δyaw 限幅 ±90°，无需取反；
   - Pitch：`gimbal_cmd_send.pitch = IMU.Pitch + ROS_GIMBAL_PITCH_DELTA_SIGN * Δpitch`，
     单帧 Δpitch 限幅 ±30°，之后还有 `±20°` 软件限位。b37f761 的
     `ROS_GIMBAL_PITCH_DELTA_SIGN = +1`，而 C 板 `Pitch` 抬头为正；上位机命令约定
     **下正**，所以**当前下位机把 +Δpitch 当抬头，与上位机相反**（见 §4/§7）。
   - `target_state=NO_TARGET` 只冻结云台目标角（保持上次目标），**不切回手动**。
2. **发射**：只由 `fire_mode` 决定，与 `target_state` 无关；只要 `VisionIsOnline()` 就每周期生效：
   - `AUTO_FIRE(1)`：`friction_mode=FRICTION_ON`（30000 deg/s，约 5000 RPM），
     `load_mode=LOAD_BURSTFIRE`，`shoot_rate=10` 发/s；
   - `AUTO_AIM(2)`：摩擦轮 ON，`load_mode=LOAD_STOP`；
   - `NO_FIRE(0)` 或未定义值：摩擦轮 OFF（软停机斜坡 15000 deg/s²，满速约 2 s 停稳），
     `load_mode=LOAD_STOP`。
   - **`target_state` 不门控开火**：协议上 `AUTO_FIRE + NO_TARGET` 仍会拨弹；上位机
     `FireController` 独立要求目标本帧更新/弹道可解/在容差内才发 `0x0009`，不会产生该组合。
3. **拨弹**：`0x0001` 只能触发 `LOAD_BURSTFIRE`/`LOAD_STOP`，**无法选中 `LOAD_1_BULLET`**
   （单发只在遥控器手动 VRA / 键鼠模式出现）；自瞄是 10 发/s 连续拨弹，不是单发/点射。
4. **反馈**：下位机没有弹量、热量、摩擦轮转速、拨弹/卡弹、已发数反馈；上位机只能看到
   `0x0002` 的模式/弹速与 `0x0004` 的相对 yaw。HUD 的 `LOWER` 行是按协议推断的预期动作，
   不是实测状态。
5. **急停/切换/离线**：
   - SWA 上拨或遥控器离线：`robot_state=STOP`，云台/底盘卸力，`shoot_mode=SHOOT_OFF`
     （摩擦轮/拨弹立即停），`ros_ctrl_active=0`；上位机看到 `IDLE`。
   - SWB 上拨（手动）：下位机丢弃/消费 `0x0001` 的瞄准包，改由 SWD/VRA 控制发射；
     **不会主动清空已存的 `fire_mode`**（安全影响见 §4/§7）。
   - 视觉离线：`0x0001` 超过约 **100 ms** 未喂狗（daemon 100 Hz × 10）即触发离线回调，
     清空 `fire_mode/target_state/底盘速度`；下位机随后按 `friction=OFF`、`LOAD_STOP`
     执行（摩擦轮软停）。上位机在 `link_timeout_ms=500 ms` 后才回落 `IDLE`。

### 3.3 为什么哨兵用 relative

哨兵仍在上位机做世界系 EKF 和目标预测，只是在最后一步用当前姿态求
“目标方向 − 当前云台方向”的相对误差，交给下位机执行。下位机的 Yaw 环自己维护
连续 `YawTotalAngle`，因此多圈和底盘旋转由下位机处理。这与步兵把相对误差交给
云台的做法一致，只是哨兵的世界系由 IMU 提供。

### 3.4 上位机保活/心跳与 FireController

**两层保活**（仅在 `gimbal.protocol=seasky` 且 `fire_controller.keep_friction=true` 时启用；
只读预览/未接管不实际发送）：

1. **逐帧保活**：`FireController` 在接管期间（非 `IDLE`）令 `keep_friction=true`：
   - 无目标/未控制 → `0x0002`（`AUTO_AIM+NO_TARGET`）：摩擦轮保持 ON、拨弹停、云台目标冻结；
   - 有目标、在控制但不满足开火 → `0x0006`；
   - `IDLE`（SWB 上拨/SWA 急停/断链）→ `0x0000`（摩擦轮软停、拨弹停）；buff 模式沿用 `0x0002`。
2. **主循环卡顿心跳**（`io::Gimbal`）：`heartbeat_after_ms=60`（最大夹到 90 ms）、
   `heartbeat_interval_ms=40`；接管期间主循环 >60 ms 未发 `0x0001` 时，后台线程每 40 ms
   发一帧 `0x0002`（`AUTO_AIM+NO_TARGET`，角度 0），防止下位机 ~100 ms 看门狗掉线；
   主循环恢复发送即停止。心跳**只发安全帧**，绝不复用 `AUTO_FIRE` 或重发角度增量。
   `sentry_main` 在 `fire_controller.keep_friction()` 为真时启用；`preview_serial` 只在真正
   允许发送（`--send`/`--send-flag`）时启用，只读预览一定关闭。首次触发会打日志
   `[Gimbal] main loop stalled ... sent AUTO_AIM link keepalive`。

**`FireController`（`tasks/auto_aim/fire_controller.*`）**：

- 配置 `fire_controller.{enabled,keep_friction,min_on_ms=250,release_tolerance_deg=4,abort_tolerance_deg=8}`；
  仅对 Seasky 生效；SP 或 `enabled=false` 原样透传（步兵行为不变）。
- Aimer 只做“瞄准 + 单帧开火请求”；FireController 把请求变成适合下位机拨弹机构的电平命令：
  - **启动**：必须 Aimer 本帧请求开火（目标本帧更新、弹道可解、角度进入 Aimer 容差），
    且 `aimer.auto_fire=true`、`AimDebug.auto_fire=true`；
  - **最短保持** `min_on_ms=250 ms`：启动后至少保持 `AUTO_FIRE`，期间允许角误差
    ≤ `abort_tolerance_deg=8°`；
  - **释放迟滞**：保持结束后按 `release_tolerance_deg=4°`，误差 ≤4° 继续，>4° 立即停火；
  - 停火后必须重新等到 Aimer 的 `raw.fire` 才可再次启动（不能仅凭 4° 迟滞启动）；
  - **立即硬停**：`temp_lost`/未更新、弹道无解、无目标、未初始化、丢控制、`auto_fire` 关闭、
    退出 `AUTO_AIM`、换目标（`track_id` 变化先停一帧 `TARGET_SWITCHED`，即使新目标在容差内）。
- `FireStatus.reason`：`FIRING/HOLD/AUTO_FIRE_OFF/NO_TARGET/TARGET_NOT_INIT/TARGET_NOT_UPDATED/
  UNSOLVABLE/NOT_AUTO_AIM/NOT_AIMING/YAW_ERR/PITCH_ERR/TARGET_SWITCHED/PASSTHROUGH/IDLE`，
  供日志 `fire_cmd=... [reason]` 与 HUD `DECISION` 行显示。
- `min_on_ms=250 ms` 对应下位机 10 发/s 约 **2~3 发**；这是连续拨弹，不是单发/点射。
- 下位机无反馈，控制器为开环；实际发数、摩擦轮/拨弹状态无法确认。

---

## 4. 控制权与安全

- **SWA（急停）**：上拨卸力，优先级最高；`robot_state=STOP`，云台/底盘卸力，
  `shoot_mode=SHOOT_OFF`（摩擦轮/拨弹立即停），下位机上报 `ros_ctrl_active=0`。
- **SWB（手动 / 上位机接管）**：上拨=遥控器手动，此时上位机看到 `IDLE`；
  下拨且 SWA 使能后，下位机上报 `ros_ctrl_active=1`，上位机进入 `AUTO_AIM`。
  当前下位机没有“由上位机请求进入自瞄”的独立命令，**控制权选择在下位机**。
- **无目标/未接管时的发射**：接管期间（`keep_friction=true`）无目标也发
  `0x0002`（`AUTO_AIM+NO_TARGET`）：下位机**保持摩擦轮 ON、拨弹停**，云台停在最后
  一次 Yaw/Pitch 目标，**不会自动切回手动**（只有 SWB 上拨或 SWA 急停/断链才退出）。
  `IDLE` 时发 `0x0000`，摩擦轮软停、拨弹停。
- **Pitch 符号（重要）**：下位机 b37f761 的 `ROS_GIMBAL_PITCH_DELTA_SIGN=+1` 把 +Δpitch
  当抬头，与上位机“下正”相反；`sentry_main` 会直接发送未取反的 pitch。2026-12-25 台架
  验证时通过 `scripts/gimbal_track_test.sh`（默认 `--pitch-sign invert`）或
  `preview_serial --invert-pitch` 在发送前取反实现闭环；**直接用 `sentry_main` 驱动
  下位机前，必须先把下位机符号改 `-1` 或用 `check` 确认当前为 normal**（§7）。
- **开火安全**：`fire_mode` 是电平命令，下位机收到 `AUTO_FIRE` 就按 10 发/s 连续拨弹，
  且 `target_state` 不门控开火；`FireController` 最短保持 250 ms 约 2~3 发。
  停发/退出后下位机仍会执行最后收到的 `fire_mode`，直到收到新 `0x0001` 或约 100 ms
  离线看门狗触发；因此“短脉冲”不等于精确发数，急停靠 **SWA**。
  **SWB 上拨不会主动清空下位机已存的 `fire_mode`**：手动期间只消费瞄准包；若切回
  SWB 下拨时串口仍在线且新帧未到，可能短暂沿用旧 `fire_mode`。不要把 SWB 当清火开关；
  上位机正常连续发帧会很快用新 flags 覆盖，安全上以 SWA 急停 + 停发为准。
- **断链**：下位机 `0x0001` 约 100 ms 未喂狗即离线，清空 `fire_mode/target_state` 并
  关闭摩擦轮/拨弹；上位机超过 `link_timeout_ms`（500 ms）未收到合法 `0x0002` 才回落
  `IDLE`。主循环卡顿由 §3.4 的 60/40 ms 心跳保活兜底（保摩擦轮、停拨弹、保链路）。
- **底盘**：YC_vision 不发送 `0x0003`，不控制底盘。下位机用同一个在线看门狗
  同时覆盖 `0x0001`/`0x0003`：若曾由其他程序下发过非零底盘速度，随后仅由视觉
  保持串口在线，旧速度可能不会自动清零。使用视觉上位机时不要同时混用导航进程，
  或等第 7 节的下位机看门狗改造完成后再混用。
- **串口错误**：上位机解析器对半包、粘包、CRC 错、非法长度和帧前垃圾都能恢复；
  读取线程遇到不可恢复的串口错误会标记 `IDLE` 并退出，不会在后台继续假装在线。
  本轮不做串口自动重连，USB 拔插后需要重启 `sentry_main`。

---

## 5. 上电联调步骤

1. 下位机烧录 `b37f761`（含 Pitch/开火接线），确认 `robot_def.h` 中启用 `VISION_USE_VCP`；
   SWA 保持上拨急停；靶子/拨弹口/云台周围清空。
2. 用 `ls -l /dev/serial/by-id/` 确认真实设备路径，填入 `gimbal.port`；
   默认 `imu.name: seasky` 不需要额外 IMU 串口。若改接达妙 IMU，另填 `imu.port`。
3. 上位机配置：`gimbal.mock: false`、`gimbal.protocol: seasky`、
   `gimbal.angle_mode: relative`、`imu.name: seasky`、`aimer.auto_fire: false`；
   `fire_controller.*` 与 `gimbal.heartbeat_*` 保持默认。建议用本地测试副本
   `configs/sentry_test.yaml`，不要直接改 `configs/sentry_hik.yaml` 做场地调试。
4. 构建并启动（先建议只读预览或 §8.1 的脚本；直接 `sentry_main` 前先确认 Pitch 符号已对齐）：

   ```bash
   cmake --build build -j"$(nproc)"
   ./build/sentry_main configs/sentry_test.yaml --log-level debug
   ```

   启动后先下拨 SWA 使能整车，再把 SWB 下拨到上位机接管。

5. 正常日志应包含：

   ```text
   [Gimbal] protocol=seasky serial /dev/... opened at 921600 baud, link_timeout=500 ms, heartbeat_after=60ms interval=40ms
   [Fire] protocol=seasky enabled=1 auto_fire=0 keep_friction=1 min_on=250ms release_tol=4.0deg abort_tol=8.0deg
   [Imu] WDU lower IMU source: 0x0002 EKF attitude, arrival-time slerp interpolation
   [main] gimbal mode -> 1
   ```

   若一直看不到 `gimbal mode -> 1`：检查 SWA 是否下拨、SWB 是否下拨（或是否正在手动模式）、
   设备路径是否正确、下位机是否确实在发 `0x0002`。
6. 让目标出现在视野中，确认 Yaw 朝目标方向转动、方向正确；Pitch 方向/符号按 §8.1 的
   `check` 与 `--pitch-sign` 确认（**不要直接用未对齐符号的 `sentry_main` 做 Pitch 闭环**）。
   若反向或发散，先停下检查上位机 IMU 安装矩阵、下位机 yaw/pitch 符号和串口数据，
   不要打开 `auto_fire`。
7. 遮挡目标确认：接管期间上位机应发 `0x0002`（`AUTO_AIM+NO_TARGET`），下位机保持摩擦轮 ON、
   拨弹停、云台停在最后一次目标；只有 SWB 上拨回手动/SWA 急停才退出。日志中
   `fire_cmd=0 [NO_TARGET]`、TX 为 `AUTO_AIM/NO_TARGET`。
8. 拔掉下位机 USB，确认上位机约 500 ms 后日志显示模式回落 `IDLE`，并且进程不崩溃；
   下位机约 100 ms 后离线关摩擦轮/拨弹。
9. 自动化测试：

   ```bash
   ctest --test-dir build --output-on-failure
   ```

   当前应为 11/11；实车 Pitch/开火 bench 见 §8.1。

---

## 6. 自动化测试覆盖

当前 `ctest` 共 11 项；与哨兵链路/开火/可视化相关的主要是：

- `unit_test`：CRC8（下位机实际帧头 `A5 0A 00 -> 0x2D`）与 CRC16/Modbus 向量等。
- `wdu_sentry_link_test`：
  - 用下位机源码生成的固定字节校验 `0x0001` / `0x0002` / `0x0004` 编解码；
  - 半包、粘包、帧前垃圾、CRC8/CRC16 错、非法长度、未知 `cmd_id` 后的恢复；
  - `Command` → flags 矩阵：`0x0000/0x0002/0x0006/0x0009`、`keep_friction`、NaN/Inf 退化、
    pitch-first/度、角度置零；`0x0002` 姿态到 `q_ros` 的转换；
  - 用 POSIX 伪终端模拟下位机，驱动真实 `io::Gimbal` 和 `io::Imu`，验证收帧、发帧、
    姿态接收与时间插值、500 ms 级超时回落 `IDLE` 和重连恢复；
  - 伪终端心跳：默认不启用不发保活；显式启用后主循环静默 >`heartbeat_after_ms` 发
    `0x0002`（不含 AUTO_FIRE、角度 0），按 `heartbeat_interval_ms` 重复；恢复 `send()` 后
    停止；SP/Mock 下 `set_heartbeat_enabled(true)` 为 no-op。
- `fire_controller_test`：确定性时钟驱动 `FireController`，覆盖 `keep_friction`/`enabled`、
  SP 透传、`auto_fire=false` 永不开火、无目标/未初始化/不可解/temp_lost 硬停、Aimer 容差启动、
  `min_on_ms` 保持、release 4°/abort 8° 迟滞、换目标停一帧、IDLE/buff 空闲命令，以及
  输出经 `encode_aim()` 后 flags 与 `0x0000/0x0002/0x0006/0x0009` 的一致性。
- `aim_debug_test`：`sample_ballistic`（真空/阻力/退化输入）、`Target` 协方差/瞄准板索引、
  `Projection`（近平面/折线切分/2σ 椭圆）、`Aimer::aim(..., AimDebug*)` 成功/temp_lost/
  `auto_fire=false`/无目标/不可解路径与命令一致性。
- `aim_view_overlay_test`：无显示器渲染 1440×1080（cv6/vehicle/temp_lost/不可解/无目标/
  目标在相机后方）、右列面板与图面叠加像素检查、800×600 降级与旧 API 兼容；
  输出 `/tmp/aim_view_overlay_*.jpg` 供人工检查。
- `auto_aim_offline_test --save-frame PATH`：离线回放导出未开窗口的渲染帧（`send: OFF`）。

这些测试验证的是**协议、上位机门控/心跳与离线可视化**；下位机 b37f761 的 Pitch/开火执行
仍以读代码 + 协议测试为准，**实车开火与弹着尚未验证**（§8.1 待执行）。

---

## 7. 已知限制与下位机后续项

本轮未修改下位机（WDU `b37f761`）；以下限制/事项需要后续处理：

1. **Pitch 符号未对齐**：Pitch 已在 `5457a55` 接入；下位机 b37f761 的
   `ROS_GIMBAL_PITCH_DELTA_SIGN=+1` 把 +Δpitch 当抬头，上位机命令下正。2026-12-25 台架
   已确认下位机 Pitch 响应，并且上位机侧取反（`preview_serial --invert-pitch` /
   `gimbal_track_test.sh --pitch-sign invert`）后可以闭环跟随；但 **`sentry_main` 没有
   对应取反开关**，直接用它接管前应把下位机改为 `-1` 或在上位机增加配置项；每次换固件/
   改符号后用 `gimbal_track_test.sh check` 复核。另：单帧 Δpitch 限幅 ±30°、软件限位
   ±20°，行程/限位仍需按实车确认。
2. **开火为开环、连续拨弹**：`0x0001` 只有 `AUTO_FIRE/AUTO_AIM/NO_FIRE` 三态，无法单发
   （`LOAD_1_BULLET` 不可达）；10 发/s 连发；无弹量/热量/摩擦轮/卡弹/已发数反馈；
   `FireController.min_on_ms=250 ms` 约 2~3 发，实际发数不可测。
3. **停火/看门狗时序**：下位机 ~100 ms 无帧才离线停火；停发后仍会执行最后收到的
   `fire_mode`（可能多拨 1~2 发，取决于拨盘相位与 100 ms 窗口）。“短脉冲”不等于精确发数；
   需要精确发数/弹着统计时，应由下位机增加发数反馈或用高速摄像/示波器测量。
4. **SWB 上拨不清 `fire_mode`**：手动模式只消费瞄准包；切回接管且新帧未到时可能沿用旧值。
   安全上应靠 SWA 急停与上位机持续发帧/停发；不要依赖 SWB 清火。
5. **看门狗**：`0x0001`/`0x0002`/`0x0003` 共用一个在线看门狗，导航与视觉共用时
   需要拆分或增加指令级超时；不要同时混用导航进程。
6. **姿态采样**：当前使用 200 Hz 到达时间插值，USB 传输延迟未单独补偿；若高速旋转下
   精度不足，可提高下位机上报频率或直接上报 `INS.q` 四元数。
7. **0x0004**：当前为 ROS 导航里程计融合使用，视觉自瞄暂不消费。
8. **实车开火尚未验证**：目前只有协议/门控/离线可视化测试；Pitch 方向、`FireController`
   与下位机拨弹配合、实际发数、弹着和命中率均待 §8.1 bench（先空弹、后实弹）。

---

## 8. 上位机直连实车云台追踪

> 适用：比赛上位机（NUC 原生 Ubuntu），相机与 WDU 下位机都直接插在上位机 USB 口。
> 已完成：Yaw 追踪/方向（2026-12-19）与 Pitch 响应/闭环（2026-12-25，下位机 `5457a55`
> 接入 Pitch，上位机取反后闭环）；**当前 `b37f761` 新增的 `fire_mode`/摩擦轮/拨弹接线与
> 保活/心跳尚未在实车验证**（本轮未做 SWA/SWB 接管、空弹 dry-run、实弹；只完成真实相机
> 只读预览 IDLE 抓图与离线/Mock 渲染，见 `/home/saobing/yc_live_bench/verification/`）。
> 先按 §8.1 做只读预览 → 轴检查/无开火 → 空弹 dry-run。
> 配置：复制 `configs/sentry_hik.yaml` 为本地测试副本（如 `configs/sentry_test.yaml`，不要提交），
> 在副本中设 `gimbal.mock: false`、`imu.name: seasky`、`aimer.auto_fire: false`；低照度等
> 场地特定参数也只在副本里调，不要改乱仓库默认配置。**不要直接运行未改过的
> `configs/sentry_hik.yaml` 做实车测试**：其 `gimbal.mock: true` 不会打开串口/下发指令，
> 会假装处于 `AUTO_AIM`；虽然 `aimer.auto_fire` 已为 `false`，测到的也不是实车链路。
> 完整上电与协议细节见第 1~5 节，本节只补充直连后的实车追踪、可视化与开火 bench。

**设备与配置**：

| 项 | 配置/实测值 |
|---|---|
| 相机 | MV-CS016-10UC，`2bdf:0001`，USB3 直连上位机；`camera.name: hikrobot` |
| 下位机 VCP | STM32 `0483:00ca`，直连上位机，Linux 下枚举为 `/dev/ttyACM*` |
| 上位机 | 比赛用 NUC，原生 Ubuntu |
| 配置 | 复制 `configs/sentry_hik.yaml` 为测试副本（如 `configs/sentry_test.yaml`，不要提交），副本中设 `gimbal.mock=false`、`gimbal.port`（实际串口）、`imu.name=seasky`、`aimer.auto_fire=false`；`fire_controller.*` 与 `gimbal.heartbeat_*` 保持默认 |
| 预览/开火 bench | `scripts/gimbal_track_test.sh`（依赖外部 `/home/saobing/yc_live_bench/` 的 `preview_serial.cpp`、`mjpeg_server.py`、`wdu_axis_check.py`；静态库/头文件更新后自动重编 `preview_serial`，也可 `--rebuild`） |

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
   （见下文经验）。开火 bench 前请直接按 §8.1 用 `scripts/gimbal_track_test.sh`（含只读预览、
   轴检查与 `--pitch-sign` 取反）；`sentry_main` 直连的 Pitch 符号问题见 §4/§7。
4. 用测试副本启动（加 `--display` 打开实时画面窗口；`q`/`ESC` 退出）：
   ```bash
   ./build/sentry_main configs/sentry_test.yaml --display
   ```
   先保持 SWA 上拨；确认日志出现 `Gimbal protocol=seasky ... opened`、
   `Fire protocol=seasky ...`、`Imu WDU lower IMU source` 后，再按本文第 4/5 节下拨
   SWA/SWB 使能接管。

   窗口会显示：相机画面、候选装甲板（细黄框）、锁定目标（粗绿框 + `LOCKED` + 距离）、
   短暂丢失时保留的最后目标（粗橙框 + `TEMP LOST`）、右下角俯视雷达、顶部 HUD
   （模式/FPS/延迟/距离/Yaw·Pitch 命令/fire 与最近 TX fire_mode），以及新增的：
   - **图面叠加**：目标未来轨迹（粉）、弹道弧（绿）、EKF 当前位置/速度（青）、
     提前向量（金）、预测命中点 AIM（红）、2σ 椭圆（白/灰）；temp_lost 时改为橙色；
   - **右列面板**（1440×1080 全量）：EKF/AIM 指标、TOP x-y / SIDE d-z mini-plot、
     开火 `DECISION/TX/LOWER` 面板与图例；小窗口自动降级（见 README「实时调试窗口」）。

   未接管（IDLE）时 `sentry_main` 不跑检测/跟踪，只显示相机画面、等待 SWA+SWB 提示与
   无目标的右列面板；外部只读预览 `preview_serial` 在 IDLE/只读下仍会跑检测/EKF 并显示
   叠加层（但不发送）。
   窗口文字为 OpenCV 英文字体；下图是**引入 EKF/开火叠加层之前**的旧版窗口效果
   （仅检测框/HUD，新布局见 README，新截图待补）：

   ![实车追踪调试窗口（旧版：离线回放实拍目标）](images/sentry_tracking_window.png)

**已有实车验证结论（2026-12-19 首次实车云台追踪验证）**：

> 该次验证早于下位机 `b37f761` 的 Pitch/开火接入，且相机取图链路与当前上位机直连不同；
> 仅继承 **Yaw 方向与跟踪效果**结论；Pitch 闭环、开火、当前直连线下的帧率/延迟/丢帧
> 和稳定性均未实测，需在上位机重新验证。

- 下位机串口/IMU 正常，`gimbal mode -> 1` 接管成功；实车确认 **Yaw 跟随方向正确**；
- 目标进入视野后出现 `target acquired type=small, distance=...`，连续帧
  `armors=1 / target=tracking`、`fire=false`；
- 目标距离过近/移出视野时偶有 `temp_lost`（约 0.4~0.6 m），属正常现象；
  退出时日志 `gimbal mode -> 0`；
- 运行时以比赛上位机直连的 `sentry_main` 日志（FPS/latency/丢帧）为准。

**Pitch 台架验证（2026-12-25，下位机 `5457a55`）**：

- 下位机已接入 `0x0001` 的 Pitch 增量；发送前取反（`preview_serial --invert-pitch`，
  脚本 `--pitch-sign invert`）后，Pitch 方向正确并可闭环跟随。
- 当前 `b37f761` 的 `ROS_GIMBAL_PITCH_DELTA_SIGN` 仍为 `+1`，**符号问题仍在**；上位机
  `sentry_main` 未取反，直接用于 Pitch 闭环需先对齐（见 §4/§7）。
- 该验证不包含 `b37f761` 的 `fire_mode`/摩擦轮/拨弹接线，也不包含新的保活/心跳。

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

### 8.1 开火链路 bench 与安全步骤（待执行）

> 前提：相机与下位机 VCP 直连；本地副本 `configs/sentry_test.yaml` 已按上表设置
> （不存在时脚本会从 `sentry_hik.yaml` 生成，写入 `mock=false`、`auto_fire=false`、
> 场地曝光/阈值与 by-id 串口；生成后请按实际串口/场地复核）。脚本依赖外部
> `/home/saobing/yc_live_bench/{preview_serial.cpp,mjpeg_server.py,wdu_axis_check.py}`
> 与 `build/` 静态库；静态库/头文件更新后脚本会自动重编 `preview_serial`（或 `--rebuild`）。
> 全程手放 SWA，确认靶子/云台/拨弹口周围安全；**不要在有弹/有人的情况下首次试开火**。
> 当前状态：只读预览已在真实相机 IDLE 下抓图（`verification/overlay_real_camera_idle.jpg`），
> 离线/Mock 渲染也已确认；**`b37f761` 尚未做 SWA/SWB 接管、保活/心跳、空弹 dry-run 或实弹**
> 的实车验证，下面步骤 2~5 待执行；当前没有任何实弹/命中结论。

1. **只读预览（不动云台/不开火）**：
   ```bash
   ./scripts/gimbal_track_test.sh preview
   ```
   不发送任何 `0x0001`（心跳也关闭），浏览器 `http://<NUC-IP>:8765/` 查看相机画面、
   检测框、右侧 EKF/AIM 指标、TOP/SIDE mini-plot、`DECISION/TX/LOWER` 面板
   （应显示 `TX: send=OFF (read-only preview / no frames)`）、图面叠加与 HUD。
   左上方 `CAM FRAME` 面板在 y=146，显示 `theta_h/theta_v`、目标像素/距离、洋红光轴与
   灰画面中心。用于确认画面正立、跟踪/EKF/11D 估计与 HUD，**不会**驱动云台或摩擦轮。
   灰画面中心。用于确认画面正立、跟踪/EKF/11D 估计与 HUD，**不会**驱动云台或摩擦轮。
   **没有下位机串口也可以看**：脚本会自动生成 mock 云台副本（不打开串口、不发 `0x0001`）；
   也可指定 `--config configs/sentry_hik.yaml`（`gimbal.mock=true`）使用强光 5 ms/10 dB/120 fps 配置。
   `track`/`check` 仍需要真实串口，缺失时会提前报错并提示改用 `preview`。
2. **轴检查（会动云台；需 SWA/SWB 已接管）**：
   ```bash
   ./scripts/gimbal_track_test.sh check
   ```
   仅在 `ros_ctrl_active=1` 时发送 pitch ±6°、yaw ±6° 单帧（flags `0x0006`），打印 C 板
   角度变化并给出当前应使用 `--pitch-sign normal` 还是 `invert`；`active=0` 时拒绝发送。
   **`check` 不是只读**，发送前确认云台行程安全。
3. **无开火保活/方向复现（`auto_fire=false`）**：
   ```bash
   ./scripts/gimbal_track_test.sh track --pitch-sign invert --pulse 1.0
   ```
   脚本强制要求 `aimer.auto_fire=false`；启动时只读，按 Enter 才启用发送（默认 60 Hz），
   `--pulse` 到点自动停发。此时上位机发 `0x0006`（有目标未开火）或 `0x0002`（无目标/
   未控制），下位机预期**摩擦轮 ON、拨弹 STOP**，`AUTO_FIRE` 永不发送；可在此步观察
   HUD `DECISION`（应恒为 OFF，`[AUTO_FIRE_OFF]` 或 `[NOT_AIMING]` 等）、TX 模式与
   `[live]` 日志 `fire=0 [...] send=1 tx_mode=...`。**注意摩擦轮仍会转**，远离摩擦轮/拨弹口；
   异常立即上拨 SWA 或 Ctrl-C。若 `check` 结论为 normal，则把 `--pitch-sign` 换成 `normal`。
4. **空弹 dry-run 开火（验证 `AUTO_FIRE`/拨弹链路，不装弹）**：
   - 先在无开火模式确认靶子能稳定进入容差（看右列 `CMD yaw/pitch/err/tol` 与 `GATES err`；
     `auto_fire=false` 时 Aimer 不会请求 fire，`DECISION` 恒 OFF 属正常），
     拨弹口无弹、周围安全、手放 SWA；
   - 把本地副本 `aimer.auto_fire` 改为 `true`（脚本 `--allow-fire` 会校验并要求 true；
     不加 `--allow-fire` 时强制 false）；
   - 运行：
     ```bash
     ./scripts/gimbal_track_test.sh track --pitch-sign invert --allow-fire --pulse 0.3
     ```
     目标进入容差后 `FireController` 发 `0x0009` 并至少保持 `min_on_ms=250 ms`，下位机
     按 10 发/s 连续拨弹；HUD 应出现 `DECISION: ON [HOLD/FIRING]`、TX
     `AUTO_FIRE/READY`，LOWER 行仅是按协议的预期（无反馈）。空弹只验证电气/协议/拨弹
     动作，**不验证弹着**。注意 `--pulse` 只限制发送窗口；停发后下位机仍可能执行最后
     `fire_mode` 到 ~100 ms 看门狗，实际拨弹时间可能略长于脉冲窗口，仍以 SWA 兜底。
5. **实弹验证（尚未做；需用户明确确认 + SWA 随时可上拨 + 安全靶区）**：
   仅在空弹 dry-run 通过、Pitch 方向/限位/摩擦轮/拨弹确认无误，并与用户确认后考虑；
   首次使用很短脉冲（如 `--pulse 0.2`）并在安全靶区确认，逐步加长并记录发数/弹着。
   **注意系统最小保持 250 ms ≈ 2~3 发连续拨弹，不是单发**；本文档当前不宣称任何实弹/
   命中结果。

**停止与恢复**：

- 结束测试：先 `Ctrl-C` 停 `sentry_main`（或退出脚本，脚本会删发送标志并停服务），
  再按需上拨 SWA；停发后下位机约 100 ms 离线关摩擦轮/拨弹，急停始终以 SWA 为准。
  相机与下位机均为直连，无需其他取图或串口工具。
- 若之后要拔插相机或下位机：先退出 `sentry_main` 并关闭 MVS 客户端；下位机 USB 拔插后
  当前不做串口自动重连，需要重启 `sentry_main`（见第 4 节）。
- 下次再测：确认相机与下位机仍直连上位机、设备路径未变后，重复步骤 2~4。
