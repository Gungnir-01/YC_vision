#!/usr/bin/env bash
# ============================================================================
# YC_vision 哨兵云台跟踪 / 方向测试脚本（浏览器实时预览 + 真实 WDU 下位机）
#
# 用法（在仓库目录或任意目录执行均可）：
#   ./scripts/gimbal_track_test.sh check
#   ./scripts/gimbal_track_test.sh preview
#   ./scripts/gimbal_track_test.sh track --pitch-sign invert --send-hz 60
#   ./scripts/gimbal_track_test.sh track --pitch-sign invert --pulse 1.0
#   ./scripts/gimbal_track_test.sh track --pitch-sign normal --pulse 1.0
#   ./scripts/gimbal_track_test.sh track --pitch-sign invert --allow-fire --pulse 0.3
#
# 子命令：
#   check    只做单帧 Yaw/Pitch 轴检查（不需要相机/预览），读下位机 C 板姿态，
#            并给出应使用 --pitch-sign normal 还是 invert 的结论。
#   preview  只开浏览器实时预览（http://<NUC-IP>:8765/），不发任何 0x0001，云台不会动。
#            没有下位机串口时自动改用 mock 云台副本（不打开串口）；有串口时只读打开。
#   track    开预览 + 真实下位机控制；默认只读，按 Enter 后才开始发 0x0001，
#            再按 Enter 停止；q 退出。Ctrl-C 随时安全退出并清掉发送标志。
#            默认禁止真实开火；确认安全后才加 --allow-fire（需配置 aimer.auto_fire=true）。
#
# 方向判据：
#   靶子在画面下方（theta_v > 0）时，正确跟踪 = 云台向下追，靶子在画面中向上回中。
#   如果云台反而向上，说明当前发送的 pitch 符号反了。
#   当前下位机（未修正）把 +pitch 当抬头；上位机命令约定下正，所以：
#     - 下位机未修正：用 --pitch-sign invert（发送前取反）
#     - 下位机已按建议取反：用 --pitch-sign normal
#   不确定时先跑 check。
#
# 安全：
#   - 默认强制要求 config 中 aimer.auto_fire=false、gimbal.mock=false，否则拒绝启动；
#     auto_fire=false 时任何情况下都不会发送 AUTO_FIRE；
#   - 只有显式传 --allow-fire 才放行 aimer.auto_fire=true（还需先在配置中把
#     aimer.auto_fire 改为 true），此时会打印开火警告；实际 AUTO_FIRE 仍由
#     FireController 按 min_on_ms / release/abort 容差门控；首次务必配合 --pulse
#     短脉冲（如 --pulse 0.3），确认靶子/云台安全，手放 SWA 可随时上拨；
#   - track 默认不发送，必须按 Enter 才启用；发送标志文件在退出时自动删除；
#   - 云台异常时立即上拨 SWA，或按 Ctrl-C。
#
# 依赖（均在 NUC 本机）：
#   /home/saobing/yc_live_bench/preview_serial  （由 preview_serial.cpp 编译）
#   /home/saobing/yc_live_bench/mjpeg_server.py
#   /home/saobing/yc_live_bench/wdu_axis_check.py
#   /home/saobing/YC_vision/build/ 下的静态库；静态库或 preview_serial.cpp 更新后
#   脚本会自动重编 preview_serial（也可 --rebuild 强制）。
#   注意：相机倒置安装（camera.rotate_180=true）的翻转在 build/io/libio.a 中实现，
#   旧 preview_serial 二进制不含翻转，会显示倒置画面并与新内参不一致；务必重编。
# ============================================================================
set -euo pipefail

REPO_DIR="${YC_REPO_DIR:-/home/saobing/YC_vision}"
BENCH_DIR="${YC_BENCH_DIR:-/home/saobing/yc_live_bench}"
PREVIEW_SRC="$BENCH_DIR/preview_serial.cpp"
PREVIEW_BIN="$BENCH_DIR/preview_serial"
MJPEG_SRC="$BENCH_DIR/mjpeg_server.py"
AXIS_HELPER="$BENCH_DIR/wdu_axis_check.py"
DEFAULT_CONFIG="$REPO_DIR/configs/sentry_test.yaml"
HIK_CONFIG="$REPO_DIR/configs/sentry_hik.yaml"
DEFAULT_SERIAL="/dev/serial/by-id/usb-YueLuEmbedded_Vision_Comm_port_305C35883034-if00"

MODE=""
CONFIG="${CONFIG:-$DEFAULT_CONFIG}"
PORT="${PORT:-8765}"
HTTP_HOST="${HTTP_HOST:-0.0.0.0}"
PITCH_SIGN="${PITCH_SIGN:-invert}"
SEND_HZ="${SEND_HZ:-60}"
PULSE="${PULSE:-0}"
DURATION="${DURATION:-0}"
REBUILD=0
ALLOW_FIRE=0
SERIAL_PORT="${SERIAL_PORT:-}"
CFG_SERIAL=""
MOCK_PREVIEW=0

usage() {
  cat <<'EOF'
用法:
  ./scripts/gimbal_track_test.sh check
  ./scripts/gimbal_track_test.sh preview [--duration SEC] [--port PORT] [--config FILE]
  ./scripts/gimbal_track_test.sh track [--pitch-sign normal|invert] [--send-hz HZ]
                                       [--pulse SEC] [--allow-fire] [--port PORT] [--config FILE]

子命令:
  check    单帧 Yaw/Pitch 轴检查（不打开相机/预览）。需要 SWA/SWB 已接管 active=1；
           会发送 pitch ±6°、yaw ±6° 单帧并打印下位机 C 板 yaw/pitch 变化。
  preview  只读浏览器实时预览，不发 0x0001；无下位机串口时自动用 mock 云台（不打开串口）。
  track    浏览器预览 + 真实下位机控制；启动时只读，按 Enter 启用/停止发送，q 退出。
           默认安全跟踪（--tracking-only）：只发 NO_FIRE，云台跟踪、摩擦轮 OFF、拨弹停；
           绝不发 AUTO_AIM/AUTO_FIRE。确认安全且要验证真实开火时才加 --allow-fire
           （要求配置中 aimer.auto_fire=true）。若下位机离开 AUTO_AIM，脚本立即撤防退出。

常用选项:
  --pitch-sign normal|invert  默认 invert。
                              invert = 发送前把上位机下正 pitch 取反（当前下位机未修正时用）；
                              normal = 直接发送上位机下正 pitch（下位机已取反修正后用）。
  --send-hz HZ                发送频率，默认 60；0 表示每个相机帧（约 120 Hz）。
  --pulse SEC                 仅 track：按 Enter 后只发送 SEC 秒再自动停止，适合方向复现
                              或开火短脉冲验证（如 --allow-fire --pulse 0.3）。
  --allow-fire                允许真实开火（默认关闭）。
                              关闭时强制要求 aimer.auto_fire=false，只发 NO_FIRE（安全跟踪）；
                              开启时要求配置 aimer.auto_fire=true，并额外向 preview 传
                              --allow-fire；实际 AUTO_FIRE 仍由 FireController 按
                              min_on_ms 与 release/abort 容差门控；首次强烈建议
                              --pulse 0.2~0.5 短脉冲验证。
                              安全红线：VRA 不是开火时必须在最左；SWA 手放可上拨；
                              SWB 上拨不是停火；跟踪/调参一律清空供弹管，实弹只用于开火验证。
  --duration SEC              仅 preview：运行 SEC 秒后自动退出；0=手动 Ctrl-C。
  --config FILE               YAML 配置，默认 configs/sentry_test.yaml。
  --port PORT                 浏览器预览端口，默认 8765。
  --rebuild                   强制重新编译 preview_serial。
  --serial-port PATH          仅 check：指定串口，默认 by-id 路径。
  -h, --help                  显示帮助。

典型流程:
  1) 先看符号（需要接管）：
       ./scripts/gimbal_track_test.sh check
  2) 只读预览，摆靶子：
       ./scripts/gimbal_track_test.sh preview
  3) 方向复现（靶子放画面下半部，按 Enter 只发 1 秒）：
       ./scripts/gimbal_track_test.sh track --pitch-sign invert --pulse 1.0
       ./scripts/gimbal_track_test.sh track --pitch-sign normal --pulse 1.0
  4) 连续跟踪（按 Enter 启停）：
       ./scripts/gimbal_track_test.sh track --pitch-sign invert --send-hz 60
  5) 真实开火验证（先确认方向/符号与靶子安全；配置中 aimer.auto_fire 必须为 true）：
       ./scripts/gimbal_track_test.sh track --pitch-sign invert --allow-fire --pulse 0.3
     注意：--allow-fire 会真实发送 AUTO_FIRE (0x0009)；默认 off 时只发 NO_FIRE 安全跟踪。
     警告：手动模式（下位机 IDLE）下 VRA 右区可直接连发，SWB 上拨不能停火；VRA 平时必须最左。
EOF
}

die() { echo "错误: $*" >&2; exit 1; }
info() { echo "[gimbal-test] $*"; }
warn() { echo "[gimbal-test] 警告: $*" >&2; }

# ---------- 参数解析 ----------
while [ $# -gt 0 ]; do
  case "$1" in
    check|preview|track)
      [ -z "$MODE" ] || die "只能指定一个子命令（当前已指定 $MODE）"
      MODE="$1"; shift ;;
    --config) [ $# -ge 2 ] || die "--config 缺参数"; CONFIG="$2"; shift 2 ;;
    --config=*) CONFIG="${1#*=}"; shift ;;
    --pitch-sign) [ $# -ge 2 ] || die "--pitch-sign 缺参数"; PITCH_SIGN="$2"; shift 2 ;;
    --pitch-sign=*) PITCH_SIGN="${1#*=}"; shift ;;
    --send-hz) [ $# -ge 2 ] || die "--send-hz 缺参数"; SEND_HZ="$2"; shift 2 ;;
    --send-hz=*) SEND_HZ="${1#*=}"; shift ;;
    --pulse) [ $# -ge 2 ] || die "--pulse 缺参数"; PULSE="$2"; shift 2 ;;
    --pulse=*) PULSE="${1#*=}"; shift ;;
    --duration) [ $# -ge 2 ] || die "--duration 缺参数"; DURATION="$2"; shift 2 ;;
    --duration=*) DURATION="${1#*=}"; shift ;;
    --port) [ $# -ge 2 ] || die "--port 缺参数"; PORT="$2"; shift 2 ;;
    --port=*) PORT="${1#*=}"; shift ;;
    --serial-port) [ $# -ge 2 ] || die "--serial-port 缺参数"; SERIAL_PORT="$2"; shift 2 ;;
    --serial-port=*) SERIAL_PORT="${1#*=}"; shift ;;
    --rebuild) REBUILD=1; shift ;;
    --allow-fire) ALLOW_FIRE=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) die "未知参数: $1（使用 --help 查看用法）" ;;
  esac
done

[ -n "$MODE" ] || { usage; exit 1; }
[[ "$PITCH_SIGN" == "normal" || "$PITCH_SIGN" == "invert" ]] || die "--pitch-sign 只能是 normal 或 invert"
[[ "$SEND_HZ" =~ ^[0-9]+([.][0-9]+)?$ ]] || die "--send-hz 必须是非负数"
[[ "$PULSE" =~ ^[0-9]+([.][0-9]+)?$ ]] || die "--pulse 必须是非负数"
[[ "$DURATION" =~ ^[0-9]+([.][0-9]+)?$ ]] || die "--duration 必须是非负数"

# --allow-fire 只影响真实发送（仅 track）；preview 仍只读，check 不发 0x0001。
if [ "$ALLOW_FIRE" -eq 1 ] && [ "$MODE" != "track" ]; then
  info "提示: --allow-fire 仅影响 track 的实际发送；当前 $MODE 模式不会发送 AUTO_FIRE。"
fi

# 相对 config 路径：优先当前目录，其次仓库目录
if [[ "$CONFIG" != /* ]]; then
  if [ -f "$CONFIG" ]; then
    CONFIG="$(cd "$(dirname "$CONFIG")" && pwd)/$(basename "$CONFIG")"
  else
    CONFIG="$REPO_DIR/$CONFIG"
  fi
fi

# ---------- 配置生成/校验 ----------
ensure_config() {
  [ -f "$BENCH_DIR/mjpeg_server.py" ] || die "缺少 $MJPEG_SRC"
  [ -f "$AXIS_HELPER" ] || die "缺少 $AXIS_HELPER"
  if [ ! -f "$CONFIG" ]; then
    if [ "$CONFIG" = "$DEFAULT_CONFIG" ] && [ -f "$HIK_CONFIG" ]; then
      info "未找到 $CONFIG，正在从 configs/sentry_hik.yaml 生成本地测试副本..."
      python3 - "$HIK_CONFIG" "$CONFIG" "$ALLOW_FIRE" <<'PY'
import re, sys
src, dst, allow_fire_arg = sys.argv[1], sys.argv[2], sys.argv[3]
allow_fire = allow_fire_arg == '1'
auto_fire_value = 'true' if allow_fire else 'false'
s = open(src, encoding='utf-8').read()
repls = [
    (r'(\n\s+exposure_ms:\s*)[0-9.]+', r'\g<1>2.0'),
    (r'(\n\s+fps:\s*)[0-9.]+', r'\g<1>120'),
    (r'(\n\s+exposure_us:\s*)[0-9.]+', r'\g<1>2000'),
    (r'(\n\s+gain_db:\s*)[0-9.]+', r'\g<1>0.0'),
    (r'(\n\s+threshold:\s*)[0-9.]+', r'\g<1>20'),
    (r'(\n\s+mock:\s*)(true|false)', r'\g<1>false'),
]
for pat, rep in repls:
    s2, n = re.subn(pat, rep, s, count=1)
    if n != 1:
        if pat.startswith(r'(\n\s+mock'):
            continue  # 不希望误改其他 mock；由下方校验兜底
        raise SystemExit(f'生成测试配置失败，找不到模式: {pat}')
    s = s2
# 生成的测试副本跟随 --allow-fire：默认 false（安全）；只有显式 --allow-fire 才写 true，
# 同时替换整行注释，避免出现 “auto_fire: true # 先禁火” 这种自相矛盾的说明。
if allow_fire:
    auto_fire_line = '  auto_fire: true            # --allow-fire 生成：允许真实开火（由 FireController 门控）；确认安全后再用'
else:
    auto_fire_line = '  auto_fire: false           # 整车 11 维验证阶段先禁火；验收通过后再打开'
s, n = re.subn(r'\n\s+auto_fire:\s*(true|false)[^\n]*', '\n' + auto_fire_line, s, count=1)
if n != 1:
    raise SystemExit('生成测试配置失败：aimer.auto_fire 未匹配')
# gimbal.port 固定为 by-id
s, n = re.subn(r'(\n\s+port:\s*)/dev/ttyACM0[^\n]*', r'\g<1>/dev/serial/by-id/usb-YueLuEmbedded_Vision_Comm_port_305C35883034-if00', s, count=1)
if n != 1:
    raise SystemExit('生成测试配置失败：gimbal.port 未匹配')
open(dst, 'w', encoding='utf-8').write(s)
print(f'[config] 已生成 {dst}（aimer.auto_fire={auto_fire_value}）')
PY
    else
      die "配置文件不存在: $CONFIG"
    fi
  fi

  # 默认（--allow-fire 关闭）强制 aimer.auto_fire=false；显式 --allow-fire 时才要求 true。
  local expect_auto_fire="false"
  if [ "$ALLOW_FIRE" -eq 1 ]; then
    expect_auto_fire="true"
  fi

  local parsed
  parsed="$(python3 - "$CONFIG" "$expect_auto_fire" "$MODE" <<'PY'
import re, shlex, sys
path = sys.argv[1]
want_auto_fire = sys.argv[2]
mode = sys.argv[3]
text = open(path, encoding='utf-8').read()
lines = text.splitlines()

def get(section, key):
    in_sec = False
    for line in lines:
        if re.match(rf'^{re.escape(section)}:\s*(#.*)?$', line):
            in_sec = True
            continue
        if in_sec:
            if re.match(r'^[A-Za-z_][\w-]*:\s*', line):
                break
            m = re.match(rf'^[ \t]+{re.escape(key)}:\s*([^#\n]+)', line)
            if m:
                return m.group(1).strip().strip('"\'')
    return None

checks = [
    ('aimer.auto_fire', 'aimer', 'auto_fire', want_auto_fire),
    ('gimbal.protocol', 'gimbal', 'protocol', 'seasky'),
    ('gimbal.angle_mode', 'gimbal', 'angle_mode', 'relative'),
    ('camera.name', 'camera', 'name', 'hikrobot'),
]
errors = []
for label, sec, key, want in checks:
    got = get(sec, key)
    if got is None:
        errors.append(f'{label} 缺失（需要 {want}）')
    elif got.lower() != want:
        errors.append(f'{label}={got}（需要 {want}）')
mock = get('gimbal', 'mock')
if mock is None:
    errors.append('gimbal.mock 缺失（需要 true 或 false）')
elif mock.lower() not in ('true', 'false'):
    errors.append(f'gimbal.mock={mock}（需要 true 或 false）')
elif mode != 'preview' and mock.lower() != 'false':
    errors.append(f'gimbal.mock={mock}（track/check 需要 false；没有下位机时请用 preview）')
imu = get('imu', 'name')
if imu is None:
    errors.append('imu.name 缺失')
elif mode == 'preview':
    if imu.lower() not in ('seasky', 'mock'):
        errors.append(f'imu.name={imu}（preview 支持 seasky 或 mock）')
elif imu.lower() != 'seasky':
    errors.append(f'imu.name={imu}（track/check 需要 seasky）')
port = get('gimbal', 'port')
if not port:
    errors.append('gimbal.port 缺失')
if errors:
    print('\n'.join(errors), file=sys.stderr)
    sys.exit(1)
print('CFG_SERIAL=' + shlex.quote(port))
print('CFG_MOCK=' + shlex.quote(mock.lower()))
print('CFG_IMU=' + shlex.quote(imu))
PY
)" || {
    if [ "$ALLOW_FIRE" -eq 1 ]; then
      die "配置校验失败: $CONFIG（--allow-fire 需要 aimer.auto_fire=true、seasky/relative、hikrobot；track/check 还需 gimbal.mock=false、imu.name=seasky）"
    fi
    die "配置校验失败: $CONFIG（需要 aimer.auto_fire=false、seasky/relative、hikrobot；track/check 还需 gimbal.mock=false、imu.name=seasky）"
  }
  eval "$parsed"
  [ -n "${CFG_SERIAL:-}" ] || die "无法读取 gimbal.port"

  if [ "$MODE" = "preview" ]; then
    if [ "${CFG_MOCK:-false}" = "true" ]; then
      MOCK_PREVIEW=1
      info "只读预览：配置已是 mock 云台（不打开下位机串口、不发送任何 0x0001）"
    elif [ ! -e "$CFG_SERIAL" ]; then
      # 无下位机串口：生成一个只读 mock 云台副本，避免 preview_serial 打开串口失败。
      local stamp mock_cfg
      stamp="$(date +%Y%m%d_%H%M%S)"
      mkdir -p "$BENCH_DIR/logs"
      mock_cfg="$BENCH_DIR/logs/preview_mock_${stamp}.yaml"
      python3 - "$CONFIG" "$mock_cfg" <<'PY'
import re, sys
src, dst = sys.argv[1], sys.argv[2]
text = open(src, encoding='utf-8').read()

def set_key(text, section, key, value):
    lines = text.splitlines()
    in_sec = False
    for i, line in enumerate(lines):
        if re.match(rf'^{re.escape(section)}:\s*(#.*)?$', line):
            in_sec = True
            continue
        if in_sec:
            if re.match(r'^[A-Za-z_][\w-]*:\s*', line):
                break
            m = re.match(rf'^(\s+{re.escape(key)}:\s*)([^#\n]*)(#.*)?$', line)
            if m:
                comment = ('  ' + m.group(3).strip()) if m.group(3) else ''
                lines[i] = m.group(1) + value + comment
                return '\n'.join(lines) + '\n'
    raise SystemExit(f'找不到 {section}.{key}')

for sec, key, val in [('gimbal', 'mock', 'true'), ('imu', 'name', 'mock'), ('aimer', 'auto_fire', 'false')]:
    text = set_key(text, sec, key, val)
open(dst, 'w', encoding='utf-8').write(text)
print(f'[mock-preview] {dst}')
PY
      [ -f "$mock_cfg" ] || die "生成 mock 云台预览配置失败: $mock_cfg"
      CONFIG="$mock_cfg"
      MOCK_PREVIEW=1
      info "未找到下位机串口 $CFG_SERIAL：只读预览改用 mock 云台副本 $CONFIG"
      info "（不打开串口、不发送任何 0x0001；画面/HUD 仍显示检测、跟踪、瞄准命令）"
    else
      info "只读预览使用真实云台串口 $CFG_SERIAL（只读，不发送任何 0x0001）"
    fi
  else
    [ -e "$CFG_SERIAL" ] || die "下位机串口不存在: $CFG_SERIAL；请检查 USB/供电，或先用 ./scripts/gimbal_track_test.sh preview 看相机自瞄窗口（无需串口）"
    if [ ! -r "$CFG_SERIAL" ] || [ ! -w "$CFG_SERIAL" ]; then
      die "当前用户无法读写串口 $CFG_SERIAL（当前组: $(id -nG)）；请重新登录使 dialout 生效，或临时用: sg dialout -c '<本脚本命令>'"
    fi
  fi

  if [ "$ALLOW_FIRE" -eq 1 ]; then
    info "配置通过: $CONFIG (gimbal.mock=${CFG_MOCK}, auto_fire=true, seasky, angle_mode=relative)"
    if [ "$MODE" = "track" ]; then
      warn "--allow-fire 已开启：Aimer 进入容差后 FireController 会真实发送 AUTO_FIRE (0x0009，至少保持 min_on_ms)！"
      warn "首次开火务必：确认云台方向/符号与靶子安全，优先 --pulse 0.2~0.5 做短脉冲；手放 SWA 可随时上拨。"
      if [[ "$PULSE" =~ ^0*([.]0*)?$ ]]; then
        warn "当前未设置 --pulse：按 Enter 后会持续开火直到再次按 Enter；建议先加 --pulse 0.3。"
      fi
    else
      warn "--allow-fire 已开启（$MODE 模式只读，不会发送任何 0x0001/AUTO_FIRE；仅配置校验与 HUD 决策显示）。"
    fi
  else
    info "配置通过: $CONFIG (gimbal.mock=${CFG_MOCK}, auto_fire=false, seasky, angle_mode=relative)"
  fi
}

# ---------- 编译 preview_serial ----------
build_preview() {
  [ -f "$PREVIEW_SRC" ] || die "缺少 $PREVIEW_SRC"
  local need=0
  [ -x "$PREVIEW_BIN" ] || need=1
  # 不仅比较 preview_serial.cpp，还要比较它链接的 build/ 静态库：相机倒置翻转
  # （camera.rotate_180）等改动在 libio.a 里，旧的 preview_serial 会看不到新行为。
  # 头文件改动不会更新 .a，但会改变 Command/AimDebug/FireController 布局与 HUD 逻辑，
  # 只重编 preview_serial.cpp 才能用上，因此一并作为依赖（-nt 比较）。
  local deps=(
    "$PREVIEW_SRC"
    "$REPO_DIR/io/command.hpp"
    "$REPO_DIR/io/wdu_sentry_protocol.hpp"
    "$REPO_DIR/tasks/auto_aim/aim_debug.hpp"
    "$REPO_DIR/tasks/auto_aim/aimer.hpp"
    "$REPO_DIR/tasks/auto_aim/fire_controller.hpp"
    "$REPO_DIR/tasks/auto_aim/projection.hpp"
    "$REPO_DIR/tasks/auto_aim/solver.hpp"
    "$REPO_DIR/tasks/auto_aim/target.hpp"
    "$REPO_DIR/src/aim_overlay.hpp"
    "$REPO_DIR/src/aim_overlay.cpp"
    "$REPO_DIR/src/aim_view.hpp"
    "$REPO_DIR/src/aim_view.cpp"
    "$REPO_DIR/io/gimbal.hpp"
    "$REPO_DIR/tools/trajectory.hpp"
    "$REPO_DIR/build/libaim_view.a"
    "$REPO_DIR/build/tasks/auto_aim/libauto_aim.a"
    "$REPO_DIR/build/io/libio.a"
    "$REPO_DIR/build/tools/libtools.a"
  )
  local dep
  for dep in "${deps[@]}"; do
    [ -e "$dep" ] || die "缺少 $dep；请先执行: cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMVS_SDK_ROOT=/opt/MVS && cmake --build build -j\$(nproc)"
    if [ -e "$PREVIEW_BIN" ] && [ "$dep" -nt "$PREVIEW_BIN" ]; then
      need=1
      info "检测到新构建产物 $(basename "$dep")，需要重编 preview_serial"
      break
    fi
  done
  [ "$REBUILD" -eq 1 ] && need=1
  [ "$need" -eq 0 ] && return 0

  # OpenVINO 可选：若 build/ 用 -DYC_WITH_OPENVINO=ON 配置，libauto_aim.a 中的
  # yolo_detector 会引用 OpenVINO 符号，手工链接 preview_serial 时必须补上对应库与 rpath。
  local ov_enabled=0
  if grep -q '^YC_WITH_OPENVINO:BOOL=ON' "$REPO_DIR/build/CMakeCache.txt" 2>/dev/null; then
    ov_enabled=1
  fi
  local openvino_libs=()
  local extra_rpaths=()
  if [ "$ov_enabled" -eq 1 ]; then
    local link_file="$REPO_DIR/build/CMakeFiles/sentry_main.dir/link.txt"
    if [ -f "$link_file" ]; then
      # Makefile 生成器：直接从 sentry_main 的实际链接命令里提取 OpenVINO 库和 rpath，
      # 兼容 OpenVINO 装在 venv / 自定义路径的情况。
      mapfile -t openvino_libs < <(tr ' ' '\n' < "$link_file" | grep -E '/libopenvino[^/]*\.so' | sort -u)
      local rpath
      rpath="$(tr ' ' '\n' < "$link_file" | grep -E '^-Wl,-rpath,.*openvino' | head -1 | sed 's/^-Wl,-rpath,//')"
      [ -z "$rpath" ] || extra_rpaths+=("-Wl,-rpath,$rpath")
    fi
    if [ "${#openvino_libs[@]}" -eq 0 ]; then
      # Ninja 等没有 link.txt 的生成器：从 OpenVINO_DIR 推断 libs 目录。
      local ov_dir
      ov_dir="$(grep -E '^OpenVINO_DIR(:[A-Z]+)?=' "$REPO_DIR/build/CMakeCache.txt" | head -1 | cut -d= -f2-)"
      local ov_libs_dir=""
      local cand
      for cand in "$ov_dir/../libs" "$ov_dir/../lib"; do
        if [ -n "$ov_dir" ] && [ -d "$cand" ]; then
          ov_libs_dir="$(cd "$cand" && pwd)"
          break
        fi
      done
      if [ -n "$ov_libs_dir" ]; then
        local ov_lib
        for ov_lib in "$ov_libs_dir"/libopenvino.so*; do
          [ -e "$ov_lib" ] && openvino_libs+=("$ov_lib")
        done
        [ "${#openvino_libs[@]}" -eq 0 ] || extra_rpaths+=("-Wl,-rpath,$ov_libs_dir")
      fi
    fi
    if [ "${#openvino_libs[@]}" -eq 0 ]; then
      die "build/ 启用了 OpenVINO，但找不到 libopenvino；请检查 build/CMakeCache.txt 的 OpenVINO_DIR 并重新构建 build/"
    fi
  fi

  info "编译 preview_serial..."
  ( cd "$REPO_DIR" && g++ -std=c++17 -O2 -DNDEBUG -I"$REPO_DIR" $(pkg-config --cflags opencv4) \
      "$PREVIEW_SRC" -o "$PREVIEW_BIN" \
      -Wl,--start-group build/libaim_view.a build/tasks/auto_aim/libauto_aim.a build/io/libio.a build/tools/libtools.a -Wl,--end-group \
      /opt/MVS/lib/64/libMvCameraControl.so ${openvino_libs[@]+"${openvino_libs[@]}"} \
      $(pkg-config --libs opencv4) -lpthread -Wl,-rpath,/opt/MVS/lib/64 \
      ${extra_rpaths[@]+"${extra_rpaths[@]}"} ) \
    || die "preview_serial 编译失败"
  info "已编译: $PREVIEW_BIN"
}

# ---------- 硬件/进程检查 ----------
check_no_services() {
  local existing
  # -x 按进程名精确匹配 preview_serial，避免匹配到命令行里带该路径的 shell
  existing="$(pgrep -x preview_serial -a 2>/dev/null || true)"
  [ -z "$existing" ] || die "已有 preview_serial 在运行，请先结束: $existing"
  existing="$(pgrep -af "python3 .*${BENCH_DIR}/mjpeg_server.py" 2>/dev/null || true)"
  [ -z "$existing" ] || die "已有 mjpeg_server 在运行，请先结束: $existing"
}

check_hardware() {
  local serial="${1:-}"
  echo "[gimbal-test] 检查设备..."
  lsusb 2>/dev/null | grep -qi '2bdf:0001' || die "未发现海康 MV-CS016-10UC（lsusb 无 2bdf:0001）；请检查 USB3 线和供电"
  if [ "$MODE" = "preview" ] && [ "$MOCK_PREVIEW" -eq 1 ]; then
    echo "[gimbal-test] mock 云台只读预览：跳过下位机串口检查（不打开串口、不发 0x0001）"
  else
    [ -n "$serial" ] || die "缺少下位机串口路径"
    [ -e "$serial" ] || die "串口不存在: $serial"
    if [ ! -r "$serial" ] || [ ! -w "$serial" ]; then
      echo "错误: 当前用户无法读写串口 $serial" >&2
      echo "当前用户组: $(id -nG)" >&2
      echo "请确认已加入 dialout 组并重新登录；临时可用: sg dialout -c '<本脚本命令>'" >&2
      exit 1
    fi
  fi
  check_no_services
  if ss -ltn 2>/dev/null | awk '{print $4}' | grep -Eq "[:.]${PORT}$"; then
    die "端口 $PORT 已被占用（可换 --port）"
  fi
}

# ---------- 服务启动/清理 ----------
SEND_FLAG=""
PREVIEW_PID=""
MJPEG_PID=""
PREVIEW_OUT=""
MJPEG_OUT=""
CLEANED=0
SERVICES_STARTED=0

cleanup() {
  [ "$CLEANED" -eq 1 ] && return 0
  CLEANED=1
  set +e
  [ -n "$SEND_FLAG" ] && rm -f "$SEND_FLAG"
  if [ -n "$PREVIEW_PID" ] && kill -0 "$PREVIEW_PID" 2>/dev/null; then kill "$PREVIEW_PID" 2>/dev/null; fi
  if [ -n "$MJPEG_PID" ] && kill -0 "$MJPEG_PID" 2>/dev/null; then kill "$MJPEG_PID" 2>/dev/null; fi
  [ -n "$PREVIEW_PID" ] && wait "$PREVIEW_PID" 2>/dev/null
  [ -n "$MJPEG_PID" ] && wait "$MJPEG_PID" 2>/dev/null
  if [ "$SERVICES_STARTED" -eq 1 ]; then
    echo
    echo "[cleanup] 已停止预览/HTTP 服务并删除发送标志（云台不会再收到新指令）"
    [ -n "$PREVIEW_OUT" ] && [ -f "$PREVIEW_OUT" ] && echo "[cleanup] 预览输出: $PREVIEW_OUT"
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

start_services() {
  SERVICES_STARTED=1
  local stamp logdir
  stamp="$(date +%Y%m%d_%H%M%S)"
  logdir="$BENCH_DIR/logs"
  mkdir -p "$logdir" "$BENCH_DIR/frames"
  PREVIEW_OUT="$logdir/preview_serial_${stamp}.out"
  MJPEG_OUT="$logdir/mjpeg_${stamp}.out"
  SEND_FLAG="$BENCH_DIR/.gimbal_send_enable_$$"
  rm -f "$SEND_FLAG" "$BENCH_DIR/frames/frame.jpg"

  nohup python3 "$MJPEG_SRC" --host "$HTTP_HOST" --port "$PORT" \
    --frame "$BENCH_DIR/frames/frame.jpg" > "$MJPEG_OUT" 2>&1 &
  MJPEG_PID=$!

  local preview_args=( "$CONFIG" --out "$BENCH_DIR/frames" --max-seconds 3600 --preview-fps 20 --jpeg-quality 85 )
  if [ "$MODE" = "track" ]; then
    preview_args+=( --send-flag "$SEND_FLAG" --send-hz "$SEND_HZ" )
    [ "$PITCH_SIGN" = "invert" ] && preview_args+=( --invert-pitch )
    # 安全：默认 track 只发 NO_FIRE 安全跟踪（云台跟踪，摩擦轮/拨弹停）；
    # 只有显式 --allow-fire 才允许 AUTO_AIM/AUTO_FIRE（且配置 auto_fire=true）。
    if [ "$ALLOW_FIRE" -eq 1 ]; then
      preview_args+=( --allow-fire )
    else
      preview_args+=( --tracking-only )
    fi
  fi

  (
    cd "$REPO_DIR"
    export LD_LIBRARY_PATH="/opt/MVS/lib/64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    export MVCAM_COMMON_RUNENV=/opt/MVS/lib/64
    export MVCAM_SDK_PATH=/opt/MVS
    export YC_LOG_DIR="$logdir"
    exec stdbuf -oL -eL "$PREVIEW_BIN" "${preview_args[@]}"
  ) > "$PREVIEW_OUT" 2>&1 &
  PREVIEW_PID=$!

  local ok=0 i
  for i in $(seq 1 100); do
    if ! kill -0 "$PREVIEW_PID" 2>/dev/null; then
      echo "错误: preview_serial 启动失败，日志如下:" >&2
      tail -n 40 "$PREVIEW_OUT" >&2 || true
      exit 1
    fi
    if grep -q '\[live\] first frame' "$PREVIEW_OUT" 2>/dev/null \
       && curl -fsS -m 1 "http://127.0.0.1:${PORT}/health" >/dev/null 2>&1; then
      ok=1; break
    fi
    sleep 0.2
  done
  [ "$ok" -eq 1 ] || { echo "错误: 预览未在 20s 内就绪，日志如下:" >&2; tail -n 50 "$PREVIEW_OUT" >&2 || true; exit 1; }
  sleep 0.3
}

current_mode() {
  sed -nE 's/.*\[live\] gimbal mode -> ([0-9]+).*/\1/p' "$PREVIEW_OUT" 2>/dev/null | tail -1 || true
}
latest_status() {
  grep -E '\[live\] fps=' "$PREVIEW_OUT" 2>/dev/null | tail -1 || true
}

print_browser_info() {
  local ip
  ip="$(hostname -I 2>/dev/null | awk '{print $1}')"
  [ -n "$ip" ] || ip="127.0.0.1"
  echo "=============================================================="
  echo " 浏览器实时预览: http://${ip}:${PORT}/"
  echo " 如局域网打不开: 在 VS Code Ports 转发 ${PORT} 后打开 http://127.0.0.1:${PORT}/"
  if [ "$MOCK_PREVIEW" -eq 1 ]; then
    echo " 当前云台模式: mock 云台（不打开串口、不发 0x0001；HUD 仍显示检测/跟踪/瞄准命令）"
  else
    echo " 当前下位机模式: $(current_mode)（1=AUTO_AIM / 0=IDLE）"
  fi
  echo " 预览日志: $PREVIEW_OUT"
  echo "=============================================================="
}

# ---------- 模式实现 ----------
run_check() {
  local port="${SERIAL_PORT:-$DEFAULT_SERIAL}"
  [ -x "$AXIS_HELPER" ] || die "缺少 $AXIS_HELPER"
  [ -e "$port" ] || die "串口不存在: $port"
  if [ ! -r "$port" ] || [ ! -w "$port" ]; then
    echo "错误: 当前用户无法读写串口 $port（当前组: $(id -nG)）" >&2
    echo "请重新登录使 dialout 生效，或临时用: sg dialout -c '<本脚本命令>'" >&2
    exit 1
  fi
  check_no_services
  echo "[gimbal-test] 单帧轴检查：请确认 SWA/SWB 已接管（active=1），云台周围安全。"
  echo "[gimbal-test] 安全：检查只发 AUTO_AIM（不发 AUTO_FIRE），但手动模式下 VRA 右区仍可直接连发！"
  echo "[gimbal-test] 务必清空供弹管/弹匣、VRA 最左、手放 SWA；SWB 上拨不是停火。"
  echo "[gimbal-test] 将发送 pitch ±6°、yaw ±6° 单帧，并打印 C 板姿态变化。"
  python3 "$AXIS_HELPER" --port "$port"
}

run_preview() {
  start_services
  if [ "$MOCK_PREVIEW" -eq 1 ]; then
    echo "mock 云台只读预览：不打开下位机串口、不发送任何 0x0001，云台不会动；画面/HUD 与实车相同。"
  else
    echo "只读预览模式：不发送任何 0x0001，云台不会动。"
  fi
  if [ "$ALLOW_FIRE" -eq 1 ]; then
    echo "提示: 只读预览不会发送任何 0x0001；--allow-fire 在此模式只影响配置校验/HUD 决策显示。"
  fi
  if [ "$DURATION" -gt 0 ]; then
    echo "将在 ${DURATION}s 后自动退出；按 Ctrl-C 可提前结束。"
  else
    echo "按 Ctrl-C 结束。"
  fi
  print_browser_info
  if [ "$DURATION" -gt 0 ]; then
    sleep "$DURATION"
  else
    wait "$PREVIEW_PID"
  fi
}

run_track() {
  start_services
  echo "跟踪模式：pitch-sign=${PITCH_SIGN}，send-hz=${SEND_HZ}，pulse=${PULSE}s"
  if [ "$ALLOW_FIRE" -eq 1 ]; then
    echo "开火已允许（--allow-fire）：aimer.auto_fire=true，FireController 会在进入容差后发送 AUTO_FIRE (0x0009，至少保持 min_on_ms)！"
    echo "首次请优先用 --pulse 0.2~0.5 短脉冲；异常立即上拨 SWA，或按 Ctrl-C。"
    echo "安全：实弹前必须清场、手放 SWA、VRA 先拧到最左；SWB 上拨不是停火！"
  else
    echo "开火已禁用：安全跟踪（--tracking-only），只发 NO_FIRE（0x0000）；摩擦轮 OFF、拨弹停；云台仍跟踪。"
    echo "    绝不发送 AUTO_AIM/AUTO_FIRE；仍须清空供弹管并保持 VRA 最左，防止手动模式误开火。"
  fi
  echo "方向判据：靶子在画面下方时，正确跟踪 = 云台向下追（靶子在画面中向上回中）。"
  echo "          若你看到云台向上 → 当前发送的 pitch 符号反了。"
  if [ "$PITCH_SIGN" = "invert" ]; then
    echo "当前发送前取反（适用于下位机仍把 +pitch 当抬头时）。"
  else
    echo "当前直接发送上位机下正（适用于下位机已取反修正后）。"
  fi
  echo "启动时只读，不会动云台；按 Enter 才启用发送。"
  print_browser_info

  local send_enabled=0 ans mode status
  while true; do
    if ! kill -0 "$PREVIEW_PID" 2>/dev/null; then
      echo "错误: preview_serial 已退出，日志结尾:" >&2
      tail -n 30 "$PREVIEW_OUT" >&2 || true
      break
    fi
    mode="$(current_mode)"
    status="$(latest_status)"
    echo
    echo "下位机 mode=${mode:-?} | ${status:-<等待第一帧>}"
    if [ "$send_enabled" -eq 1 ] && [ "$mode" != "1" ]; then
      # 离开 AUTO_AIM 立即撤防并退出：IDLE/手动下 VRA 右区可直接连发，绝不能保持“发送中”。
      rm -f "$SEND_FLAG"
      send_enabled=0
      echo "!! 下位机离开 AUTO_AIM（mode=${mode:-?}）：已立即停止发送；不再自动恢复。" >&2
      echo "!! 手动模式 VRA 右区=连发；请保持 VRA 最左 / 上拨 SWA；SWB 上拨不是停火。" >&2
      break
    fi
    if [ "$send_enabled" -eq 1 ]; then
      if ! read -r -p "[Enter] 停止发送，[q] 退出 > " ans; then break; fi
    else
      if ! read -r -p "[Enter] 启用发送，[q] 退出 > " ans; then break; fi
    fi
    case "${ans:-}" in
      q|Q|quit|exit) break ;;
    esac
    if [ "$send_enabled" -eq 0 ]; then
      mode="$(current_mode)"
      if [ "$mode" != "1" ]; then
        echo "下位机当前不是 AUTO_AIM（mode=${mode:-?}）。请先下拨 SWA/SWB 接管，"
        echo "等浏览器 HUD 显示 mode=AUTO_AIM 后，再按 Enter。"
        continue
      fi
      if ! grep -q 'target=tracking' <<<"$status"; then
        echo "提示：最近不是 target=tracking；建议先把靶子完整放到画面下半部（y≈750~850）再启用。"
      fi
      touch "$SEND_FLAG"
      send_enabled=1
      echo "发送已启用：pitch-sign=${PITCH_SIGN}, send-hz=${SEND_HZ}。"
      if [ "$ALLOW_FIRE" -eq 1 ]; then
        echo "开火已允许：下位机可能收到 AUTO_FIRE (0x0009)；异常请上拨 SWA 或按 Enter 停止。"
      fi
      echo "安全：保持 VRA 最左；手放 SWA；SWB 上拨不是停火（手动 VRA/SWD 会直接控制发射）！"
      echo "发送期间若下位机离开 AUTO_AIM，脚本会立即撤防退出。"
      echo "异常请立即上拨 SWA，或再按 Enter 停止。"
      if [ "$PULSE" -gt 0 ]; then
        sleep "$PULSE"
        rm -f "$SEND_FLAG"
        send_enabled=0
        echo "短脉冲 ${PULSE}s 结束，发送已停止。"
      fi
    else
      rm -f "$SEND_FLAG"
      send_enabled=0
      echo "发送已停止。"
    fi
  done
}

# ---------- 主流程 ----------
case "$MODE" in
  check)
    run_check
    ;;
  preview)
    ensure_config
    build_preview
    check_hardware "$CFG_SERIAL"
    run_preview
    ;;
  track)
    ensure_config
    build_preview
    check_hardware "$CFG_SERIAL"
    run_track
    ;;
esac
