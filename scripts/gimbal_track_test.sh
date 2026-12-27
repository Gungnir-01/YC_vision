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
#
# 子命令：
#   check    只做单帧 Yaw/Pitch 轴检查（不需要相机/预览），读下位机 C 板姿态，
#            并给出应使用 --pitch-sign normal 还是 invert 的结论。
#   preview  只开浏览器实时预览（http://<NUC-IP>:8765/），不发任何 0x0001，云台不会动。
#   track    开预览 + 真实下位机控制；默认只读，按 Enter 后才开始发 0x0001，
#            再按 Enter 停止；q 退出。Ctrl-C 随时安全退出并清掉发送标志。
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
#   - 强制要求 config 中 aimer.auto_fire=false、gimbal.mock=false，否则拒绝启动；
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
SERIAL_PORT="${SERIAL_PORT:-}"
CFG_SERIAL=""

usage() {
  cat <<'EOF'
用法:
  ./scripts/gimbal_track_test.sh check
  ./scripts/gimbal_track_test.sh preview [--duration SEC] [--port PORT] [--config FILE]
  ./scripts/gimbal_track_test.sh track [--pitch-sign normal|invert] [--send-hz HZ]
                                       [--pulse SEC] [--port PORT] [--config FILE]

子命令:
  check    单帧 Yaw/Pitch 轴检查（不打开相机/预览）。需要 SWA/SWB 已接管 active=1；
           会发送 pitch ±6°、yaw ±6° 单帧并打印下位机 C 板 yaw/pitch 变化。
  preview  只读浏览器实时预览，不发 0x0001；Ctrl-C 结束。
  track    浏览器预览 + 真实下位机控制；启动时只读，按 Enter 启用/停止发送，q 退出。

常用选项:
  --pitch-sign normal|invert  默认 invert。
                              invert = 发送前把上位机下正 pitch 取反（当前下位机未修正时用）；
                              normal = 直接发送上位机下正 pitch（下位机已取反修正后用）。
  --send-hz HZ                发送频率，默认 60；0 表示每个相机帧（约 120 Hz）。
  --pulse SEC                 仅 track：按 Enter 后只发送 SEC 秒再自动停止，适合方向复现。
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
EOF
}

die() { echo "错误: $*" >&2; exit 1; }
info() { echo "[gimbal-test] $*"; }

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
    -h|--help) usage; exit 0 ;;
    *) die "未知参数: $1（使用 --help 查看用法）" ;;
  esac
done

[ -n "$MODE" ] || { usage; exit 1; }
[[ "$PITCH_SIGN" == "normal" || "$PITCH_SIGN" == "invert" ]] || die "--pitch-sign 只能是 normal 或 invert"
[[ "$SEND_HZ" =~ ^[0-9]+([.][0-9]+)?$ ]] || die "--send-hz 必须是非负数"
[[ "$PULSE" =~ ^[0-9]+([.][0-9]+)?$ ]] || die "--pulse 必须是非负数"
[[ "$DURATION" =~ ^[0-9]+([.][0-9]+)?$ ]] || die "--duration 必须是非负数"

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
      python3 - "$HIK_CONFIG" "$CONFIG" <<'PY'
import re, sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src, encoding='utf-8').read()
repls = [
    (r'(\n\s+exposure_ms:\s*)[0-9.]+', r'\g<1>2.0'),
    (r'(\n\s+fps:\s*)[0-9.]+', r'\g<1>120'),
    (r'(\n\s+exposure_us:\s*)[0-9.]+', r'\g<1>2000'),
    (r'(\n\s+gain_db:\s*)[0-9.]+', r'\g<1>0.0'),
    (r'(\n\s+threshold:\s*)[0-9.]+', r'\g<1>20'),
    (r'(\n\s+auto_fire:\s*)(true|false)', r'\g<1>false'),
    (r'(\n\s+mock:\s*)(true|false)', r'\g<1>false'),
]
for pat, rep in repls:
    s2, n = re.subn(pat, rep, s, count=1)
    if n != 1:
        if pat.startswith(r'(\n\s+mock'):
            continue  # 不希望误改其他 mock；由下方校验兜底
        raise SystemExit(f'生成测试配置失败，找不到模式: {pat}')
    s = s2
# gimbal.port 固定为 by-id
s, n = re.subn(r'(\n\s+port:\s*)/dev/ttyACM0[^\n]*', r'\g<1>/dev/serial/by-id/usb-YueLuEmbedded_Vision_Comm_port_305C35883034-if00', s, count=1)
if n != 1:
    raise SystemExit('生成测试配置失败：gimbal.port 未匹配')
open(dst, 'w', encoding='utf-8').write(s)
print(f'[config] 已生成 {dst}')
PY
    else
      die "配置文件不存在: $CONFIG"
    fi
  fi

  local parsed
  parsed="$(python3 - "$CONFIG" <<'PY'
import re, shlex, sys
path = sys.argv[1]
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
    ('gimbal.mock', 'gimbal', 'mock', 'false'),
    ('aimer.auto_fire', 'aimer', 'auto_fire', 'false'),
    ('gimbal.protocol', 'gimbal', 'protocol', 'seasky'),
    ('gimbal.angle_mode', 'gimbal', 'angle_mode', 'relative'),
    ('camera.name', 'camera', 'name', 'hikrobot'),
    ('imu.name', 'imu', 'name', 'seasky'),
]
errors = []
for label, sec, key, want in checks:
    got = get(sec, key)
    if got is None:
        errors.append(f'{label} 缺失（需要 {want}）')
    elif got.lower() != want:
        errors.append(f'{label}={got}（需要 {want}）')
port = get('gimbal', 'port')
if not port:
    errors.append('gimbal.port 缺失')
if errors:
    print('\n'.join(errors), file=sys.stderr)
    sys.exit(1)
print('CFG_SERIAL=' + shlex.quote(port))
PY
)" || die "配置校验失败: $CONFIG（需要 gimbal.mock=false、aimer.auto_fire=false、seasky/relative、hikrobot、seasky）"
  eval "$parsed"
  [ -n "${CFG_SERIAL:-}" ] || die "无法读取 gimbal.port"
  info "配置通过: $CONFIG (gimbal.mock=false, auto_fire=false, seasky, angle_mode=relative)"
}

# ---------- 编译 preview_serial ----------
build_preview() {
  [ -f "$PREVIEW_SRC" ] || die "缺少 $PREVIEW_SRC"
  local need=0
  [ -x "$PREVIEW_BIN" ] || need=1
  # 不仅比较 preview_serial.cpp，还要比较它链接的 build/ 静态库：相机倒置翻转
  # （camera.rotate_180）等改动在 libio.a 里，旧的 preview_serial 会看不到新行为。
  local deps=(
    "$PREVIEW_SRC"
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
  local serial="$1"
  echo "[gimbal-test] 检查设备..."
  lsusb 2>/dev/null | grep -qi '2bdf:0001' || die "未发现海康 MV-CS016-10UC（lsusb 无 2bdf:0001）；请检查 USB3 线和供电"
  [ -e "$serial" ] || die "串口不存在: $serial"
  if [ ! -r "$serial" ] || [ ! -w "$serial" ]; then
    echo "错误: 当前用户无法读写串口 $serial" >&2
    echo "当前用户组: $(id -nG)" >&2
    echo "请确认已加入 dialout 组并重新登录；临时可用: sg dialout -c '<本脚本命令>'" >&2
    exit 1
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
  echo " 当前下位机模式: $(current_mode)（1=AUTO_AIM / 0=IDLE）"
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
  echo "[gimbal-test] 将发送 pitch ±6°、yaw ±6° 单帧，并打印 C 板姿态变化。"
  python3 "$AXIS_HELPER" --port "$port"
}

run_preview() {
  start_services
  echo "只读预览模式：不发送任何 0x0001，云台不会动。"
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
