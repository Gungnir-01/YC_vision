#!/usr/bin/env bash
# ============================================================================
# 装甲板 YOLO-OBB 数据集采集启动器（复用内参标定的浏览器拍摄窗口）
#
# 用法：
#   ./scripts/capture_dataset.sh [--name SESSION] [--config FILE] [--port PORT]
#                                [--max N] [--preview-fps N] [--prefix PREFIX]
#
# 默认：
#   config = configs/sentry_dataset_capture.yaml  (当前室内 40 fps / 16 ms / 12 dB)
#   name   = 年月日_时分秒
#   输出   = data/dataset/<name>/{images,labels,config_used.yaml,camera.log,ui.log}
#   UI     = http://<NUC-IP>:8766/ （同一套 calibration_ui.py，--mode dataset）
#
# 页面读取实时画面，空格/S=保存无损 PNG，U=撤销，Q=结束采集；保存原分辨率、
# camera.rotate_180 已应用，不带检测框/HUD，适合后续人工标 OBB。
#
# 曝光/照明必须与最终部署一致！本默认 16 ms/12 dB 是 2026-12-30 当前室内实测
# 可用值（均值约 31/255）；强光场地可改用 configs/sentry_test.yaml（5 ms/10 dB）。
# ============================================================================
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONFIG="$REPO_DIR/configs/sentry_dataset_capture.yaml"
NAME="$(date +%Y%m%d_%H%M%S)"
PORT=8766
MAX=800
PREVIEW_FPS=10
PREFIX=armor
ROOT="$REPO_DIR/data/dataset"

usage() {
  grep -E '^#( |$)' "$0" | sed 's/^# \{0,1\}//' | head -30
}

while [ $# -gt 0 ]; do
  case "$1" in
    --name) NAME="${2:?}"; shift 2 ;;
    --name=*) NAME="${1#*=}"; shift ;;
    --config) CONFIG="${2:?}"; shift 2 ;;
    --config=*) CONFIG="${1#*=}"; shift ;;
    --port) PORT="${2:?}"; shift 2 ;;
    --port=*) PORT="${1#*=}"; shift ;;
    --max) MAX="${2:?}"; shift 2 ;;
    --max=*) MAX="${1#*=}"; shift ;;
    --preview-fps) PREVIEW_FPS="${2:?}"; shift 2 ;;
    --preview-fps=*) PREVIEW_FPS="${1#*=}"; shift ;;
    --prefix) PREFIX="${2:?}"; shift 2 ;;
    --prefix=*) PREFIX="${1#*=}"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "未知参数: $1" >&2; usage >&2; exit 2 ;;
  esac
done

case "$NAME" in
  *[!A-Za-z0-9_.-]*) echo "name 只能包含字母、数字、下划线、点和短横线: $NAME" >&2; exit 2 ;;
esac
[ -f "$CONFIG" ] || { echo "配置不存在: $CONFIG" >&2; exit 2; }
[ -x "$REPO_DIR/build/camera_snapshot_test" ] || { echo "缺少 build/camera_snapshot_test，请先构建" >&2; exit 2; }
[ -f "$REPO_DIR/tools/calibration/calibration_ui.py" ] || { echo "缺少 calibration_ui.py" >&2; exit 2; }
command -v python3 >/dev/null || { echo "缺少 python3" >&2; exit 2; }
# 相机只能被一个进程打开；避免抢占正在跑的自瞄/预览。
for proc in preview_serial sentry_main camera_record_test camera_snapshot_test; do
  if pgrep -x "$proc" >/dev/null 2>&1; then
    echo "检测到 $proc 正在运行；请先结束它，避免抢占相机。" >&2
    exit 2
  fi
done

OUT="$ROOT/$NAME"
IMAGES="$OUT/images"
LABELS="$OUT/labels"
CTL="$OUT/ctl"
mkdir -p "$IMAGES" "$LABELS" "$CTL"
cp "$CONFIG" "$OUT/config_used.yaml"
{
  echo "session: $NAME"
  echo "created: $(date -Iseconds)"
  echo "config: $CONFIG"
  echo "images: $IMAGES"
  echo "port: $PORT"
  echo "note: raw lossless upright PNG, no detection overlay; 9-column YOLO-OBB labels go to labels/<same-stem>.txt"
} > "$OUT/SESSION.txt"
# 写清实际曝光/增益，便于标注与训练记录
grep -nE 'exposure_us:|gain_db:|fps:|rotate_180|width:|height:' "$CONFIG" | head -12 >> "$OUT/SESSION.txt"

export LD_LIBRARY_PATH="/opt/MVS/lib/64:${LD_LIBRARY_PATH:-}"

cleanup() {
  [ -n "${CAM_PID:-}" ] && kill "$CAM_PID" 2>/dev/null || true
  [ -n "${UI_PID:-}" ] && kill "$UI_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# UI 先起，确认端口/页面可用，再开相机；网页开头会显示“等待相机第一帧”。
python3 "$REPO_DIR/tools/calibration/calibration_ui.py" --mode dataset \
  --control-dir "$CTL" --images-dir "$IMAGES" --port "$PORT" \
  > "$OUT/ui.log" 2>&1 &
UI_PID=$!
sleep 1
if ! kill -0 "$UI_PID" 2>/dev/null; then
  echo "浏览器采集界面启动失败，日志：" >&2
  cat "$OUT/ui.log" >&2 || true
  exit 1
fi

IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
IP="${IP:-127.0.0.1}"
echo "=============================================================="
echo " 会话: $NAME"
echo " 页码: http://$IP:$PORT/   (端口转发: http://127.0.0.1:$PORT/)"
echo " 图像: $IMAGES"
echo " 标签目录(空): $LABELS"
echo " 配置: $CONFIG"
echo " 操作: 空格/S 保存 · U 撤销 · Q 结束采集 (保存无损 PNG，无 HUD)"
echo " 提示: 保持曝光/照明/对焦/镜头不变；按最后一段完整场次划分 train/val/test。"
echo "=============================================================="

./build/camera_snapshot_test "$CONFIG" "$IMAGES" "$PREFIX" \
  --control-dir "$CTL" --preview-fps "$PREVIEW_FPS" --max "$MAX" \
  > "$OUT/camera.log" 2>&1 &
CAM_PID=$!

# 等相机进程退出（Q 或达到 --max）；UI 服务器随之关闭。
rc=0
wait "$CAM_PID" || rc=$?
sleep 1
if [ "$rc" -ne 0 ]; then
  echo "相机采集进程异常退出（rc=$rc），日志末尾：" >&2
  tail -20 "$OUT/camera.log" >&2 || true
fi
echo "采集结束：已保存图像见 $IMAGES（日志 $OUT/camera.log）"
exit "$rc"
