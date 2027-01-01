#!/usr/bin/env bash
# ============================================================================
# 连续视频数据集采集启动器（NUC 相机直连；录完交给自动抽帧/预标注/训练流程）
#
# 用法：
#   ./scripts/record_dataset_video.sh --name 20261231_a --seconds 30
#   ./scripts/record_dataset_video.sh --name 20261231_b --seconds 20 --fps 40
#
# 默认：
#   config = configs/sentry_dataset_capture.yaml  (当前室内 40 fps / 16 ms / 12 dB)
#   输出   = data/dataset/videos/<name>.avi（MJPG，1440x1080，rotate_180 已应用）
#   元数据 = data/dataset/videos/<name>.txt 与 <name>.config.yaml
#
# 拍摄建议：每段 20~60 s；目标旋转/移动/推拉；覆盖红/蓝和远近；一段内不要改曝光/
# 对焦/光圈；强光场地用 --config configs/sentry_test.yaml（5 ms/10 dB）。
# 录完把 <name> 告诉助手，会自动抽帧、用当前 v2 模型预标注、合并旧数据并训练 v3；
# 自动标注是 pseudo-label，先看检测率和 contact sheet 再决定是否入训。
# ============================================================================
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONFIG="$REPO_DIR/configs/sentry_dataset_capture.yaml"
NAME="$(date +%Y%m%d_%H%M%S)"
SECONDS_TO_RECORD=30
FPS=40
OUT_DIR="$REPO_DIR/data/dataset/videos"

usage() {
  grep -E '^#( |$)' "$0" | sed 's/^# \{0,1\}//' | head -24
}

while [ $# -gt 0 ]; do
  case "$1" in
    --name) NAME="${2:?}"; shift 2 ;;
    --name=*) NAME="${1#*=}"; shift ;;
    --seconds|--duration) SECONDS_TO_RECORD="${2:?}"; shift 2 ;;
    --seconds=*|--duration=*) SECONDS_TO_RECORD="${1#*=}"; shift ;;
    --fps) FPS="${2:?}"; shift 2 ;;
    --fps=*) FPS="${1#*=}"; shift ;;
    --config) CONFIG="${2:?}"; shift 2 ;;
    --config=*) CONFIG="${1#*=}"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "未知参数: $1" >&2; usage >&2; exit 2 ;;
  esac
done

case "$NAME" in
  *[!A-Za-z0-9_.-]*) echo "name 只能包含字母、数字、下划线、点和短横线: $NAME" >&2; exit 2 ;;
esac
[ -f "$CONFIG" ] || { echo "配置不存在: $CONFIG" >&2; exit 2; }
[ -x "$REPO_DIR/build/camera_record_test" ] || { echo "缺少 build/camera_record_test，请先构建" >&2; exit 2; }
case "$FPS" in (*[!0-9]*|'') echo "fps 必须是正整数" >&2; exit 2 ;; esac
case "$SECONDS_TO_RECORD" in (*[!0-9]*|'') echo "seconds 必须是正整数" >&2; exit 2 ;; esac
[ "$FPS" -ge 1 ] && [ "$SECONDS_TO_RECORD" -ge 1 ] || { echo "fps/seconds 必须 >=1" >&2; exit 2; }
for proc in preview_serial sentry_main camera_record_test camera_snapshot_test; do
  if pgrep -x "$proc" >/dev/null 2>&1; then
    echo "检测到 $proc 正在运行；请先结束它，避免抢占相机。" >&2
    exit 2
  fi
done

mkdir -p "$OUT_DIR"
OUT="$OUT_DIR/$NAME.avi"
[ ! -e "$OUT" ] || { echo "输出已存在: $OUT（换 --name）" >&2; exit 2; }
MAX_FRAMES=$((FPS * SECONDS_TO_RECORD))
cp "$CONFIG" "$OUT_DIR/$NAME.config.yaml"
{
  echo "name: $NAME"
  echo "created: $(date -Iseconds)"
  echo "config: $CONFIG"
  echo "video: $OUT"
  echo "fps: $FPS"
  echo "seconds: $SECONDS_TO_RECORD"
  echo "max_frames: $MAX_FRAMES"
  echo "camera: 1440x1080 BayerRG8, rotate_180 applied; see <name>.config.yaml"
  echo "note: continuous MJPG video; auto pipeline samples frames, pseudo-labels with v2, merges and retrains."
} > "$OUT_DIR/$NAME.txt"
grep -nE 'exposure_us:|gain_db:|fps:|rotate_180|width:|height:' "$CONFIG" | head -12 >> "$OUT_DIR/$NAME.txt"

echo "=============================================================="
echo " 录制: $NAME"
echo " 输出: $OUT"
echo " 时长: ${SECONDS_TO_RECORD}s @ ${FPS}fps (${MAX_FRAMES} frames)"
echo " 配置: $CONFIG"
echo " 建议: 目标旋转/移动/推拉；红蓝/远近；一段内不要改曝光/对焦。"
echo "=============================================================="
./build/camera_record_test "$CONFIG" "$OUT" "$MAX_FRAMES" "$FPS"
echo "录制结束: $OUT"
ls -lh "$OUT"
