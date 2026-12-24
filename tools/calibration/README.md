# 相机内参标定工具

完整流程、靶标选择说明和验收方法见 [docs/相机内参标定.md](../../docs/相机内参标定.md)。

依赖：Python 3 + `numpy`、`opencv-python`（Ubuntu：`python3-numpy`、`python3-opencv`）、
`Pillow`（Ubuntu：`python3-pil`，仅生成可打印标定板需要）。

## 最快路径

```bash
# 1. 生成 A4 ChArUco（打印时选“实际大小 / 100%”，打印后量格子实际边长）
python3 tools/calibration/make_charuco_board.py --out data/calibration/charuco_a4

# 2. 固定对焦/光圈后采图：交互模式 s=保存，u=撤销，q=退出
export LD_LIBRARY_PATH=/opt/MVS/lib/64:$LD_LIBRARY_PATH
./build/camera_snapshot_test configs/sentry_hik.yaml data/calibration/images board

# 3. 标定；--square-size-mm 不影响 K/D（只影响板位姿平移单位）
python3 tools/calibration/calibrate_camera.py \
  --images data/calibration/images --pattern charuco \
  --squares-x 9 --squares-y 7 --square-size-mm 27.0 \
  --marker-ratio 0.8 --dictionary DICT_5X5_50 \
  --debug-dir data/calibration/debug \
  --out data/calibration/calibration.yaml
```

生成的 `calibration.yaml` 末尾有可直接复制到 `configs/*.yaml` 的 `transform` 两行。
标定板、拍摄姿态、对焦约束与 2/3/5 m 复测步骤都以完整文档为准。

WSL 本地窗口不可见时，可用浏览器实时预览采图：

```bash
python3 tools/calibration/live_capture.py --out data/calibration/images
# 然后在 Windows 启动 tools/wsl_camera_bridge/win_camera_feed.py --port 5720
# 浏览器打开 http://127.0.0.1:8765/ （先关闭 MVS 客户端）
```

## 脚本

- `make_charuco_board.py`：按纸张、格数、格边长生成 600 dpi PNG + PDF；默认 9×7、27 mm、A4。
  默认用奇数行，避免 OpenCV 4.5 与 4.6+ 的偶数行 ChArUco 图案不兼容。
- `calibrate_camera.py`：支持 ChArUco（推荐）和棋盘格；输出 RMS、单张误差、板面倾角、
  YAML 数组与调试叠加图。K/D 对板子的整体打印缩放不敏感；`--square-size-mm` 只影响
  板位姿平移的单位。
- `live_capture.py`：通过 WinBridge 提供浏览器实时预览与采图，适合 WSL 本地窗口不可见时。
