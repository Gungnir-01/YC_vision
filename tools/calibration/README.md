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

采图时相机直连上位机（NUC 原生 Ubuntu），`camera_snapshot_test` 直接通过本机 MVS SDK 取图。

> **相机倒置安装（`camera.rotate_180: true`）**：`camera_snapshot_test` 保存的是旋转后的
> 正立画面，标定结果可直接写入 `transform`，不要加 `--input-inverted`。若标定图是 MVS
> 客户端等直接保存的原始倒置画面（未旋转），运行 `calibrate_camera.py` 时加
> `--input-inverted`，脚本会把输出换算成正立画面口径（主点镜像、`p1/p2` 取反）。
> 详见 [docs/相机内参标定.md](../../docs/相机内参标定.md) 和 README「相机倒置安装」。

## 无显示器（SSH / VS Code 远程）浏览器采图

没有 `DISPLAY`、又需要边看边保存时，用 `calibration_ui.py` 配合 `camera_snapshot_test --control-dir`：

```bash
# 终端 A：相机采集（控制文件在 --control-dir，预览帧率 10 fps）
./build/camera_snapshot_test configs/sentry_test.yaml data/calibration/images newcam \
  --control-dir data/calibration/ctl --preview-fps 10 --max 40
# 终端 B：网页服务（VS Code Ports 转发 8766；若 8765 空闲也可用 8765）
python3 tools/calibration/calibration_ui.py \
  --control-dir data/calibration/ctl --images-dir data/calibration/images --port 8766
```

打开 `http://127.0.0.1:8766/`：实时画面 + 保存（空格/S）+ 撤销（U）+ 结束（Q）+ 上一张缩略图。
保存的是全分辨率无损 PNG（`camera.rotate_180` 已应用），页面不裁切、不压缩保存结果。
`--max` 到了会自动结束采集；也可以随时按 Q 提前结束。

### 拍 YOLO 数据集（同一窗口的 dataset 模式）

同一套页面/协议也用于装甲板数据集采集；加 `--mode dataset` 会把标题/提示换成数据集
拍摄清单并隐藏 ChArUco 参考图，保存/撤销/预览逻辑完全相同。推荐直接用一键脚本：

```bash
./scripts/capture_dataset.sh --name 20261230_lab --max 800 --port 8766
```

它默认使用 `configs/sentry_dataset_capture.yaml`（当前室内 40 fps/16 ms/12 dB）并创建
`data/dataset/<name>/{images,labels,config_used.yaml,SESSION.txt,logs}`；详细曝光/拍摄/
标注注意事项见 [装甲板数据集采集指南](../../docs/装甲板数据集采集指南.md)。

## 脚本

- `make_charuco_board.py`：按纸张、格数、格边长生成 600 dpi PNG + PDF；默认 9×7、27 mm、A4。
  默认用奇数行，避免 OpenCV 4.5 与 4.6+ 的偶数行 ChArUco 图案不兼容。
- `calibrate_camera.py`：支持 ChArUco（推荐）和棋盘格；输出 RMS、单张误差、板面倾角、
  YAML 数组与调试叠加图。K/D 对板子的整体打印缩放不敏感；`--square-size-mm` 只影响
  板位姿平移的单位。`--input-inverted` 用于倒置相机原始图，把输出 K/D 换算为正立画面口径。
- `calibration_ui.py`：无显示器时的浏览器采图界面（MJPEG 预览 + 保存/撤销/结束 + 最近一张
  缩略图），配合 `camera_snapshot_test --control-dir` 使用；只依赖 Python 标准库。
