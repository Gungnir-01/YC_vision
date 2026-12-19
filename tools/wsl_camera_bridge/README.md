# WSL 相机桥接工具

当 WSL2 通过 `usbipd-win` 转发 USB3 Vision 相机、MVS 在 `MV_CC_OpenDevice` 报 `0x80000301` 时，改用本工具：

```text
Windows MVS SDK（相机） → win_camera_feed.py → TCP 127.0.0.1:5720 → WSL io::WinBridgeCamera
```

完整测试记录、原因分析、恢复方法见 [docs/WSL相机桥接.md](../../docs/WSL相机桥接.md)。

## 快速使用

环境：Windows 已安装 MVS（默认路径 `E:\MVS_Win_STD_5.1.1_261015\MVS`，可用 `--mvs-root` 或环境变量 `MVS_WIN_ROOT` 改）；关闭 Windows MVS 客户端；Windows Python 3.12（MVS 自带 `MvImport`）。

1. **先启动 Windows 端**（会打开相机并在 `127.0.0.1:5720` 等 WSL 程序监听；WSL 程序先启动也可以，脚本默认重试 30 s）：

```powershell
python tools\wsl_camera_bridge\win_camera_feed.py
# 发 300 帧后自动退出：
python tools\wsl_camera_bridge\win_camera_feed.py --frames 300 --fps 120 --exposure-us 2000 --gain 0
```

2. **再启动 WSL 端**（`winbridge` 后端监听 `0.0.0.0:5720`）：

```bash
./build/infantry_main configs/infantry_winbridge.yaml
./build/sentry_main   configs/sentry_winbridge.yaml
./build/camera_record_test configs/infantry_winbridge.yaml data/winbridge_cap.avi 300 120
```

`--frames` 为 0 时持续发送，`Ctrl-C` 结束并释放相机。需要更多参数：

```text
--host            默认 127.0.0.1（Windows 侧连接 WSL localhost 转发）
--port            默认 5720，需与 camera.winbridge.port 一致
--serial          默认 DB0159599；空字符串表示用 --device-index
--fps             默认 120
--exposure-us     默认 2000
--gain            默认 0.0 dB
--width/--height  默认 1440/1080
--connect-timeout 默认 30 s
--mvs-root        Windows MVS 根目录
```

> 曝光/增益/帧率在 Windows 脚本里设置；YAML 的 `camera.winbridge` 只负责接收端口、尺寸和像素格式。

## 协议

每帧 = 36 字节小端头 + 原始像素：

| 偏移 | 类型 | 字段 |
|---|---|---|
| 0 | 4s | `"YCCM"` |
| 4 | u32 | version = 1 |
| 8 | u32 | frame_id |
| 12 | u32 | width |
| 16 | u32 | height |
| 20 | u32 | pixel_type（MVS 枚举值，如 BayerRG8 = `0x01080009`） |
| 24 | u32 | payload_len |
| 28 | u64 | Windows `perf_counter_ns` 时间戳（预留/调试） |
| 36 | bytes | 原始帧数据 |

## 注意

- 只支持 8-bit Bayer（`BayerRG8/GR8/GB8/BG8`）；当前项目默认 `BayerRG8`。
- 单客户端；WSL 程序退出后 Windows 端会结束，需重新启动脚本。
- 若 Windows 端报 `MV_CC_OpenDevice 0x80000301`，检查相机是否被 MVS 客户端/其他进程占用；若刚做过 `usbipd attach/detach`，先物理重插相机。
- 这是 WSL 联调/录数据方案，不替代 NUC 原生 Ubuntu 的最终实时性与精度验收。
