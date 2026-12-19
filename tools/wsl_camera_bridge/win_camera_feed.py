# -*- coding: utf-8 -*-
"""Windows 侧 MVS 取图 -> WSL 帧服务（MV-CS016-10UC，USB3 Vision）。

为什么需要它：
  WSL2 只能通过 usbipd-win 转发 USB 设备；但 Hikrobot USB3 Vision 相机经
  usbipd 转发后，U3V 命令通道（首个 24 字节 bulk OUT）会超时，MV_CC_OpenDevice
  返回 0x80000301。Windows 原生 MVS 正常时，可用本脚本在 Windows 取图，把原始
  Bayer 帧通过 TCP 发给 WSL 中的 io::WinBridgeCamera。

方向：
  Windows 本脚本主动连接 WSL 中监听的 YC_vision 程序（127.0.0.1:5720，
  由 WSL2 localhost forwarding 转发到 WSL），因此不需要配置 Windows 入站防火墙。

协议（每帧 36 字节小端头 + 原始像素负载）：
  "YCCM" | version(u32) | frame_id(u32) | width(u32) | height(u32)
  | pixel_type(u32) | payload_len(u32) | timestamp_ns(u64)

用法（Windows Python 3.12，需已安装 MVS）：
  python tools\\wsl_camera_bridge\\win_camera_feed.py --frames 0
  # 然后在 WSL 中启动：
  #   ./build/infantry_main configs/infantry_winbridge.yaml
  #   ./build/camera_record_test configs/infantry_winbridge.yaml data/cap.avi 300 120

启动顺序建议：先运行本脚本（打开相机并在 127.0.0.1:5720 等待 WSL 程序监听），
再启动 WSL 里的 YC_vision 程序。Ctrl-C 结束取图并释放相机。
"""
import argparse
import ctypes
import os
import socket
import struct
import sys
import time

HEADER = struct.Struct("<4sIIIIIIQ")
MAGIC = b"YCCM"
VERSION = 1
DEFAULT_MVS_ROOT = r"E:\MVS_Win_STD_5.1.1_261015\MVS"


def hex32(num):
    return "0x%08X" % (num & 0xFFFFFFFF)


def decode_c_char_array(arr):
    raw = memoryview(arr).tobytes().split(b"\x00", 1)[0]
    for enc in ("utf-8", "gbk", "latin-1"):
        try:
            return raw.decode(enc)
        except UnicodeDecodeError:
            continue
    return raw.decode("latin-1", errors="replace")


def connect_with_retry(host, port, timeout_s):
    deadline = time.monotonic() + timeout_s
    last_err = None
    next_log = 0.0
    while True:
        try:
            sock = socket.create_connection((host, port), timeout=1.0)
            return sock
        except OSError as exc:
            last_err = exc
            now = time.monotonic()
            if now >= deadline:
                raise RuntimeError(
                    f"无法连接 WSL 监听端口 {host}:{port}（{last_err}）；"
                    "请先在 WSL 启动 YC_vision 的 winbridge 相机程序"
                )
            if now >= next_log:
                print(f"waiting for WSL listener {host}:{port} ...", flush=True)
                next_log = now + 2.0
            time.sleep(0.2)


def main():
    ap = argparse.ArgumentParser(description="Hikrobot MVS -> WSL raw Bayer frame feed")
    ap.add_argument("--host", default="127.0.0.1", help="WSL 监听地址（Windows 侧用 127.0.0.1）")
    ap.add_argument("--port", type=int, default=5720, help="与 camera.winbridge.port 一致")
    ap.add_argument("--frames", type=int, default=0, help="发送帧数；0 表示持续到 Ctrl-C")
    ap.add_argument("--serial", default="DB0159599", help="相机序列号；空表示按 device_index=0")
    ap.add_argument("--device-index", type=int, default=0)
    ap.add_argument("--fps", type=float, default=120.0)
    ap.add_argument("--exposure-us", type=float, default=2000.0)
    ap.add_argument("--gain", type=float, default=0.0)
    ap.add_argument("--width", type=int, default=1440)
    ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--connect-timeout", type=float, default=30.0)
    ap.add_argument("--mvs-root", default=os.environ.get("MVS_WIN_ROOT", DEFAULT_MVS_ROOT))
    args = ap.parse_args()

    mvs_root = os.path.abspath(args.mvs_root)
    mvs_import = os.path.join(mvs_root, "Development", "Samples", "Python", "MvImport")
    if not os.path.isfile(os.path.join(mvs_import, "MvCameraControl_class.py")):
        print(f"ERROR: 找不到 MVS Python Wrapper: {mvs_import}", flush=True)
        print("请用 --mvs-root 指定 Windows MVS 安装目录（含 Development\\Samples\\Python）", flush=True)
        return 2
    sys.path.insert(0, mvs_import)

    program_files_x86 = os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)")
    runtime = os.path.join(program_files_x86, "Common Files", "MVS", "Runtime", "Win64_x64")
    if os.path.isdir(runtime):
        os.add_dll_directory(runtime)
        os.environ.setdefault("MVCAM_COMMON_RUNENV", runtime)

    try:
        from MvCameraControl_class import (
            MvCamera,
            MV_CC_DEVICE_INFO,
            MV_CC_DEVICE_INFO_LIST,
            MV_FRAME_OUT,
            MV_USB_DEVICE,
        )
        from ctypes import POINTER, byref, cast, memset, sizeof
    except Exception as exc:
        print(f"ERROR: 加载 MVS Python Wrapper 失败: {exc!r}", flush=True)
        return 2

    cam = MvCamera()
    opened = grabbing = False
    sock = None
    report = {"ok": False}
    try:
        if not MvCamera.MV_CC_Initialize() == 0:
            raise RuntimeError("MV_CC_Initialize 失败")

        sdk = MvCamera.MV_CC_GetSDKVersion()
        print(
            "MVS SDK %d.%d.%d.%d"
            % ((sdk >> 24) & 0xFF, (sdk >> 16) & 0xFF, (sdk >> 8) & 0xFF, sdk & 0xFF),
            flush=True,
        )

        device_list = MV_CC_DEVICE_INFO_LIST()
        ret = MvCamera.MV_CC_EnumDevices(MV_USB_DEVICE, device_list)
        if ret != 0 or device_list.nDeviceNum == 0:
            raise RuntimeError(
                f"未枚举到 USB3 相机（ret={hex32(ret)}, n={device_list.nDeviceNum}）；"
                "检查相机是否插好、是否被 MVS 客户端/其他 SDK 占用"
            )

        selected = None
        for i in range(device_list.nDeviceNum):
            info = cast(device_list.pDeviceInfo[i], POINTER(MV_CC_DEVICE_INFO)).contents
            usb = info.SpecialInfo.stUsb3VInfo
            model = decode_c_char_array(usb.chModelName)
            serial = decode_c_char_array(usb.chSerialNumber)
            print(f"device[{i}] model={model!r} serial={serial!r}", flush=True)
            if selected is None and args.serial == "" and i == args.device_index:
                selected = info
            if args.serial and serial == args.serial:
                selected = info
        if selected is None:
            raise RuntimeError(f"未找到相机 serial={args.serial!r} device_index={args.device_index}")

        ret = cam.MV_CC_CreateHandle(selected)
        if ret != 0:
            raise RuntimeError(f"MV_CC_CreateHandle 失败 {hex32(ret)}")
        ret = cam.MV_CC_OpenDevice()
        if ret != 0:
            raise RuntimeError(
                f"MV_CC_OpenDevice 失败 {hex32(ret)}；"
                "检查相机是否被占用；若此前 attach 过 usbipd，请先物理重插相机"
            )
        opened = True
        print("camera opened", flush=True)

        def set_enum_str(key, value):
            r = cam.MV_CC_SetEnumValueByString(key, value)
            if r != 0:
                raise RuntimeError(f"set {key}={value} 失败 {hex32(r)}")

        def set_enum(key, value):
            r = cam.MV_CC_SetEnumValue(key, value)
            if r != 0:
                print(f"warn: set {key}={value} -> {hex32(r)}", flush=True)

        def set_int(key, value):
            r = cam.MV_CC_SetIntValueEx(key, value)
            if r != 0:
                print(f"warn: set {key}={value} -> {hex32(r)}", flush=True)

        def set_float(key, value):
            r = cam.MV_CC_SetFloatValue(key, value)
            if r != 0:
                print(f"warn: set {key}={value} -> {hex32(r)}", flush=True)

        def set_bool(key, value):
            r = cam.MV_CC_SetBoolValue(key, value)
            if r != 0:
                print(f"warn: set {key}={value} -> {hex32(r)}", flush=True)

        set_enum_str("TriggerMode", "Off")
        set_enum_str("AcquisitionMode", "Continuous")
        set_enum_str("PixelFormat", "BayerRG8")
        set_int("OffsetX", 0)
        set_int("OffsetY", 0)
        set_int("Width", args.width)
        set_int("Height", args.height)
        set_enum("ExposureAuto", 0)
        set_float("ExposureTime", args.exposure_us)
        set_enum("GainAuto", 0)
        set_float("Gain", args.gain)
        set_enum("BalanceWhiteAuto", 0)
        set_bool("ReverseX", False)
        set_bool("ReverseY", False)
        set_bool("AcquisitionFrameRateEnable", True)
        set_float("AcquisitionFrameRate", args.fps)

        print(
            f"waiting for WSL app to listen on {args.host}:{args.port} (timeout {args.connect_timeout:.0f}s) ...",
            flush=True,
        )
        sock = connect_with_retry(args.host, args.port, args.connect_timeout)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8 * 1024 * 1024)
        except OSError:
            pass
        print(f"connected to WSL {args.host}:{args.port}", flush=True)
        print(
            f"streaming {args.width}x{args.height} BayerRG8 @ {args.fps:.0f} fps "
            f"(exposure={args.exposure_us:.0f} us, gain={args.gain:.1f} dB)",
            flush=True,
        )

        ret = cam.MV_CC_StartGrabbing()
        if ret != 0:
            raise RuntimeError(f"MV_CC_StartGrabbing 失败 {hex32(ret)}")
        grabbing = True

        frame = MV_FRAME_OUT()
        memset(byref(frame), 0, sizeof(frame))
        target = args.frames if args.frames > 0 else 10**9
        frame_times = []
        bytes_sent = 0
        t_loop = time.perf_counter()
        for seq in range(target):
            ret = cam.MV_CC_GetImageBuffer(frame, 1000)
            if ret != 0:
                print(f"GetImageBuffer frame {seq} 失败 {hex32(ret)}", flush=True)
                break
            info = frame.stFrameInfo
            n = int(info.nFrameLen)
            ts = time.perf_counter_ns()
            width = int(info.nWidth)
            height = int(info.nHeight)
            pixel_type = int(info.enPixelType)
            hdr = HEADER.pack(MAGIC, VERSION, seq, width, height, pixel_type, n, ts)
            # 零拷贝：直接引用 MVS 图像缓存发给内核，发完再释放缓存。
            addr = ctypes.cast(frame.pBufAddr, ctypes.c_void_p).value
            payload_view = memoryview((ctypes.c_ubyte * n).from_address(addr))
            sock.sendall(hdr)
            sock.sendall(payload_view)
            del payload_view
            cam.MV_CC_FreeImageBuffer(frame)
            bytes_sent += n
            frame_times.append(time.perf_counter())
            if (seq + 1) % 60 == 0:
                print(f"sent {seq + 1} frames", flush=True)

        elapsed = time.perf_counter() - t_loop
        if len(frame_times) >= 2:
            fps_actual = (len(frame_times) - 1) / (frame_times[-1] - frame_times[0])
        else:
            fps_actual = 0.0
        report.update(
            ok=len(frame_times) > 0,
            frames=len(frame_times),
            elapsed_s=round(elapsed, 3),
            send_fps=round(fps_actual, 2),
            mb_s=round(bytes_sent / elapsed / 1e6, 2) if elapsed > 0 else 0,
        )
        print(
            f"done: {len(frame_times)} frames, {elapsed:.3f}s, "
            f"send_fps={fps_actual:.2f}, {report['mb_s']} MB/s",
            flush=True,
        )
    except KeyboardInterrupt:
        print("interrupted by user", flush=True)
        report["interrupted"] = True
    except Exception as exc:
        report["error"] = repr(exc)
        print(f"ERROR: {exc!r}", flush=True)
    finally:
        try:
            if grabbing:
                cam.MV_CC_StopGrabbing()
            if opened:
                cam.MV_CC_CloseDevice()
            cam.MV_CC_DestroyHandle()
        finally:
            try:
                MvCamera.MV_CC_Finalize()
            except Exception:
                pass
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
    return 0 if report.get("ok") or report.get("interrupted") else 1


if __name__ == "__main__":
    raise SystemExit(main())
