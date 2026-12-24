#!/usr/bin/env python3
"""Browser-driven calibration capture helper for the WSL WinBridge camera.

The normal camera_snapshot_test tool needs a local WSL/X11 window. This helper
serves a small web page instead:

  Windows MVS feed (tools/wsl_camera_bridge/win_camera_feed.py)
      -> raw YCCM frames via TCP :5720
      -> this process
      -> HTTP live preview + capture buttons on http://127.0.0.1:8765/

Start this process first, then start win_camera_feed.py on Windows. The page
shows the live image, lets the operator capture stills with the board in view,
and prevents the "board is out of frame for half the run" failure mode.

Only for calibration acquisition in the WSL bridge setup; final robot runtime
still uses the normal Hikrobot / WinBridge camera configurations.
"""

from __future__ import annotations

import argparse
import json
import socket
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

import cv2
import numpy as np

HEADER = struct.Struct("<4sIIIIIIQ")
MAGIC = b"YCCM"
VERSION = 1

# OpenCV's Bayer naming is swapped relative to MVS (see io/winbridge_camera.cpp).
BAYER_CODES = {
    0x01080009: cv2.COLOR_BayerBG2BGR,  # MVS BayerRG8
    0x01080008: cv2.COLOR_BayerGB2BGR,  # MVS BayerGR8
    0x0108000A: cv2.COLOR_BayerGR2BGR,  # MVS BayerGB8
    0x0108000B: cv2.COLOR_BayerRG2BGR,  # MVS BayerBG8
}


def recv_exact(sock: socket.socket, size: int) -> bytes:
    data = bytearray()
    while len(data) < size:
        chunk = sock.recv(size - len(data))
        if not chunk:
            raise ConnectionError("peer closed connection")
        data.extend(chunk)
    return bytes(data)


class CaptureState:
    def __init__(self, out_dir: Path):
        self.out_dir = out_dir
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.lock = threading.Lock()
        self.cond = threading.Condition(self.lock)
        self.latest_bgr: np.ndarray | None = None
        self.frame_seq = 0
        self.last_frame_time = 0.0
        self.camera_connected = False
        self.saved_files: list[Path] = []
        self.next_index = self._find_next_index()
        self.frame_width = 0
        self.frame_height = 0
        self.last_capture_time = 0.0

    def _find_next_index(self) -> int:
        highest = 0
        for path in self.out_dir.glob("board_*.png"):
            try:
                highest = max(highest, int(path.stem.split("_")[-1]))
            except ValueError:
                continue
        return highest + 1

    def set_connected(self, connected: bool) -> None:
        with self.lock:
            self.camera_connected = connected

    def set_frame(self, image: np.ndarray) -> None:
        with self.cond:
            self.latest_bgr = image
            self.frame_seq += 1
            self.frame_width = image.shape[1]
            self.frame_height = image.shape[0]
            self.last_frame_time = time.monotonic()
            self.cond.notify_all()

    def wait_for_frame_after(self, seq: int, timeout: float = 2.0):
        deadline = time.monotonic() + timeout
        with self.cond:
            while self.frame_seq == seq:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None, self.frame_seq
                self.cond.wait(timeout=min(0.2, remaining))
            return self.latest_bgr, self.frame_seq

    def status(self) -> dict:
        with self.lock:
            age = time.monotonic() - self.last_frame_time if self.last_frame_time else None
            return {
                "camera": bool(age is not None and age < 2.0),
                "age_ms": None if age is None else round(age * 1000),
                "frame_seq": self.frame_seq,
                "saved": len(self.saved_files),
                "width": self.frame_width,
                "height": self.frame_height,
                "out_dir": str(self.out_dir),
            }

    def capture(self) -> tuple[str | None, str | None]:
        with self.cond:
            if self.latest_bgr is None or not self.camera_connected:
                return None, "相机还没有图像；先确认 Windows 侧 MVS feed 已连接。"
            image = self.latest_bgr.copy()
        with self.lock:
            while True:
                path = self.out_dir / f"board_{self.next_index:04d}.png"
                if path.exists():
                    self.next_index += 1
                    continue
                self.next_index += 1
                break
            try:
                ok = cv2.imwrite(str(path), image)
            except cv2.error as exc:
                return None, f"保存失败：{exc}"
            if not ok:
                return None, f"保存失败：{path}"
            self.saved_files.append(path)
            self.last_capture_time = time.monotonic()
            return path.name, None

    def undo(self) -> tuple[str | None, str | None]:
        with self.lock:
            if not self.saved_files:
                return None, "还没有保存过图片。"
            path = self.saved_files.pop()
            try:
                path.unlink()
            except FileNotFoundError:
                pass
            except OSError as exc:
                return None, f"删除失败：{exc}"
            return path.name, None


def bridge_accept_loop(port: int, state: CaptureState) -> None:
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("0.0.0.0", port))
    server.listen(1)
    print(f"[bridge] listening on 0.0.0.0:{port} for Windows MVS feed", flush=True)
    while True:
        conn, addr = server.accept()
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        state.set_connected(True)
        print(f"[bridge] camera feed connected from {addr[0]}:{addr[1]}", flush=True)
        try:
            while True:
                header = recv_exact(conn, HEADER.size)
                magic, version, frame_id, width, height, pixel_type, payload_len, ts = (
                    HEADER.unpack(header)
                )
                if magic != MAGIC or version != VERSION:
                    raise ConnectionError(
                        f"bad header magic={magic!r} version={version}"
                    )
                payload = recv_exact(conn, payload_len)
                code = BAYER_CODES.get(pixel_type)
                if code is None:
                    continue
                if width * height != len(payload):
                    continue
                raw = np.frombuffer(payload, dtype=np.uint8).reshape(height, width)
                bgr = cv2.cvtColor(raw, code)
                state.set_frame(bgr)
        except (ConnectionError, OSError) as exc:
            print(f"[bridge] feed disconnected: {exc}", flush=True)
        finally:
            state.set_connected(False)
            try:
                conn.close()
            except OSError:
                pass


class Handler(BaseHTTPRequestHandler):
    state: CaptureState = None  # type: ignore[assignment]

    def log_message(self, fmt: str, *args) -> None:
        # Keep the background job output quiet; print only important events in
        # the bridge and capture endpoints.
        return

    def _json(self, code: int, payload: dict) -> None:
        data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(data)

    def _html(self) -> None:
        data = PAGE_HTML.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        if path == "/":
            self._html()
        elif path == "/status":
            self._json(200, self.state.status())
        elif path == "/stream.mjpg":
            self._stream()
        elif path == "/favicon.ico":
            self.send_response(204)
            self.end_headers()
        else:
            self._json(404, {"error": "not found"})

    def do_HEAD(self) -> None:  # noqa: N802
        self.do_GET()

    def _stream(self) -> None:
        self.send_response(200)
        self.send_header(
            "Content-Type", "multipart/x-mixed-replace; boundary=frame"
        )
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
        self.end_headers()
        seq = -1
        try:
            while True:
                frame, seq = self.state.wait_for_frame_after(seq)
                if frame is None:
                    continue
                preview = cv2.resize(frame, (960, 720), interpolation=cv2.INTER_AREA)
                ok, jpg = cv2.imencode(
                    ".jpg", preview, [cv2.IMWRITE_JPEG_QUALITY, 80]
                )
                if not ok:
                    continue
                payload = jpg.tobytes()
                part = (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    + f"Content-Length: {len(payload)}\r\n\r\n".encode("ascii")
                    + payload
                    + b"\r\n"
                )
                self.wfile.write(part)
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            return

    def do_POST(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        length = int(self.headers.get("Content-Length") or "0")
        if length:
            self.rfile.read(length)
        if path == "/capture":
            name, error = self.state.capture()
            if error is not None:
                self._json(503, {"error": error, **self.state.status()})
                return
            print(f"[capture] saved {name} (total {len(self.state.saved_files)})", flush=True)
            self._json(200, {"file": name, **self.state.status()})
        elif path == "/undo":
            name, error = self.state.undo()
            if error is not None:
                self._json(409, {"error": error, **self.state.status()})
                return
            print(f"[capture] undid {name} (total {len(self.state.saved_files)})", flush=True)
            self._json(200, {"file": name, **self.state.status()})
        else:
            self._json(404, {"error": "not found"})


PAGE_HTML = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>YC_vision 标定采图</title>
<style>
  :root { color-scheme: dark; }
  body { margin: 0; background: #0f1115; color: #e8eaed;
         font-family: system-ui, "Microsoft YaHei", sans-serif; }
  .wrap { display: grid; grid-template-columns: minmax(320px, 1.45fr) minmax(300px, 1fr);
          gap: 20px; max-width: 1500px; margin: 0 auto; padding: 20px; }
  .card { background: #181c23; border: 1px solid #2a303b; border-radius: 12px; padding: 18px; }
  h1 { margin: 0 0 10px; font-size: 23px; }
  #live { display: block; width: 100%; height: auto; background: #000;
          border-radius: 8px; border: 1px solid #303744; }
  #banner { font-weight: 700; font-size: 19px; margin: 8px 0 14px; }
  .ok { color: #7ee787; } .bad { color: #ff7b72; } .warn { color: #ffd166; }
  #count { font-size: 42px; font-weight: 800; margin: 10px 0; }
  #count small { font-size: 18px; font-weight: 500; color: #9aa4b2; }
  #countdown { font-size: 22px; min-height: 30px; margin: 8px 0 14px; color: #79c0ff; }
  button { font-size: 15px; padding: 9px 13px; margin: 4px 6px 4px 0;
           border-radius: 8px; border: 1px solid #3a4350; background: #222a35;
           color: #e8eaed; cursor: pointer; }
  button:hover:not(:disabled) { background: #2d3847; }
  button:disabled { opacity: .45; cursor: not-allowed; }
  button.primary { background: #1f6feb; border-color: #388bfd; }
  button.primary:hover:not(:disabled) { background: #388bfd; }
  button.danger { background: #5d1f1f; border-color: #8b2b2b; }
  input[type=number] { width: 72px; padding: 6px; font-size: 15px;
                      background: #0f1115; color: #e8eaed; border: 1px solid #3a4350;
                      border-radius: 6px; }
  .hint { color: #9aa4b2; line-height: 1.55; font-size: 14px; }
  .hint li { margin: 4px 0; }
  .statusline { color: #9aa4b2; font-size: 13px; margin-top: 8px; }
  @media (max-width: 900px) { .wrap { grid-template-columns: 1fr; } }
</style>
</head>
<body>
<div class="wrap">
  <div class="card">
    <h1>标定采图实时预览</h1>
    <img id="live" src="/stream.mjpg" alt="实时画面">
    <div class="statusline" id="camstatus">正在连接相机...</div>
  </div>
  <div class="card">
    <div id="banner" class="warn">等待相机图像...</div>
    <div id="count">0 <small>/ 目标 <span id="targetshow">36</span> 张</small></div>
    <div id="countdown">自动拍：未开始</div>
    <div>
      <button class="primary" id="btnAuto">开始自动拍</button>
      <button class="danger" id="btnStop" disabled>停止自动拍</button>
      <button id="btnManual">手动拍一张 (S)</button>
      <button id="btnUndo">撤销上一张 (U)</button>
    </div>
    <div style="margin-top:10px">
      本轮目标张数：
      <input id="target" type="number" min="1" max="100" value="36">
      <span class="hint">（到目标张数自动停止）</span>
    </div>
    <p class="hint" id="feedback" style="min-height:1.5em"></p>
    <div class="hint">
      <b>操作：</b>
      <ul>
        <li>相机、光圈、对焦保持不动；只移动标定板。</li>
        <li>点击“开始自动拍”后每 4 秒拍一张；倒计时结束前把板子停稳。</li>
        <li>也可以关掉自动拍，自己摆好后点“手动拍一张”。</li>
        <li>每个姿势至少停 1 秒再拍；听到“已保存”提示后再换下一个姿势。</li>
      </ul>
      <b>必须覆盖：</b>
      <ul>
        <li>画面左上、右上、左下、右下四个区域，以及上/中/下。</li>
        <li>左右偏航、上下俯仰各约 20°~40°；再加绕光轴旋转。</li>
        <li>板子不要只在画面底部；板子可以部分出画，但要能看到多个 marker。</li>
        <li>距离保持在清晰范围内，小幅前后移动即可；不要贴到镜头前。</li>
      </ul>
    </div>
  </div>
</div>
<script>
const $ = (id) => document.getElementById(id);
let saved = 0;
let capturing = false;
let autoRunning = false;
let autoToken = 0;
let deadline = 0;
let audioCtx = null;
let target = 36;

function initAudio() {
  if (!audioCtx) {
    const Ctx = window.AudioContext || window.webkitAudioContext;
    if (Ctx) audioCtx = new Ctx();
  }
  if (audioCtx && audioCtx.state === 'suspended') audioCtx.resume();
}

function beep(freq, dur, gainValue) {
  if (!audioCtx) return;
  const osc = audioCtx.createOscillator();
  const gain = audioCtx.createGain();
  osc.type = 'sine';
  osc.frequency.value = freq;
  gain.gain.value = gainValue;
  osc.connect(gain);
  gain.connect(audioCtx.destination);
  const now = audioCtx.currentTime;
  gain.gain.setValueAtTime(0.0001, now);
  gain.gain.exponentialRampToValueAtTime(gainValue, now + 0.01);
  gain.gain.exponentialRampToValueAtTime(0.0001, now + dur);
  osc.start(now);
  osc.stop(now + dur + 0.03);
}

function setBanner(text, cls) {
  const b = $('banner');
  b.textContent = text;
  b.className = cls;
}

function updateCounts() {
  $('count').innerHTML = saved + ' <small>/ 目标 <span id="targetshow">' + target + '</span> 张</small>';
}

function feedback(text) { $('feedback').textContent = text || ''; }

async function refreshStatus() {
  try {
    const r = await fetch('/status', {cache: 'no-store'});
    const s = await r.json();
    $('camstatus').textContent = s.camera
      ? ('相机已连接：' + s.width + '×' + s.height + '，帧序列 ' + s.frame_seq + '，已保存 ' + s.saved + ' 张')
      : '相机未连接或没有新帧';
    if (!autoRunning && !capturing && typeof s.saved === 'number' && s.saved !== saved) {
      saved = s.saved;
      updateCounts();
    }
    if (s.camera) {
      if (!autoRunning) setBanner('相机在线，可以开始采图', 'ok');
    } else {
      if (!autoRunning) setBanner('等待相机图像...', 'warn');
    }
  } catch (e) {
    $('camstatus').textContent = '无法连接采图服务';
  }
}

async function captureOne() {
  if (capturing) return false;
  capturing = true;
  try {
    const r = await fetch('/capture', {method: 'POST'});
    const s = await r.json();
    if (!r.ok) {
      feedback(s.error || '拍摄失败');
      setBanner(s.error || '拍摄失败', 'bad');
      beep(240, 0.25, 0.18);
      return false;
    }
    saved = s.saved;
    updateCounts();
    feedback('已保存 ' + s.file + '（第 ' + saved + ' 张）');
    setBanner('已保存第 ' + saved + ' 张', 'ok');
    beep(1000, 0.11, 0.12);
    return true;
  } catch (e) {
    feedback('请求采图服务失败');
    setBanner('请求采图服务失败', 'bad');
    beep(240, 0.25, 0.18);
    return false;
  } finally {
    capturing = false;
  }
}

function setAutoButtons(running) {
  $('btnAuto').disabled = running;
  $('btnStop').disabled = !running;
  $('target').disabled = running;
}

async function startAuto() {
  if (autoRunning) return;
  initAudio();
  target = Math.max(1, Math.min(100, parseInt($('target').value, 10) || 36));
  $('target').value = target;
  updateCounts();
  if (saved >= target) {
    feedback('已经达到目标张数；可以改大目标张数，或改用手动拍。');
    return;
  }
  autoRunning = true;
  const myToken = ++autoToken;
  setAutoButtons(true);
  while (autoRunning && myToken === autoToken && saved < target) {
    deadline = Date.now() + 4000;
    while (autoRunning && myToken === autoToken && Date.now() < deadline) {
      await new Promise((resolve) => setTimeout(resolve, 100));
    }
    if (!autoRunning || myToken !== autoToken) break;
    const ok = await captureOne();
    if (!ok) {
      autoRunning = false;
      break;
    }
  }
  if (myToken === autoToken) {
    autoRunning = false;
    setAutoButtons(false);
    if (saved >= target) {
      setBanner('已达到目标张数：' + saved + ' 张', 'ok');
      feedback('本轮达到目标张数。检查完成后关闭页面，并回来告诉我。');
      beep(700, 0.18, 0.15);
      setTimeout(() => beep(1000, 0.2, 0.15), 220);
    } else {
      setBanner('自动拍已停止', 'warn');
    }
  }
}

function stopAuto() {
  autoRunning = false;
  autoToken += 1;
  setAutoButtons(false);
  $('countdown').textContent = '自动拍：已停止';
  setBanner('自动拍已停止', 'warn');
}

async function undoOne() {
  if (autoRunning) { feedback('先停止自动拍再撤销。'); return; }
  const r = await fetch('/undo', {method: 'POST'});
  const s = await r.json();
  if (!r.ok) { feedback(s.error || '撤销失败'); return; }
  saved = s.saved;
  updateCounts();
  feedback('已撤销 ' + s.file + '，剩余 ' + saved + ' 张');
}

$('btnAuto').addEventListener('click', startAuto);
$('btnStop').addEventListener('click', stopAuto);
$('btnManual').addEventListener('click', async () => { initAudio(); await captureOne(); });
$('btnUndo').addEventListener('click', undoOne);
$('live').addEventListener('error', () => {
  setTimeout(() => { $('live').src = '/stream.mjpg?t=' + Date.now(); }, 1500);
});
document.addEventListener('keydown', (e) => {
  if (e.target instanceof HTMLInputElement) return;
  if (e.key === 's' || e.key === 'S' || e.key === ' ') {
    e.preventDefault();
    initAudio();
    if (!autoRunning) captureOne();
  } else if (e.key === 'u' || e.key === 'U') {
    undoOne();
  }
});

setInterval(() => {
  if (autoRunning) {
    const left = Math.max(0, deadline - Date.now()) / 1000;
    $('countdown').textContent = '下一张：' + left.toFixed(1) + ' 秒后';
  } else if (!capturing) {
    if ($('countdown').textContent.startsWith('下一张')) {
      $('countdown').textContent = '自动拍：未开始';
    }
  }
}, 100);

(async () => {
  try {
    const r = await fetch('/status', {cache: 'no-store'});
    const s = await r.json();
    saved = s.saved || 0;
    target = Math.max(1, Math.min(100, parseInt($('target').value, 10) || 36));
    updateCounts();
  } catch (e) {}
  refreshStatus();
  setInterval(refreshStatus, 700);
})();
</script>
</body>
</html>
"""


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="WinBridge 标定采图网页（实时预览 + 手动/自动保存 PNG）"
    )
    parser.add_argument(
        "--out", default="data/calibration/images_round2", help="PNG 输出目录"
    )
    parser.add_argument("--http-port", type=int, default=8765, help="网页端口")
    parser.add_argument("--http-host", default="0.0.0.0", help="网页监听地址")
    parser.add_argument(
        "--bridge-port",
        type=int,
        default=5720,
        help="接收 Windows 侧 win_camera_feed.py 的端口（与脚本 --port 一致）",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    out_dir = Path(args.out).resolve()
    state = CaptureState(out_dir)

    handler = type("BoundHandler", (Handler,), {"state": state})
    httpd = ThreadingHTTPServer((args.http_host, args.http_port), handler)
    httpd.daemon_threads = True

    bridge_thread = threading.Thread(
        target=bridge_accept_loop,
        args=(args.bridge_port, state),
        daemon=True,
    )
    bridge_thread.start()

    print(f"[http] open http://127.0.0.1:{args.http_port}/", flush=True)
    print(f"[capture] output: {out_dir}", flush=True)
    print(
        f"[capture] start Windows feed with --port {args.bridge_port} "
        f"--fps 5 --exposure-us 150000 --gain 0",
        flush=True,
    )
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
