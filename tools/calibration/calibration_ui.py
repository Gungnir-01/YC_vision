#!/usr/bin/env python3
"""Browser UI for camera capture (intrinsic calibration or YOLO dataset), no DISPLAY required.

Two modes:
  --mode calibration (default): ChArUco board capture, 25-40 poses.
  --mode dataset: armor-plate dataset capture; same save/undo/counter/live view,
                  but with dataset shooting checklist and no ChArUco reference.

Works together with:

    ./build/camera_snapshot_test <config.yaml> <images_dir> <prefix> \
        --control-dir /tmp/yc_calib_ctl
    python3 tools/calibration/calibration_ui.py \
        --control-dir /tmp/yc_calib_ctl --images-dir <images_dir> --port 8765
    python3 tools/calibration/calibration_ui.py --mode dataset \
        --control-dir <ctl> --images-dir <images> --port 8766

`camera_snapshot_test --control-dir DIR` writes:
    DIR/frame.jpg    latest preview (JPEG, no overlay; camera.rotate_180 applied)
    DIR/status.txt   saved/max/done/frame/last/message
    DIR/command      this script atomically writes save / undo / quit

The page shows the live image and buttons (keyboard: Space/S=save, U=undo, Q=quit).
Saved files are lossless PNG at full resolution, written by camera_snapshot_test.

Only Python standard library is required (same as mjpeg_server.py).
"""

from __future__ import annotations

import argparse
import json
import os
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

INDEX_HTML = """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>YC_vision 内参标定采图</title>
<style>
  :root { color-scheme: dark; }
  * { box-sizing: border-box; }
  html, body { margin: 0; height: 100%; background: #0b0b0b; color: #e8e8e8;
               font-family: system-ui, "Noto Sans SC", sans-serif; }
  header { display: flex; align-items: center; gap: 12px; padding: 10px 16px;
           background: #141414; border-bottom: 1px solid #2a2a2a; flex-wrap: wrap; }
  header h1 { font-size: 16px; font-weight: 600; margin: 0; }
  header .sub { font-size: 12px; color: #9a9a9a; }
  main { display: grid; grid-template-columns: minmax(0, 1fr) 320px; gap: 12px;
         padding: 12px; align-items: start; }
  @media (max-width: 1000px) { main { grid-template-columns: 1fr; } }
  .view { background: #000; border: 1px solid #2a2a2a; border-radius: 6px; overflow: hidden;
          display: flex; align-items: center; justify-content: center; min-height: 240px; }
  img#stream { width: 100%; height: auto; max-height: calc(100vh - 120px); object-fit: contain;
               display: block; }
  aside { display: flex; flex-direction: column; gap: 10px; }
  .card { background: #141414; border: 1px solid #2a2a2a; border-radius: 6px; padding: 12px; }
  .counter { font-size: 26px; font-weight: 700; letter-spacing: 0.5px; }
  .counter small { font-size: 13px; font-weight: 400; color: #9a9a9a; }
  .msg { min-height: 20px; font-size: 13px; color: #7cc4ff; margin-top: 4px; }
  .meta { font-size: 12px; color: #9a9a9a; margin-top: 6px; word-break: break-all; }
  .buttons { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
  button { appearance: none; border: 1px solid #3a3a3a; background: #222; color: #eee;
           padding: 12px 10px; border-radius: 6px; font-size: 14px; cursor: pointer; }
  button:hover { background: #2d2d2d; }
  button:active { transform: translateY(1px); }
  button.primary { background: #1f6f43; border-color: #2e9d61; grid-column: 1 / -1;
                   font-size: 17px; font-weight: 600; padding: 16px 10px; }
  button.primary:hover { background: #268a54; }
  button.danger { color: #ffb4b4; border-color: #5a2a2a; }
  button:disabled { opacity: 0.45; cursor: not-allowed; }
  .keys { margin-top: 8px; font-size: 12px; color: #8a8a8a; line-height: 1.7; }
  kbd { background: #2a2a2a; border: 1px solid #444; border-radius: 4px; padding: 1px 5px;
        font-size: 11px; color: #ddd; }
  .thumb { width: 100%; border-radius: 4px; border: 1px solid #2a2a2a; background: #000;
           display: block; }
  .tips { font-size: 12px; color: #a8a8a8; line-height: 1.75; margin: 0; padding-left: 18px; }
  .tips li { margin: 2px 0; }
  .board { display: flex; gap: 10px; align-items: center; margin-top: 8px; }
  .board img { width: 120px; border: 1px solid #333; border-radius: 4px; background: #fff; }
  a { color: #7cc4ff; }
  .done .view { opacity: 0.55; }
</style>
</head>
<body>
<header>
  <h1>YC_vision 内参标定采图</h1>
  <span class="sub">camera.rotate_180 已应用 · 保存无损 PNG · 原分辨率</span>
</header>
<main>
  <div class="view"><img id="stream" src="/stream" alt="live camera preview"></div>
  <aside>
    <div class="card">
      <div class="counter"><span id="saved">0</span> <small>/ <span id="max">-</span> 张</small></div>
      <div class="msg" id="message">连接中...</div>
      <div class="meta" id="meta"></div>
    </div>
    <div class="card">
      <div class="buttons">
        <button class="primary" id="btn-save">保存当前画面（空格 / S）</button>
        <button id="btn-undo">撤销上一张（U）</button>
        <button class="danger" id="btn-quit">结束采集（Q）</button>
      </div>
      <div class="keys">
        <kbd>空格</kbd>/<kbd>S</kbd> 保存 · <kbd>U</kbd> 撤销 · <kbd>Q</kbd> 结束采集<br>
        采图期间不要切换页面；保存后右侧会显示上一张缩略图。
      </div>
    </div>
    <div class="card" id="last-card" style="display:none">
      <div style="font-size:13px;color:#bbb;margin-bottom:6px">上一张保存结果（点图看原图）</div>
      <a id="last-link" href="/last.png" target="_blank">
        <img class="thumb" id="last-img" src="" alt="last saved frame">
      </a>
    </div>
    <div class="card">
      <div style="font-size:13px;color:#bbb;margin-bottom:6px">拍摄建议（25~40 张）</div>
      <ul class="tips">
        <li>先锁死对焦环/光圈，再开始采图；中途不要动。</li>
        <li>标定板清晰、完整；覆盖画面四角与远近。</li>
        <li>偏航/俯仰各 ±20~40°，并绕光轴旋转若干张。</li>
        <li>避免反光/过曝/运动模糊；板面亮度均匀。</li>
        <li>拍照后建议检查上一张缩略图是否清晰。</li>
      </ul>
      <div class="board" id="board-box" style="display:none">
        <a href="/board.png" target="_blank"><img src="/board.png" alt="charuco board"></a>
        <div style="font-size:12px;color:#9a9a9a">
          仓库自带 A4 ChArUco：9×7 格、名义 27 mm、DICT_5X5_50。<br>
          打印请选“实际大小/100%”，并量实际格子边长。
        </div>
      </div>
    </div>
  </aside>
</main>
<script>
const $ = (id) => document.getElementById(id);
let busy = false;
let done = false;

async function post(path) {
  if (busy || done) return;
  busy = true;
  try {
    const res = await fetch(path, { method: 'POST' });
    if (!res.ok) throw new Error('HTTP ' + res.status);
  } catch (err) {
    $('message').textContent = '操作失败：' + err.message;
  } finally {
    setTimeout(() => { busy = false; }, 120);
  }
}

$('btn-save').onclick = () => post('/save');
$('btn-undo').onclick = () => post('/undo');
$('btn-quit').onclick = () => {
  if (confirm('结束采集并关闭相机？已保存的 PNG 不会删除。')) post('/quit');
};

window.addEventListener('keydown', (e) => {
  if (e.repeat || e.ctrlKey || e.metaKey || e.altKey) return;
  const k = e.key.toLowerCase();
  if (k === ' ' || k === 's') { e.preventDefault(); post('/save'); }
  else if (k === 'u') { e.preventDefault(); post('/undo'); }
  else if (k === 'q') { e.preventDefault(); $('btn-quit').onclick(); }
});

async function refresh() {
  try {
    const res = await fetch('/status', { cache: 'no-store' });
    const s = await res.json();
    $('saved').textContent = s.saved;
    $('max').textContent = s.max;
    $('message').textContent = s.message || '';
    const bits = [];
    if (s.frame) bits.push('画面 ' + s.frame);
    if (s.last) bits.push('最近: ' + s.last);
    $('meta').textContent = bits.join(' · ');
    if (s.last_url) {
      $('last-card').style.display = '';
      $('last-link').href = s.last_url + '?t=' + Date.now();
      $('last-img').src = s.last_url + '?t=' + Date.now();
    }
    done = !!s.done;
    document.body.classList.toggle('done', done);
    for (const id of ['btn-save', 'btn-undo']) $(id).disabled = done;
    if (s.has_board) $('board-box').style.display = '';
  } catch (err) {
    $('message').textContent = '与采集进程的连接中断：' + err.message;
  }
}
setInterval(refresh, 400);
refresh();
</script>
</body>
</html>
"""

# Dataset-capture variant of the same page.  The underlying capture process and
# save/undo/quit protocol are identical; only the title, helper text and
# ChArUco reference differ.  Keeping one UI/server means the calibration window
# the team already uses can be reused for dataset capture without a second tool.
DATASET_TIPS = """        <li>先锁死对焦环/光圈/镜头，再开始拍摄；中途不要动。</li>
        <li>对准真实装甲板/机器人；自制的 128 mm 旋转靶只作辅助，不要替代正式板。</li>
        <li>覆盖 2~6 m、蓝/红、大/小板；左右/上下/倾斜/远近各拍一些。</li>
        <li>同一段拍静态 + 慢速 + 快速运动；保留部分反光/遮挡/截断样本。</li>
        <li>每个场次再拍一批无装甲/反光/背景作为负样本（空 label）。</li>
        <li>保持部署时的曝光/增益/照明/分辨率；画面太暗或过曝时先调灯，不要只改相机。</li>
        <li>保存的是全分辨率无损 PNG；请检查上一张缩略图，模糊或角度重复可撤销重拍。</li>"""

DATASET_HTML = (
    INDEX_HTML
    .replace("<title>YC_vision 内参标定采图</title>", "<title>YC_vision 装甲板数据集采集</title>")
    .replace("<h1>YC_vision 内参标定采图</h1>", "<h1>YC_vision 装甲板数据集采集</h1>")
    .replace(
        '<span class="sub">camera.rotate_180 已应用 · 保存无损 PNG · 原分辨率</span>',
        '<span class="sub">camera.rotate_180 已应用 · 保存无损 PNG · 原分辨率 · 曝光/照明需与部署一致</span>',
    )
    .replace("拍摄建议（25~40 张）", "拍摄清单（按场次/距离/颜色/大小分配）")
    .replace(
        """      <ul class="tips">
        <li>先锁死对焦环/光圈，再开始采图；中途不要动。</li>
        <li>标定板清晰、完整；覆盖画面四角与远近。</li>
        <li>偏航/俯仰各 ±20~40°，并绕光轴旋转若干张。</li>
        <li>避免反光/过曝/运动模糊；板面亮度均匀。</li>
        <li>拍照后建议检查上一张缩略图是否清晰。</li>
      </ul>""",
        f"""      <ul class="tips">
{DATASET_TIPS}
      </ul>""",
    )
)


def parse_status(path: Path) -> dict:
    status = {
        "saved": 0,
        "max": 0,
        "done": 0,
        "frame": "",
        "last": "",
        "message": "等待相机第一帧...",
    }
    try:
        text = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return status
    for line in text.splitlines():
        if "=" not in line:
            continue
        key, value = line.split("=", 1)
        key = key.strip()
        if key in ("saved", "max", "done"):
            try:
                status[key] = int(value.strip())
            except ValueError:
                pass
        elif key in ("frame", "last", "message"):
            status[key] = value.strip()
    return status


def write_command(control_dir: Path, command: str) -> None:
    control_dir.mkdir(parents=True, exist_ok=True)
    tmp = control_dir / "command.tmp"
    dst = control_dir / "command"
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(command + "\n")
    os.replace(tmp, dst)


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    index_html: str = INDEX_HTML
    mode: str = "calibration"
    control_dir: Path = Path("/tmp/yc_calib_ctl")
    images_dir: Path | None = None
    board_path: Path | None = None

    def log_message(self, fmt: str, *args: object) -> None:
        msg = fmt % args
        if "/stream" not in msg and "/status" not in msg:
            print(f"[http] {self.address_string()} {msg}", flush=True)

    def _send(
        self, status: int, body: bytes, content_type: str, extra: dict | None = None
    ) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        if extra:
            for key, value in extra.items():
                self.send_header(key, value)
        self.end_headers()
        self.wfile.write(body)

    def _send_json(self, payload: dict, status: int = 200) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self._send(status, body, "application/json; charset=utf-8")

    def _status_payload(self) -> dict:
        s = parse_status(self.control_dir / "status.txt")
        # camera_snapshot_test is shared with calibration and its default ready
        # message mentions a calibration board; keep the page accurate in the
        # dataset mode.
        if self.mode == "dataset":
            s["message"] = (
                s["message"].replace("标定板", "装甲板").replace("calibrate_camera.py", "标注")
            )
        payload = dict(s)
        last_url = ""
        if self.images_dir is not None and s["last"]:
            try:
                last_path = Path(s["last"]).resolve()
                images_root = self.images_dir.resolve()
                if last_path == images_root or images_root in last_path.parents:
                    if last_path.is_file():
                        last_url = "/last.png"
            except OSError:
                pass
        payload["last_url"] = last_url
        payload["has_board"] = bool(self.board_path and self.board_path.is_file())
        return payload

    def do_GET(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        if path in ("/", "/index.html"):
            self._send(200, self.index_html.encode("utf-8"), "text/html; charset=utf-8")
        elif path == "/health":
            frame_ok = (self.control_dir / "frame.jpg").exists()
            self._send_json({"ok": True, "frame": frame_ok})
        elif path == "/status":
            self._send_json(self._status_payload())
        elif path == "/stream":
            self._send_stream()
        elif path == "/last.png":
            self._send_last_png()
        elif path == "/board.png":
            self._send_board()
        else:
            self._send(404, b"not found\n", "text/plain; charset=utf-8")

    def do_POST(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        commands = {"/save": "save", "/undo": "undo", "/quit": "quit"}
        if path not in commands:
            self._send_json({"ok": False, "error": "unknown endpoint"}, status=404)
            return
        try:
            write_command(self.control_dir, commands[path])
        except OSError as exc:
            self._send_json({"ok": False, "error": str(exc)}, status=500)
            return
        self._send_json({"ok": True, "command": commands[path]})

    def _send_last_png(self) -> None:
        s = parse_status(self.control_dir / "status.txt")
        if not s["last"] or self.images_dir is None:
            self._send(404, b"no saved image yet\n", "text/plain; charset=utf-8")
            return
        try:
            last_path = Path(s["last"]).resolve()
            images_root = self.images_dir.resolve()
            if not (last_path == images_root or images_root in last_path.parents):
                self._send(403, b"path not allowed\n", "text/plain; charset=utf-8")
                return
            data = last_path.read_bytes()
        except OSError:
            self._send(404, b"last image not found\n", "text/plain; charset=utf-8")
            return
        self._send(200, data, "image/png")

    def _send_board(self) -> None:
        if not self.board_path or not self.board_path.is_file():
            self._send(404, b"board not found\n", "text/plain; charset=utf-8")
            return
        self._send(200, self.board_path.read_bytes(), "image/png")

    def _send_stream(self) -> None:
        frame_path = self.control_dir / "frame.jpg"
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
        self.send_header("Pragma", "no-cache")
        self.send_header("Connection", "close")
        self.send_header("X-Accel-Buffering", "no")
        self.end_headers()

        last_key: tuple[int, int] | None = None
        try:
            while True:
                try:
                    st = os.stat(frame_path)
                    key = (st.st_ino, st.st_mtime_ns)
                except FileNotFoundError:
                    time.sleep(0.1)
                    continue
                if key != last_key:
                    try:
                        data = frame_path.read_bytes()
                    except OSError:
                        time.sleep(0.01)
                        continue
                    if not data.startswith(b"\xff\xd8"):
                        time.sleep(0.01)
                        continue
                    part = (
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        b"Content-Length: " + str(len(data)).encode("ascii") + b"\r\n\r\n"
                        + data
                        + b"\r\n"
                    )
                    try:
                        self.wfile.write(part)
                        self.wfile.flush()
                    except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                        return
                    last_key = key
                else:
                    time.sleep(0.01)
        except OSError:
            return


class Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main() -> None:
    parser = argparse.ArgumentParser(description="YC_vision 浏览器内参标定采图界面")
    parser.add_argument("--control-dir", required=True, help="camera_snapshot_test --control-dir 的目录")
    parser.add_argument(
        "--mode", choices=("calibration", "dataset"), default="calibration",
        help="calibration=内参标定采图；dataset=装甲板数据集采图（同一套保存/撤销/预览）",
    )
    parser.add_argument("--images-dir", default="", help="保存 PNG 的目录（用于显示最近一张）")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument(
        "--board",
        default="",
        help="可选：标定板参考图路径，默认用仓库 assets/targets/charuco_9x7_27mm_A4.png",
    )
    args = parser.parse_args()

    control_dir = Path(args.control_dir).expanduser()
    control_dir.mkdir(parents=True, exist_ok=True)

    repo_root = Path(__file__).resolve().parents[2]
    if args.mode == "dataset":
        board_path = None
        Handler.index_html = DATASET_HTML
    else:
        board_path = Path(args.board).expanduser() if args.board else (
            repo_root / "assets" / "targets" / "charuco_9x7_27mm_A4.png"
        )
        Handler.index_html = INDEX_HTML

    Handler.control_dir = control_dir
    Handler.images_dir = Path(args.images_dir).expanduser() if args.images_dir else None
    Handler.board_path = board_path
    Handler.mode = args.mode

    server = Server((args.host, args.port), Handler)
    try:
        ip = os.popen("hostname -I 2>/dev/null").read().split()
        ip = ip[0] if ip else "127.0.0.1"
    except OSError:
        ip = "127.0.0.1"
    print("==============================================================", flush=True)
    label = "装甲板数据集采集界面" if args.mode == "dataset" else "标定采图界面"
    print(f" {label}: http://{ip}:{args.port}/", flush=True)
    print(f" 本机/端口转发: http://127.0.0.1:{args.port}/", flush=True)
    print(f" control_dir: {control_dir}", flush=True)
    if Handler.images_dir is not None:
        print(f" images_dir : {Handler.images_dir}", flush=True)
    print(" 页面操作: 保存（空格/S）、撤销（U）、结束采集（Q）", flush=True)
    print("==============================================================", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
