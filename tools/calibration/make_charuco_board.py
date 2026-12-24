#!/usr/bin/env python3
"""Generate a printable ChArUco board for camera intrinsic calibration.

The generated PNG/PDF is laid out for a standard paper size. Print at 100%
and measure the squares afterwards: printers often scale pages slightly.
Pass the measured square size to calibrate_camera.py.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

# Landscape paper sizes in millimetres.
PAGES_MM = {
    "a4": (297.0, 210.0),
    "a3": (420.0, 297.0),
    "a2": (594.0, 420.0),
    "letter": (279.4, 215.9),
}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="生成用于相机内参标定的 ChArUco 标定板（PNG + PDF）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--out", required=True, help="输出路径前缀，例如 data/calibration/charuco_a4")
    parser.add_argument("--squares-x", type=int, default=9, help="一行里的棋盘格数")
    parser.add_argument(
        "--squares-y",
        type=int,
        default=7,
        help="一列里的棋盘格数（建议用奇数；偶数行在 OpenCV 4.5 与 4.6+ 间图案不兼容）",
    )
    parser.add_argument("--square-mm", type=float, default=27.0, help="单格名义边长（mm）")
    parser.add_argument(
        "--marker-ratio",
        type=float,
        default=0.8,
        help="ArUco 码边长 / 棋盘格边长；打印缩放后比值不变",
    )
    parser.add_argument(
        "--dictionary",
        default="DICT_5X5_50",
        help="ArUco 字典名（cv2.aruco 中的常量名）",
    )
    parser.add_argument("--page", choices=sorted(PAGES_MM), default="a4", help="纸张尺寸（横向）")
    parser.add_argument("--margin-mm", type=float, default=8.0, help="纸张最小留白（mm）")
    parser.add_argument("--dpi", type=int, default=600, help="位图分辨率；打印 PDF 足够"
    )
    parser.add_argument("--no-pdf", action="store_true", help="只生成 PNG")
    parser.add_argument("--force", action="store_true", help="覆盖已有文件")
    return parser.parse_args()


def get_dictionary(name: str) -> cv2.aruco.Dictionary:
    if not hasattr(cv2.aruco, name):
        raise ValueError(f"OpenCV 中没有字典常量 {name}；例如 DICT_5X5_50、DICT_4X4_50")
    code = getattr(cv2.aruco, name)
    if hasattr(cv2.aruco, "getPredefinedDictionary"):
        return cv2.aruco.getPredefinedDictionary(code)
    return cv2.aruco.Dictionary_get(code)


def make_board(
    squares_x: int,
    squares_y: int,
    square_mm: float,
    marker_ratio: float,
    dictionary_name: str,
) -> cv2.aruco.CharucoBoard:
    dictionary = get_dictionary(dictionary_name)
    square_length = square_mm / 1000.0
    marker_length = square_length * marker_ratio
    if hasattr(cv2.aruco, "CharucoBoard_create"):
        return cv2.aruco.CharucoBoard_create(
            squares_x, squares_y, square_length, marker_length, dictionary
        )
    return cv2.aruco.CharucoBoard(
        (squares_x, squares_y), square_length, marker_length, dictionary
    )


def render_board(board: cv2.aruco.CharucoBoard, width_px: int, height_px: int) -> np.ndarray:
    """Render board without extra margin; the white page around it is the quiet zone."""
    if hasattr(board, "generateImage"):
        image = board.generateImage((width_px, height_px), marginSize=0, borderBits=1)
    else:
        image = board.draw((width_px, height_px), marginSize=0, borderBits=1)
    return np.asarray(image, dtype=np.uint8)


def main() -> int:
    args = parse_args()

    if args.squares_x < 2 or args.squares_y < 2:
        print("错误：squares-x/squares-y 必须至少为 2。", file=sys.stderr)
        return 2
    if args.squares_y % 2 == 0:
        print(
            "警告：squares-y 为偶数时，OpenCV 4.5（旧图案）与 4.6+（新图案）的 ChArUco "
            "棋盘格图案不兼容。\n"
            "      建议改用奇数行（如 7），或保证生成标定板与运行标定脚本使用同一大版本的 OpenCV。",
            file=sys.stderr,
        )
    if args.square_mm <= 0:
        print("错误：square-mm 必须大于 0。", file=sys.stderr)
        return 2
    if not 0.05 < args.marker_ratio < 0.95:
        print("错误：marker-ratio 应在 0.05~0.95 之间（常用 0.8）。", file=sys.stderr)
        return 2
    if args.dpi < 150 or args.dpi > 2400:
        print("错误：dpi 建议在 150~2400 之间。", file=sys.stderr)
        return 2

    page_w_mm, page_h_mm = PAGES_MM[args.page]
    board_w_mm = args.squares_x * args.square_mm
    board_h_mm = args.squares_y * args.square_mm
    if board_w_mm + 2 * args.margin_mm > page_w_mm or board_h_mm + 2 * args.margin_mm > page_h_mm:
        max_square = min(
            (page_w_mm - 2 * args.margin_mm) / args.squares_x,
            (page_h_mm - 2 * args.margin_mm) / args.squares_y,
        )
        print(
            f"错误：{args.page.upper()} 放不下 {args.squares_x}x{args.squares_y}、"
            f"{args.square_mm:g} mm 的板（留白 {args.margin_mm:g} mm）。\n"
            f"该页尺寸下最大 square-mm 约为 {max_square:.1f} mm，或改用更大纸张。",
            file=sys.stderr,
        )
        return 2

    try:
        board = make_board(
            args.squares_x,
            args.squares_y,
            args.square_mm,
            args.marker_ratio,
            args.dictionary,
        )
        marker_count = len(board.ids) if hasattr(board, "ids") else None
        dictionary_size = int(getattr(get_dictionary(args.dictionary), "bytesList").shape[0])
    except (ValueError, cv2.error) as exc:
        print(f"错误：生成标定板失败：{exc}", file=sys.stderr)
        return 2

    if marker_count is not None and marker_count > dictionary_size:
        print(
            f"错误：该板需要 {marker_count} 个 marker，但 {args.dictionary} 只有 "
            f"{dictionary_size} 个；请增大字典或减小板尺寸。",
            file=sys.stderr,
        )
        return 2

    px_per_mm = args.dpi / 25.4
    page_w_px = int(round(page_w_mm * px_per_mm))
    page_h_px = int(round(page_h_mm * px_per_mm))
    board_w_px = int(round(board_w_mm * px_per_mm))
    board_h_px = int(round(board_h_mm * px_per_mm))

    board_image = render_board(board, board_w_px, board_h_px)
    if board_image.shape[1] != board_w_px or board_image.shape[0] != board_h_px:
        print(
            f"错误：OpenCV 返回的 board 图像尺寸异常：{board_image.shape[1]}x{board_image.shape[0]}，"
            f"期望 {board_w_px}x{board_h_px}。",
            file=sys.stderr,
        )
        return 2

    page = Image.new("L", (page_w_px, page_h_px), 255)
    offset = (
        (page_w_px - board_w_px) // 2,
        (page_h_px - board_h_px) // 2,
    )
    page.paste(Image.fromarray(board_image), offset)

    out_stem = Path(args.out)
    if out_stem.suffix.lower() in {".png", ".pdf"}:
        out_stem = out_stem.with_suffix("")
    png_path = out_stem.with_suffix(".png")
    pdf_path = out_stem.with_suffix(".pdf")

    paths_to_check = [png_path] if args.no_pdf else [png_path, pdf_path]
    for path in paths_to_check:
        if path.exists() and not args.force:
            print(f"错误：{path} 已存在；加 --force 覆盖。", file=sys.stderr)
            return 2
    png_path.parent.mkdir(parents=True, exist_ok=True)

    page.save(png_path, dpi=(args.dpi, args.dpi))
    if not args.no_pdf:
        # Pillow 的 PDF 以 resolution 参数决定页面的物理尺寸。
        page.convert("RGB").save(pdf_path, "PDF", resolution=float(args.dpi))

    print(f"已生成 PNG: {png_path} ({page_w_px}x{page_h_px}, {args.dpi} dpi)")
    if not args.no_pdf:
        print(f"已生成 PDF: {pdf_path} ({page_w_mm:g}x{page_h_mm:g} mm 横向)")
    print()
    print("标定板参数（标定脚本里要填一致）：")
    print(f"  pattern      : charuco")
    print(f"  squares      : {args.squares_x} x {args.squares_y}")
    print(f"  square_mm    : {args.square_mm:g}（名义值）")
    print(f"  marker ratio : {args.marker_ratio:g}（marker/squares）")
    print(f"  dictionary   : {args.dictionary}")
    print(f"  markers      : {marker_count}")
    print()
    print("打印注意：")
    print("  1. 选“实际大小 / 100%”，关闭“适应页面 / 无边距缩放”，横向打印。")
    print("  2. 打印后用钢尺/卡尺量出多格总边长，算出每格实际边长（mm）。")
    print("  3. --square-size-mm 不影响内参/畸变，只影响板位姿平移的单位；填实测值或名义值都可。")
    print("  4. 纸张必须贴在平整、硬质的板子上；翘曲屏幕/纸面会直接污染内参。")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except BrokenPipeError:
        raise SystemExit(0)
