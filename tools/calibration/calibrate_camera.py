#!/usr/bin/env python3
"""Calibrate camera intrinsics/distortion from ChArUco or checkerboard images.

Outputs the exact arrays used by configs/*.yaml (transform.camera_matrix and
transform.distort_coeffs), plus per-image reprojection diagnostics.

This tool does not capture images and does not edit YAML files in place.
"""

from __future__ import annotations

import argparse
import datetime as _dt
import math
import sys
from pathlib import Path

import cv2
import numpy as np

IMAGE_SUFFIXES = {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff", ".webp"}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="用一组 ChArUco/棋盘格照片标定相机内参和畸变（输出可直接粘贴到 configs/*.yaml）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--images", required=True, help="标定图片目录（或单张图片）")
    parser.add_argument("--out", required=True, help="标定结果 YAML 输出路径")
    parser.add_argument(
        "--pattern",
        choices=("charuco", "checkerboard"),
        default="charuco",
        help="标定板类型",
    )
    parser.add_argument(
        "--square-size-mm",
        type=float,
        required=True,
        help="棋盘格边长（mm）。K/D 对整体缩放不敏感；该值主要决定板位姿平移的单位",
    )

    charuco = parser.add_argument_group("ChArUco 参数（pattern=charuco）")
    charuco.add_argument("--squares-x", type=int, default=9, help="横向棋盘格数")
    charuco.add_argument("--squares-y", type=int, default=7, help="纵向棋盘格数（建议奇数，避免 OpenCV 版本间图案差异）")
    charuco.add_argument(
        "--marker-ratio",
        type=float,
        default=0.8,
        help="ArUco 码边长 / 棋盘格边长（与 make_charuco_board.py 一致）",
    )
    charuco.add_argument("--dictionary", default="DICT_5X5_50", help="ArUco 字典名")

    checker = parser.add_argument_group("棋盘格参数（pattern=checkerboard）")
    checker.add_argument("--inner-cols", type=int, default=0, help="内角点数（列）")
    checker.add_argument("--inner-rows", type=int, default=0, help="内角点数（行）")

    parser.add_argument("--min-corners", type=int, default=8, help="单张图最少有效角点数")
    parser.add_argument(
        "--fix-k3",
        action="store_true",
        help="固定 k3=0（少估一个高阶畸变参数；与默认模型比较后再决定）",
    )
    parser.add_argument("--debug-dir", default="", help="输出角点检测可视化图的目录（可选）")
    parser.add_argument(
        "--input-inverted",
        action="store_true",
        help=(
            "标定图是相机倒置安装时直接保存的原始（未旋转）画面时使用："
            "输出 K/D 会换算为旋转 180° 后的正立画面口径（主点镜像、p1/p2 取反），"
            "可直接写入 camera.rotate_180: true 的配置（仅支持标准/有理模型 <= 8 个系数）。"
            "camera_snapshot_test 在 rotate_180=true 时保存的已是正立画面，不需要此参数"
        ),
    )
    return parser.parse_args()


def get_dictionary(name: str) -> cv2.aruco.Dictionary:
    if not hasattr(cv2.aruco, name):
        raise ValueError(f"OpenCV 中没有字典常量 {name}")
    code = getattr(cv2.aruco, name)
    if hasattr(cv2.aruco, "getPredefinedDictionary"):
        return cv2.aruco.getPredefinedDictionary(code)
    return cv2.aruco.Dictionary_get(code)


def make_charuco_board(
    squares_x: int, squares_y: int, square_size_m: float, marker_ratio: float, dictionary_name: str
) -> cv2.aruco.CharucoBoard:
    dictionary = get_dictionary(dictionary_name)
    marker_length = square_size_m * marker_ratio
    if hasattr(cv2.aruco, "CharucoBoard_create"):
        return cv2.aruco.CharucoBoard_create(
            squares_x, squares_y, square_size_m, marker_length, dictionary
        )
    return cv2.aruco.CharucoBoard(
        (squares_x, squares_y), square_size_m, marker_length, dictionary
    )


def board_object_corners(board: cv2.aruco.CharucoBoard) -> np.ndarray:
    if hasattr(board, "getChessboardCorners"):
        corners = board.getChessboardCorners()
    else:
        corners = board.chessboardCorners
    return np.asarray(corners, dtype=np.float32).reshape(-1, 3)


def read_gray(path: Path) -> np.ndarray | None:
    try:
        data = np.fromfile(str(path), dtype=np.uint8)
        if data.size == 0:
            return None
        return cv2.imdecode(data, cv2.IMREAD_GRAYSCALE)
    except (OSError, cv2.error):
        return None


def list_images(path: Path) -> list[Path]:
    if path.is_file():
        return [path]
    if not path.is_dir():
        raise FileNotFoundError(f"图片路径不存在: {path}")
    return sorted(p for p in path.iterdir() if p.is_file() and p.suffix.lower() in IMAGE_SUFFIXES)


def detect_charuco(
    image: np.ndarray, board: cv2.aruco.CharucoBoard
) -> tuple[np.ndarray | None, np.ndarray | None, list, np.ndarray | None]:
    """Return (charuco corners, charuco ids, marker corners, marker ids)."""
    # OpenCV >= 4.7
    if hasattr(cv2.aruco, "CharucoDetector"):
        detector = cv2.aruco.CharucoDetector(board)
        charuco_corners, charuco_ids, marker_corners, marker_ids = detector.detectBoard(image)
        return charuco_corners, charuco_ids, marker_corners, marker_ids

    # OpenCV 4.5/4.6
    parameters = cv2.aruco.DetectorParameters_create()
    if hasattr(cv2.aruco, "CORNER_REFINE_SUBPIX"):
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    marker_corners, marker_ids, _ = cv2.aruco.detectMarkers(
        image, board.dictionary, parameters=parameters
    )
    if marker_ids is None or len(marker_ids) == 0:
        return None, None, [], None
    _, charuco_corners, charuco_ids = cv2.aruco.interpolateCornersCharuco(
        marker_corners, marker_ids, image, board
    )
    return charuco_corners, charuco_ids, marker_corners, marker_ids


def detect_checkerboard(
    image: np.ndarray, inner_cols: int, inner_rows: int
) -> np.ndarray | None:
    pattern_size = (inner_cols, inner_rows)

    # SB detector is significantly more accurate and robust when it succeeds,
    # but it requires the whole pattern to be visible. Its flags differ from
    # the classic findChessboardCorners flags.
    if hasattr(cv2, "findChessboardCornersSB"):
        sb_flags = 0
        for flag_name in ("CALIB_CB_EXHAUSTIVE", "CALIB_CB_ACCURACY"):
            if hasattr(cv2, flag_name):
                sb_flags |= getattr(cv2, flag_name)
        found, corners = cv2.findChessboardCornersSB(
            image, pattern_size, flags=sb_flags
        )
        if found:
            return corners.astype(np.float32).reshape(-1, 1, 2)

    flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_ADAPTIVE_THRESH
    found, corners = cv2.findChessboardCorners(image, pattern_size, flags=flags)
    if not found:
        return None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 100, 1e-7)
    corners = cv2.cornerSubPix(image, corners, (11, 11), (-1, -1), criteria)
    return corners.astype(np.float32).reshape(-1, 1, 2)


def draw_charuco_debug(
    gray: np.ndarray,
    charuco_corners: np.ndarray | None,
    charuco_ids: np.ndarray | None,
    marker_corners: list,
    marker_ids: np.ndarray | None,
) -> np.ndarray:
    image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    if marker_ids is not None and len(marker_corners) > 0:
        cv2.aruco.drawDetectedMarkers(image, marker_corners, marker_ids)
    if charuco_corners is not None and charuco_ids is not None:
        points = np.asarray(charuco_corners, dtype=np.float64)
        ids = np.asarray(charuco_ids).reshape(-1)
        for (x, y), marker_id in zip(points.reshape(-1, 2), ids):
            cv2.circle(image, (int(round(x)), int(round(y))), 4, (0, 255, 0), 1, cv2.LINE_AA)
        # Draw a few IDs at low resolution to keep the image readable.
        if len(ids) <= 12:
            for (x, y), marker_id in zip(points.reshape(-1, 2), ids):
                cv2.putText(
                    image,
                    str(int(marker_id)),
                    (int(round(x)) + 6, int(round(y)) - 6),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    (0, 180, 0),
                    1,
                    cv2.LINE_AA,
                )
    return image


def calibrate(views: list[dict], image_size: tuple[int, int], args: argparse.Namespace):
    object_points = [view["object"] for view in views]
    image_points = [view["image"] for view in views]
    flags = 0
    if args.fix_k3:
        flags |= cv2.CALIB_FIX_K3
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 200, 1e-8)
    try:
        rms, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
            object_points,
            image_points,
            image_size,
            None,
            None,
            flags=flags,
            criteria=criteria,
        )
    except cv2.error as exc:
        raise RuntimeError(f"calibrateCamera 失败: {exc}") from exc
    return rms, camera_matrix, dist_coeffs, rvecs, tvecs


def array_line(values: np.ndarray) -> str:
    return "[" + ", ".join(f"{float(v):.17g}" for v in np.asarray(values).reshape(-1)) + "]"


def main() -> int:
    args = parse_args()

    if args.square_size_mm <= 0:
        print("错误：--square-size-mm 必须是正数。", file=sys.stderr)
        return 2
    if args.min_corners < 4:
        print("错误：--min-corners 至少为 4。", file=sys.stderr)
        return 2
    if args.pattern == "checkerboard" and (args.inner_cols < 2 or args.inner_rows < 2):
        print(
            "错误：棋盘格必须用 --inner-cols/--inner-rows 指定内角点数（不是格子数）。",
            file=sys.stderr,
        )
        return 2
    if args.pattern == "charuco":
        if args.squares_x < 2 or args.squares_y < 2:
            print("错误：--squares-x/--squares-y 必须至少为 2。", file=sys.stderr)
            return 2
        if not 0.05 < args.marker_ratio < 0.95:
            print("错误：--marker-ratio 应在 0.05~0.95 之间。", file=sys.stderr)
            return 2

    images_root = Path(args.images)
    try:
        paths = list_images(images_root)
    except FileNotFoundError as exc:
        print(f"错误：{exc}", file=sys.stderr)
        return 2
    if not paths:
        print(f"错误：{images_root} 里没有找到图片（支持 png/jpg/jpeg/bmp/tif/webp）。", file=sys.stderr)
        return 2

    square_size_m = args.square_size_mm / 1000.0
    board = None
    charuco_object_points = None
    if args.pattern == "charuco":
        try:
            board = make_charuco_board(
                args.squares_x,
                args.squares_y,
                square_size_m,
                args.marker_ratio,
                args.dictionary,
            )
            charuco_object_points = board_object_corners(board)
        except (ValueError, cv2.error) as exc:
            print(f"错误：创建 ChArUco board 失败：{exc}", file=sys.stderr)
            return 2

    views: list[dict] = []
    failed: list[tuple[str, str]] = []
    first_size: tuple[int, int] | None = None
    debug_dir = Path(args.debug_dir) if args.debug_dir else None
    if debug_dir:
        debug_dir.mkdir(parents=True, exist_ok=True)

    for index, path in enumerate(paths, start=1):
        gray = read_gray(path)
        if gray is None:
            failed.append((path.name, "无法读取"))
            continue
        image_size = (gray.shape[1], gray.shape[0])
        if first_size is None:
            first_size = image_size
        elif image_size != first_size:
            print(
                f"错误：图片分辨率不一致：{paths[0].name}={first_size[0]}x{first_size[1]}，"
                f"{path.name}={image_size[0]}x{image_size[1]}。\n"
                "内参标定必须在同一分辨率/同一裁剪比例下进行。",
                file=sys.stderr,
            )
            return 2

        if args.pattern == "charuco":
            charuco_corners, charuco_ids, marker_corners, marker_ids = detect_charuco(gray, board)
            marker_count = 0 if marker_ids is None else len(marker_ids)
            if charuco_corners is None or charuco_ids is None:
                failed.append((path.name, f"未检出 ChArUco 角点（markers={marker_count}）"))
                continue
            charuco_corners = np.asarray(charuco_corners, dtype=np.float32).reshape(-1, 1, 2)
            ids = np.asarray(charuco_ids, dtype=np.int32).reshape(-1)
            if len(ids) < args.min_corners:
                failed.append((path.name, f"角点不足（{len(ids)} < {args.min_corners}）"))
                continue
            if len(ids) > 0:
                criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 100, 1e-7)
                charuco_corners = cv2.cornerSubPix(
                    gray, charuco_corners, (5, 5), (-1, -1), criteria
                )
            if int(ids.max()) >= len(charuco_object_points):
                failed.append((path.name, "角点 ID 超出标定板范围（参数不匹配？）"))
                continue
            object_points = charuco_object_points[ids].reshape(-1, 1, 3).astype(np.float32)
            image_points = charuco_corners.reshape(-1, 1, 2).astype(np.float32)
            if not np.isfinite(object_points).all() or not np.isfinite(image_points).all():
                failed.append((path.name, "角点含非有限值"))
                continue
            views.append(
                {
                    "path": path,
                    "object": object_points,
                    "image": image_points,
                    "corners": len(ids),
                    "markers": marker_count,
                }
            )
            if debug_dir:
                overlay = draw_charuco_debug(
                    gray, charuco_corners, ids, marker_corners, marker_ids
                )
                cv2.imwrite(str(debug_dir / f"{path.stem}_detected.jpg"), overlay)
        else:
            corners = detect_checkerboard(gray, args.inner_cols, args.inner_rows)
            if corners is None:
                failed.append((path.name, "未检出棋盘格（需要整块板完整可见）"))
                continue
            if len(corners) < args.min_corners:
                failed.append((path.name, f"角点不足（{len(corners)} < {args.min_corners}）"))
                continue
            total = args.inner_cols * args.inner_rows
            if len(corners) != total:
                failed.append((path.name, f"角点数异常（{len(corners)} != {total}）"))
                continue
            grid = np.mgrid[0 : args.inner_cols, 0 : args.inner_rows].T.reshape(-1, 2)
            object_points = np.zeros((total, 1, 3), dtype=np.float32)
            object_points[:, 0, :2] = grid * square_size_m
            views.append(
                {
                    "path": path,
                    "object": object_points,
                    "image": corners.reshape(-1, 1, 2).astype(np.float32),
                    "corners": total,
                    "markers": 0,
                }
            )
            if debug_dir:
                overlay = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
                cv2.drawChessboardCorners(
                    overlay, (args.inner_cols, args.inner_rows), corners, True
                )
                cv2.imwrite(str(debug_dir / f"{path.stem}_detected.jpg"), overlay)

        if index % 10 == 0:
            print(f"已检测 {index}/{len(paths)} 张...")

    if len(views) < 3:
        print(
            f"错误：有效图片只有 {len(views)} 张（至少需要 3 张，实际建议 20 张以上）。",
            file=sys.stderr,
        )
        for name, reason in failed[:20]:
            print(f"  跳过 {name}: {reason}", file=sys.stderr)
        return 1

    image_size_for_calib = first_size if first_size is not None else (1440, 1080)
    try:
        rms, camera_matrix, dist_coeffs, rvecs, tvecs = calibrate(views, image_size_for_calib, args)
    except RuntimeError as exc:
        print(f"错误：{exc}", file=sys.stderr)
        return 1

    warnings: list[str] = []
    per_view_rms: list[tuple[str, float, float, int]] = []
    for view, rvec, tvec in zip(views, rvecs, tvecs):
        projected, _ = cv2.projectPoints(
            view["object"], rvec, tvec, camera_matrix, dist_coeffs
        )
        true_points = view["image"].reshape(-1, 2)
        projected_points = projected.reshape(-1, 2)
        errors = np.linalg.norm(projected_points - true_points, axis=1)
        view_rms = float(math.sqrt(float(np.mean(errors**2))))
        rotation, _ = cv2.Rodrigues(rvec)
        tilt = float(math.degrees(math.acos(np.clip(abs(rotation[2, 2]), 0.0, 1.0))))
        per_view_rms.append((view["path"].name, view_rms, tilt, view["corners"]))

    if len(views) < 20:
        warnings.append(f"仅使用 {len(views)} 张有效图；建议至少 20 张（文档要求 ≥30 张）。")
    if rms > 0.3:
        warnings.append(f"总体重投影 RMS={rms:.3f} px，高于仓库验收目标 0.3 px。")
    high_error_views = [(name, err) for name, err, _, _ in per_view_rms if err > 0.5]
    if high_error_views:
        detail = ", ".join(f"{name}={err:.2f}px" for name, err in high_error_views[:8])
        warnings.append(f"有 {len(high_error_views)} 张图单张 RMS > 0.5 px：{detail}；先排查这些图。")
    tilts = [tilt for _, _, tilt, _ in per_view_rms]
    if max(tilts) < 20.0:
        warnings.append(
            f"最大板面倾角仅 {max(tilts):.1f}°；需要更大范围的倾斜，否则内参/畸变约束不足。"
        )
    fx, fy = float(camera_matrix[0, 0]), float(camera_matrix[1, 1])
    cx, cy = float(camera_matrix[0, 2]), float(camera_matrix[1, 2])
    if abs(fx - fy) / max(fx, fy) > 0.02:
        warnings.append(f"fx={fx:.2f} 与 fy={fy:.2f} 相差超过 2%，检查图片是否被非等比缩放。")
    if abs(cx - image_size_for_calib[0] / 2) > 0.15 * image_size_for_calib[0] or abs(
        cy - image_size_for_calib[1] / 2
    ) > 0.15 * image_size_for_calib[1]:
        warnings.append(f"主点 ({cx:.1f}, {cy:.1f}) 明显偏离图像中心，检查是否裁剪/ROI 导致。")
    if len(np.asarray(dist_coeffs).reshape(-1)) != 5:
        warnings.append("畸变系数不是预期的 5 个，检查 OpenCV 版本和标定参数。")

    # 以下换算只影响最终输出（result_lines 与末尾打印），不影响上面的 RMS/警告：
    # 标定图和内参始终先在“输入图片坐标系”下评估。
    # 若输入图是倒置相机的原始画面，配置里的 transform 需要的是旋转 180° 后正立画面的
    # K/D，因此把主点镜像到 (W-1-cx, H-1-cy)、切向 p1/p2 取反；其余参数不变。
    if args.input_inverted:
        dist_flat = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1).copy()
        if dist_flat.size > 8:
            print(
                "错误：--input-inverted 只支持标准/有理畸变模型（<= 8 个系数）；"
                "12/14 系数（tilt/thin-prism）需额外换算，当前拒绝静默输出。",
                file=sys.stderr,
            )
            return 1
        image_w, image_h = image_size_for_calib
        camera_matrix = camera_matrix.copy()
        camera_matrix[0, 2] = (image_w - 1) - float(camera_matrix[0, 2])
        camera_matrix[1, 2] = (image_h - 1) - float(camera_matrix[1, 2])
        if dist_flat.size >= 4:
            dist_flat[2] = -dist_flat[2]
            dist_flat[3] = -dist_flat[3]
        dist_coeffs = dist_flat.reshape(1, -1)
        fx, fy = float(camera_matrix[0, 0]), float(camera_matrix[1, 1])
        cx, cy = float(camera_matrix[0, 2]), float(camera_matrix[1, 2])

    distortion_order = "k1,k2,p1,p2,k3"
    if args.fix_k3:
        distortion_order += "（k3 固定为 0）"

    board_desc = []
    if args.pattern == "charuco":
        board_desc = [
            f"pattern: charuco",
            f"dictionary: {args.dictionary}",
            f"squares_x: {args.squares_x}",
            f"squares_y: {args.squares_y}",
            f"square_size_mm: {args.square_size_mm:g}",
            f"marker_ratio: {args.marker_ratio:g}",
        ]
    else:
        board_desc = [
            f"pattern: checkerboard",
            f"inner_cols: {args.inner_cols}",
            f"inner_rows: {args.inner_rows}",
            f"square_size_mm: {args.square_size_mm:g}",
        ]

    result_lines = [
        "# YC_vision camera calibration result",
        f"# generated_at: {_dt.datetime.now().astimezone().isoformat(timespec='seconds')}",
        f"# distortion_order: {distortion_order}",
        "# model: standard (k3 fixed to 0)" if args.fix_k3 else "# model: standard",
        f"# images_dir: {images_root}",
        f"# used_images: {len(views)} / {len(paths)}",
        f"# total_rms_px: {rms:.6f}",
        f"# per_view_rms_px:",
    ]
    for name, err, tilt, corners in per_view_rms:
        result_lines.append(f"#   {name}: {err:.4f} px, tilt={tilt:.1f} deg, corners={corners}")
    if failed:
        result_lines.append("# skipped_images:")
        for name, reason in failed:
            result_lines.append(f"#   {name}: {reason}")
    result_lines.append("# board:")
    result_lines.extend(f"#   {line}" for line in board_desc)
    if args.input_inverted:
        result_lines.append(
            "# note: K/D converted for the 180-degree rotated upright image "
            "(use with camera.rotate_180: true)"
        )
    result_lines.append("image_size: [" + ", ".join(str(v) for v in image_size_for_calib) + "]")
    result_lines.append(f"rms_px: {rms:.6f}")
    result_lines.append("camera_matrix: " + array_line(camera_matrix.reshape(-1)))
    result_lines.append("distort_coeffs: " + array_line(dist_coeffs.reshape(-1)))
    result_lines.append("")
    result_lines.append("# 复制下面这个 transform 块里的两行到 configs/*.yaml：")
    result_lines.append("transform:")
    result_lines.append("  camera_matrix: " + array_line(camera_matrix.reshape(-1)))
    result_lines.append("  distort_coeffs: " + array_line(dist_coeffs.reshape(-1)))

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(result_lines) + "\n", encoding="utf-8")

    print()
    print(f"标定完成：{len(views)}/{len(paths)} 张有效，分辨率 {image_size_for_calib[0]}x{image_size_for_calib[1]}")
    print(f"总体重投影 RMS: {rms:.4f} px（目标 <= 0.3 px）")
    if args.input_inverted:
        print("已按 --input-inverted 把输出换算到旋转 180° 后的正立画面（camera.rotate_180: true）")
    print(f"fx={fx:.3f}, fy={fy:.3f}, cx={cx:.3f}, cy={cy:.3f}")
    print("畸变: " + ", ".join(f"{float(v):.6g}" for v in np.asarray(dist_coeffs).reshape(-1)))
    print(
        f"板面倾角: min={min(tilts):.1f}°, median={float(np.median(tilts)):.1f}°, max={max(tilts):.1f}°"
    )
    print(f"结果已写入: {out_path}")
    print()
    print(array_line(camera_matrix.reshape(-1)))
    print(array_line(dist_coeffs.reshape(-1)))
    print()
    print("可把结果文件最后两行复制到当前相机配置的 transform: 下。")
    if failed:
        print(f"跳过了 {len(failed)} 张：")
        for name, reason in failed[:10]:
            print(f"  {name}: {reason}")
        if len(failed) > 10:
            print(f"  ... 另有 {len(failed) - 10} 张")
    if warnings:
        print()
        print("警告：")
        for warning in warnings:
            print(f"  - {warning}")
        print("请先处理警告，再写入实车配置。")
    else:
        print("未触发质量警告；仍需做 2/3/5 m PnP 距离复测。")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except BrokenPipeError:
        raise SystemExit(0)
