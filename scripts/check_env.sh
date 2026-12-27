#!/usr/bin/env bash
#
# 检查本机是否满足 YC_vision 的编译与运行依赖。
# 本脚本只读，不会安装任何软件。
#
# 用法： ./scripts/check_env.sh
#
set -u

FAIL=0

pass() { printf '  [PASS] %s\n' "$1"; }
fail() { printf '  [FAIL] %s\n' "$1"; FAIL=1; }
info() { printf '  [INFO] %s\n' "$1"; }

version_ge() {
  # version_ge A B: A >= B
  [ "$(printf '%s\n%s\n' "$2" "$1" | sort -V | head -n1)" = "$2" ]
}

echo "=============================================================="
echo " YC_vision environment check"
echo "=============================================================="

if [ -r /etc/os-release ]; then
  # shellcheck disable=SC1091
  . /etc/os-release
  info "OS: ${PRETTY_NAME:-unknown} ($(uname -m))"
else
  info "OS: $(uname -a)"
fi

# ---------- compiler ----------
if command -v g++ >/dev/null 2>&1; then
  GCC_VERSION="$(g++ -dumpfullversion -dumpversion 2>/dev/null || g++ -dumpversion)"
  if version_ge "${GCC_VERSION}" "9.0"; then
    pass "g++ ${GCC_VERSION} (需要 >= 9.0)"
  else
    fail "g++ ${GCC_VERSION} 过低，需要 >= 9.0"
  fi
else
  fail "未找到 g++"
fi

if command -v cmake >/dev/null 2>&1; then
  CMAKE_VERSION="$(cmake --version | head -n1 | awk '{print $3}')"
  if version_ge "${CMAKE_VERSION}" "3.16"; then
    pass "CMake ${CMAKE_VERSION} (需要 >= 3.16)"
  else
    fail "CMake ${CMAKE_VERSION} 过低，需要 >= 3.16"
  fi
else
  fail "未找到 cmake"
fi

# ---------- OpenCV ----------
if command -v pkg-config >/dev/null 2>&1 && pkg-config --exists opencv4; then
  OPENCV_VERSION="$(pkg-config --modversion opencv4)"
  if version_ge "${OPENCV_VERSION}" "4.5"; then
    pass "OpenCV ${OPENCV_VERSION} (需要 >= 4.5)"
  else
    fail "OpenCV ${OPENCV_VERSION} 过低，需要 >= 4.5"
  fi
else
  fail "pkg-config 找不到 opencv4，请安装 libopencv-dev"
fi

if [ -f /usr/include/opencv4/opencv2/opencv.hpp ]; then
  pass "OpenCV 头文件 /usr/include/opencv4"
else
  fail "缺少 /usr/include/opencv4/opencv2/opencv.hpp"
fi

if command -v opencv_version >/dev/null 2>&1; then
  if opencv_version --verbose 2>/dev/null | grep -q 'FFMPEG:.*YES'; then
    pass "OpenCV 支持 FFMPEG（可读 .avi/.mp4）"
  else
    info "OpenCV 未启用 FFMPEG；demo 视频读取可能失败"
  fi
  if opencv_version --verbose 2>/dev/null | grep -q 'GUI:.*QT5'; then
    pass "OpenCV GUI 使用 QT5（可选调试显示）"
  else
    info "OpenCV GUI 未使用 QT5；仅影响 debug 显示"
  fi
fi

# ---------- Hikrobot MVS SDK（可选，哨兵实车需要） ----------
MVS_FOUND=0
for root in "${MVCAM_SDK_PATH:-}" /opt/MVS /opt/mvs /usr/local; do
  if [ -n "${root}" ] && [ -f "${root}/include/MvCameraControl.h" ]; then
    MVS_FOUND=1
    info "Hikrobot MVS SDK: ${root}/include/MvCameraControl.h"
    for libdir in "${root}/lib/64" "${root}/lib/amd64" "${root}/lib"; do
      if [ -e "${libdir}/libMvCameraControl.so" ]; then
        pass "Hikrobot MVS library: ${libdir}/libMvCameraControl.so"
        break
      fi
    done
    break
  fi
done
if [ "${MVS_FOUND}" -eq 0 ]; then
  info "未检测到海康 MVS SDK（可选；哨兵 MV-CS016-10UC 需要，安装后 -DMVS_SDK_ROOT=/opt/MVS）"
else
  if command -v lsusb >/dev/null 2>&1; then
    lsusb 2>/dev/null | grep -i -E '2bdf|hikrobot|hikvision' >/dev/null 2>&1 && info "检测到海康 USB 相机" || info "lsusb 未发现海康 USB 相机（检查 USB3 线/供电/权限；确认相机直连上位机）"
  fi
fi

# ---------- OpenVINO（可选；YOLO 检测后端需要） ----------
OPENVINO_CMAKE="${OpenVINO_DIR:-}"
if [ -z "${OPENVINO_CMAKE}" ]; then
  for candidate in "${HOME}/yc_vision_deps/venv/lib/python3.12/site-packages/openvino/cmake"; do
    if [ -f "${candidate}/OpenVINOConfig.cmake" ]; then
      OPENVINO_CMAKE="${candidate}"
      break
    fi
  done
fi
if [ -n "${OPENVINO_CMAKE}" ] && [ -f "${OPENVINO_CMAKE}/OpenVINOConfig.cmake" ]; then
  info "OpenVINO CMake: ${OPENVINO_CMAKE}（YOLO 后端可选；构建时 -DYC_WITH_OPENVINO=ON）"
elif command -v ovc >/dev/null 2>&1; then
  info "检测到 OpenVINO CLI（YOLO 后端可选；配置 OpenVINO_DIR 后 -DYC_WITH_OPENVINO=ON）"
else
  info "未检测到 OpenVINO（可选；传统后端不依赖；YOLO 后端见 docs/YOLO插件训练与部署.md）"
fi

# ---------- 可选依赖（本方案不使用） ----------
[ -e /usr/include/eigen3/Eigen/Core ] && info "检测到 Eigen3（本方案未使用）" || info "未检测到 Eigen3（本方案不依赖）"
[ -e /usr/include/yaml-cpp/yaml.h ] && info "检测到 yaml-cpp（本方案未使用）" || info "未检测到 yaml-cpp（本方案不依赖）"
command -v clang-format >/dev/null 2>&1 && info "clang-format: $(clang-format --version)" || info "未安装 clang-format（不影响构建）"

# ---------- 硬件 ----------
VIDEO_DEVICES="$(ls /dev/video* 2>/dev/null | head -n 4 | tr '\n' ' ')"
SERIAL_DEVICES="$(ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | head -n 4 | tr '\n' ' ')"
[ -n "${VIDEO_DEVICES}" ] && info "UVC 相机: ${VIDEO_DEVICES}" || info "未发现 /dev/video*（UVC）；海康 USB3 相机请用 lsusb/MVS 确认"
[ -n "${SERIAL_DEVICES}" ] && info "串口设备: ${SERIAL_DEVICES}" || info "未发现 /dev/ttyUSB*/ttyACM*（使用 Mock 串口）"

echo "=============================================================="
if [ "${FAIL}" -eq 0 ]; then
  echo " RESULT: PASS - 环境满足 YC_vision 第一年构建要求"
else
  echo " RESULT: FAIL - 请先解决上面 [FAIL] 项"
fi
echo "=============================================================="
exit "${FAIL}"
