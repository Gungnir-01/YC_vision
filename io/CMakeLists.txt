add_library(io STATIC
  camera.cpp
  mock_camera.cpp
  usb_camera.cpp
  hikrobot_camera.cpp
  winbridge_camera.cpp
  serial.cpp
  gimbal.cpp
  imu.cpp
  wdu_sentry_protocol.cpp
)

target_include_directories(io PUBLIC ${PROJECT_SOURCE_DIR})
target_link_libraries(io PUBLIC tools ${OpenCV_LIBS} Threads::Threads)
yc_enable_warnings(io)

# ============================================================
# 海康机器人 MVS SDK（可选）
# 常用安装路径：/opt/MVS
# 也可以手动指定：
#   cmake -S . -B build -DMVS_SDK_ROOT=/opt/MVS
# ============================================================
set(MVS_SDK_ROOT "" CACHE PATH "Hikrobot MVS SDK root (e.g. /opt/MVS)")

set(_mvs_hints
  ${MVS_SDK_ROOT}
  $ENV{MVCAM_SDK_PATH}
  /opt/MVS
  /opt/mvs
  /usr/local
)

find_path(MVS_INCLUDE_DIR
  NAMES MvCameraControl.h
  HINTS ${_mvs_hints}
  PATH_SUFFIXES include
)

find_library(MVS_LIBRARY
  NAMES MvCameraControl
  HINTS ${_mvs_hints}
  PATH_SUFFIXES lib/64 lib/amd64 lib/x64 lib
)

if(MVS_INCLUDE_DIR AND MVS_LIBRARY)
  message(STATUS "Hikrobot MVS SDK found")
  message(STATUS "  include: ${MVS_INCLUDE_DIR}")
  message(STATUS "  library: ${MVS_LIBRARY}")

  get_filename_component(_mvs_library_dir "${MVS_LIBRARY}" DIRECTORY)
  target_compile_definitions(io PRIVATE YC_HAS_MVS=1)
  target_include_directories(io SYSTEM PRIVATE ${MVS_INCLUDE_DIR})
  target_link_libraries(io PUBLIC ${MVS_LIBRARY})
  # 让运行时也能找到 libMvCameraControl.so（Linux）
  target_link_options(io INTERFACE "-Wl,-rpath,${_mvs_library_dir}")
else()
  message(STATUS "Hikrobot MVS SDK not found; hikrobot camera backend will throw at runtime")
  message(STATUS "  install MVS SDK and configure with -DMVS_SDK_ROOT=/opt/MVS")
endif()
