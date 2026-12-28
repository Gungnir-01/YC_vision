cmake_minimum_required(VERSION 3.16)

project(yc_vision LANGUAGES CXX)

# 第一年部署目标：NUC 上的 Ubuntu + GCC9+ + OpenCV 4.5+，因此使用 C++17。
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

message(STATUS "==============================================================")
message(STATUS "YC_vision build configuration")
message(STATUS "  system        : ${CMAKE_SYSTEM_NAME} ${CMAKE_SYSTEM_PROCESSOR}")
message(STATUS "  compiler      : ${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}")
message(STATUS "  c++ standard  : ${CMAKE_CXX_STANDARD}")
message(STATUS "  build type    : ${CMAKE_BUILD_TYPE}")
message(STATUS "==============================================================")

option(YC_WITH_OPENVINO "启用 OpenVINO YOLO 检测后端（需要 OpenVINO runtime）" OFF)

# ---------- 编译器版本检查：C++17 + std::filesystem ----------
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  if(CMAKE_CXX_COMPILER_VERSION VERSION_LESS 9.0)
    message(FATAL_ERROR "需要 GCC 9 及以上（C++17 / std::filesystem），当前 ${CMAKE_CXX_COMPILER_VERSION}")
  endif()
elseif(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  if(CMAKE_CXX_COMPILER_VERSION VERSION_LESS 10.0)
    message(FATAL_ERROR "需要 Clang 10 及以上（C++17 / std::filesystem），当前 ${CMAKE_CXX_COMPILER_VERSION}")
  endif()
endif()

# ---------- OpenCV 检查 ----------
find_package(OpenCV REQUIRED)
if(OpenCV_VERSION VERSION_LESS "4.5")
  message(FATAL_ERROR "需要 OpenCV >= 4.5，当前 ${OpenCV_VERSION}")
endif()
message(STATUS "OpenCV version: ${OpenCV_VERSION}")

if(YC_WITH_OPENVINO)
  find_package(OpenVINO REQUIRED)
  message(STATUS "OpenVINO YOLO backend: enabled")
else()
  message(STATUS "OpenVINO YOLO backend: disabled (pass -DYC_WITH_OPENVINO=ON to enable)")
endif()

find_package(Threads REQUIRED)

include_directories(${PROJECT_SOURCE_DIR})
include_directories(${OpenCV_INCLUDE_DIRS})

add_compile_definitions(YC_VERSION="0.1.0")
add_compile_definitions(YC_BUILD_TYPE="${CMAKE_BUILD_TYPE}")

function(yc_enable_warnings target)
  target_compile_options(${target} PRIVATE -Wall -Wextra)
endfunction()

add_subdirectory(tools)
add_subdirectory(io)
add_subdirectory(tasks/auto_aim)

# 实时调试窗口：相机画面 + 候选/锁定目标 + HUD（--display）
add_library(aim_view STATIC src/aim_view.cpp src/aim_overlay.cpp)
target_include_directories(aim_view PUBLIC ${PROJECT_SOURCE_DIR})
target_link_libraries(aim_view PUBLIC auto_aim io tools ${OpenCV_LIBS})
yc_enable_warnings(aim_view)

add_executable(infantry_main src/infantry_main.cpp)
target_link_libraries(infantry_main PRIVATE aim_view auto_aim io tools ${OpenCV_LIBS} Threads::Threads)
yc_enable_warnings(infantry_main)

add_executable(sentry_main src/sentry_main.cpp)
target_link_libraries(sentry_main PRIVATE aim_view auto_aim io tools ${OpenCV_LIBS} Threads::Threads)
yc_enable_warnings(sentry_main)

# 后续阶段逐步加入：
# tests / enable_testing()

# ============================================================
# 测试
# ============================================================
enable_testing()

add_executable(unit_test tests/unit_test.cpp)
target_link_libraries(unit_test PRIVATE auto_aim io tools ${OpenCV_LIBS} Threads::Threads)
target_compile_definitions(unit_test PRIVATE YC_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
yc_enable_warnings(unit_test)

add_executable(solver_pose_test tests/solver_pose_test.cpp)
target_link_libraries(solver_pose_test PRIVATE auto_aim tools ${OpenCV_LIBS} Threads::Threads)
yc_enable_warnings(solver_pose_test)

add_executable(pipeline_test tests/pipeline_test.cpp)
target_link_libraries(pipeline_test PRIVATE auto_aim io tools ${OpenCV_LIBS} Threads::Threads)
target_compile_definitions(pipeline_test PRIVATE YC_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
yc_enable_warnings(pipeline_test)

# 相机倒置（rotate_180）端到端回归：Mock 倒置原始帧 -> Camera 翻转 -> 检测/PnP
add_executable(camera_rotate_180_test tests/camera_rotate_180_test.cpp)
target_link_libraries(camera_rotate_180_test PRIVATE auto_aim io tools ${OpenCV_LIBS} Threads::Threads)
target_compile_definitions(camera_rotate_180_test PRIVATE YC_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
yc_enable_warnings(camera_rotate_180_test)

add_executable(detector_video_test tests/detector_video_test.cpp)
target_link_libraries(detector_video_test PRIVATE auto_aim tools ${OpenCV_LIBS} Threads::Threads)
yc_enable_warnings(detector_video_test)

add_executable(yolo_obb_test tests/yolo_obb_test.cpp)
target_link_libraries(yolo_obb_test PRIVATE auto_aim tools ${OpenCV_LIBS} Threads::Threads)
yc_enable_warnings(yolo_obb_test)

add_executable(wdu_sentry_link_test tests/wdu_sentry_link_test.cpp)
target_link_libraries(wdu_sentry_link_test PRIVATE io tools ${OpenCV_LIBS} Threads::Threads)
yc_enable_warnings(wdu_sentry_link_test)

add_executable(fire_controller_test tests/fire_controller_test.cpp)
target_link_libraries(fire_controller_test PRIVATE auto_aim io tools ${OpenCV_LIBS} Threads::Threads)
yc_enable_warnings(fire_controller_test)

add_executable(aim_debug_test tests/aim_debug_test.cpp)
target_link_libraries(aim_debug_test PRIVATE auto_aim io tools ${OpenCV_LIBS} Threads::Threads)
target_compile_definitions(aim_debug_test PRIVATE YC_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
yc_enable_warnings(aim_debug_test)

add_executable(aim_view_overlay_test tests/aim_view_overlay_test.cpp)
target_link_libraries(aim_view_overlay_test PRIVATE aim_view auto_aim io tools ${OpenCV_LIBS} Threads::Threads)
target_compile_definitions(aim_view_overlay_test PRIVATE YC_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
yc_enable_warnings(aim_view_overlay_test)

add_test(NAME unit_test COMMAND unit_test)
add_test(NAME solver_pose_test COMMAND solver_pose_test)
add_test(NAME pipeline_test COMMAND pipeline_test)
add_test(NAME camera_rotate_180_test COMMAND camera_rotate_180_test)
add_test(NAME infantry_mock COMMAND infantry_main configs/infantry.yaml --frames=300 --log-level=warn)
add_test(NAME sentry_mock COMMAND sentry_main configs/sentry.yaml --frames=300 --log-level=warn)
add_test(NAME wdu_sentry_link_test COMMAND wdu_sentry_link_test)
add_test(NAME fire_controller_test COMMAND fire_controller_test)
add_test(NAME aim_debug_test COMMAND aim_debug_test)
add_test(NAME aim_view_overlay_test COMMAND aim_view_overlay_test)
add_test(NAME yolo_obb_test COMMAND yolo_obb_test)

set_tests_properties(unit_test PROPERTIES WORKING_DIRECTORY ${PROJECT_SOURCE_DIR} TIMEOUT 60)
set_tests_properties(solver_pose_test PROPERTIES WORKING_DIRECTORY ${PROJECT_SOURCE_DIR} TIMEOUT 60)
set_tests_properties(pipeline_test PROPERTIES WORKING_DIRECTORY ${PROJECT_SOURCE_DIR} TIMEOUT 60)
set_tests_properties(camera_rotate_180_test PROPERTIES WORKING_DIRECTORY ${PROJECT_SOURCE_DIR} TIMEOUT 60)
set_tests_properties(infantry_mock PROPERTIES WORKING_DIRECTORY ${PROJECT_SOURCE_DIR} TIMEOUT 60)
set_tests_properties(sentry_mock PROPERTIES WORKING_DIRECTORY ${PROJECT_SOURCE_DIR} TIMEOUT 60)
set_tests_properties(wdu_sentry_link_test PROPERTIES WORKING_DIRECTORY ${PROJECT_SOURCE_DIR} TIMEOUT 30)
set_tests_properties(fire_controller_test PROPERTIES WORKING_DIRECTORY ${PROJECT_SOURCE_DIR} TIMEOUT 60)
set_tests_properties(aim_debug_test PROPERTIES WORKING_DIRECTORY ${PROJECT_SOURCE_DIR} TIMEOUT 60)
set_tests_properties(aim_view_overlay_test PROPERTIES WORKING_DIRECTORY ${PROJECT_SOURCE_DIR} TIMEOUT 60)
set_tests_properties(yolo_obb_test PROPERTIES WORKING_DIRECTORY ${PROJECT_SOURCE_DIR} TIMEOUT 30)

add_executable(auto_aim_offline_test tests/auto_aim_offline_test.cpp)
target_link_libraries(auto_aim_offline_test PRIVATE aim_view auto_aim io tools ${OpenCV_LIBS} Threads::Threads)
yc_enable_warnings(auto_aim_offline_test)

add_executable(hybrid_roi_probe tests/hybrid_roi_probe.cpp)
target_link_libraries(hybrid_roi_probe PRIVATE auto_aim tools ${OpenCV_LIBS} Threads::Threads)
yc_enable_warnings(hybrid_roi_probe)

add_executable(camera_record_test tests/camera_record_test.cpp)
target_link_libraries(camera_record_test PRIVATE io tools ${OpenCV_LIBS} Threads::Threads)
yc_enable_warnings(camera_record_test)

# 标定采图：保存无损 PNG（交互按 s，或 --interval 定时抓拍）
add_executable(camera_snapshot_test tests/camera_snapshot_test.cpp)
target_link_libraries(camera_snapshot_test PRIVATE io tools ${OpenCV_LIBS} Threads::Threads)
yc_enable_warnings(camera_snapshot_test)

add_executable(visualize_video tests/visualize_video.cpp)
target_link_libraries(visualize_video PRIVATE auto_aim io tools ${OpenCV_LIBS} Threads::Threads)
yc_enable_warnings(visualize_video)
