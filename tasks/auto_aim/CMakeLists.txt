add_library(auto_aim STATIC
  armor.cpp
  classifier.cpp
  detector.cpp
  detector_backend.hpp
  traditional_detector.cpp
  yolo_detector.cpp
  yolo_obb.cpp
  transform.cpp
  solver.cpp
  target.cpp
  tracker.cpp
  aimer.cpp
  projection.cpp
  fire_controller.cpp
)

target_include_directories(auto_aim PUBLIC ${PROJECT_SOURCE_DIR})
target_link_libraries(auto_aim PUBLIC tools ${OpenCV_LIBS})
if(YC_WITH_OPENVINO)
  target_compile_definitions(auto_aim PRIVATE YC_WITH_OPENVINO)
  target_link_libraries(auto_aim PUBLIC openvino::runtime)
endif()
yc_enable_warnings(auto_aim)
