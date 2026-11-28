add_library(auto_aim STATIC
  armor.cpp
  classifier.cpp
  detector.cpp
  transform.cpp
  solver.cpp
  target.cpp
  tracker.cpp
  aimer.cpp
)

target_include_directories(auto_aim PUBLIC ${PROJECT_SOURCE_DIR})
target_link_libraries(auto_aim PUBLIC tools ${OpenCV_LIBS})
yc_enable_warnings(auto_aim)
