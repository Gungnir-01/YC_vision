add_library(tools STATIC
  version.cpp
  yaml.cpp
  logger.cpp
  math_tools.cpp
  extended_kalman_filter.cpp
  trajectory.cpp
  atmosphere.cpp
  crc.cpp
  img_tools.cpp
  exiter.cpp
)

target_include_directories(tools PUBLIC ${PROJECT_SOURCE_DIR})
target_link_libraries(tools PUBLIC ${OpenCV_LIBS} Threads::Threads)
yc_enable_warnings(tools)
