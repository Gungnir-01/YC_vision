// io/hikrobot_camera.hpp — 海康机器人 USB3.0 工业相机（MVS SDK）
//
// 生命周期（由 io::Camera 的采集线程调用）：
//   构造 -> 枚举/打开相机 -> 设置参数 -> StartGrabbing
//   循环 read() -> GetImageBuffer -> BayerRG8 -> BGR -> FreeImageBuffer
//   析构 -> StopGrabbing -> CloseDevice -> DestroyHandle
//
// 线程安全：read() 只会在一个采集线程里被调用；析构发生在采集线程 join 之后。
// 时间戳：目前是“取到帧后”的 steady_clock，不是曝光开始时刻（P1 改进项）。
#ifndef IO__HIKROBOT_CAMERA_HPP
#define IO__HIKROBOT_CAMERA_HPP

#include <chrono>
#include <string>

#include "io/camera.hpp"

namespace io
{
// 适配机型：MV-CS016-10UC（IMX273, 1440x1080, BayerRG8）
// 依赖海康 MVS SDK；编译时由 CMake 检测并定义 YC_HAS_MVS。
class HikrobotCamera : public CameraBase
{
public:
  explicit HikrobotCamera(const std::string & config_path);
  ~HikrobotCamera() override;

  bool read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) override;

private:
  void open_device();
  void close_device();

  void * handle_ = nullptr;   // MVS 设备句柄，避免在头文件暴露 MvCameraControl.h
  bool opened_ = false;
  bool grabbing_ = false;
  int failures_ = 0;
  bool warned_unsupported_ = false;

  int width_ = 1440;
  int height_ = 1080;
  double fps_ = 120.0;
  double exposure_us_ = 2000.0;
  double gain_db_ = 0.0;
  int device_index_ = 0;
  int timeout_ms_ = 1000;
  int image_node_num_ = 4;
  std::string serial_number_;
  std::string pixel_format_ = "BayerRG8";
  std::string model_name_;
};
}  // namespace io

#endif  // IO__HIKROBOT_CAMERA_HPP
