// io/usb_camera.hpp — OpenCV V4L2 USB 相机后端
#ifndef IO__USB_CAMERA_HPP
#define IO__USB_CAMERA_HPP

#include <opencv2/videoio.hpp>

#include <string>

#include "io/camera.hpp"

namespace io
{
class UsbCamera : public CameraBase
{
public:
  explicit UsbCamera(const std::string & config_path);
  ~UsbCamera() override;

  bool read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) override;

private:
  void open(const std::string & device);

  cv::VideoCapture capture_;
  bool opened_ = false;
  int width_ = 1440;
  int height_ = 1080;
  double fps_ = 120.0;
  double exposure_ = -1.0;
  double gain_ = -1.0;
  bool auto_exposure_ = false;
};
}  // namespace io

#endif  // IO__USB_CAMERA_HPP
