#include "io/usb_camera.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <stdexcept>

#include "tools/logger.hpp"
#include "tools/yaml.hpp"

namespace io
{
UsbCamera::UsbCamera(const std::string & config_path)
{
  const auto yaml = tools::load(config_path);
  const auto usb = yaml["camera"]["usb"];

  width_ = tools::read<int>(usb, "width", 1440);
  height_ = tools::read<int>(usb, "height", 1080);
  fps_ = tools::read<double>(usb, "fps", 120.0);
  exposure_ = tools::read<double>(usb, "exposure", -1.0);
  gain_ = tools::read<double>(usb, "gain", -1.0);
  auto_exposure_ = tools::read<bool>(usb, "auto_exposure", false);
  const std::string device = tools::read<std::string>(usb, "device", "/dev/video0");

  open(device);
}

UsbCamera::~UsbCamera()
{
  if (capture_.isOpened()) capture_.release();
}

void UsbCamera::open(const std::string & device)
{
  bool ok = false;
  bool numeric = !device.empty() &&
                 std::all_of(device.begin(), device.end(), [](unsigned char c) {
                   return std::isdigit(c) != 0;
                 });
  if (numeric) {
    ok = capture_.open(std::stoi(device), cv::CAP_V4L2);
  } else {
    ok = capture_.open(device, cv::CAP_V4L2);
  }

  if (!ok || !capture_.isOpened()) {
    tools::logger()->error(
      "[UsbCamera] failed to open '{}'；检查设备是否存在、用户是否在 video 组", device);
    opened_ = false;
    return;
  }

  capture_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
  capture_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
  capture_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
  capture_.set(cv::CAP_PROP_FPS, fps_);

  if (!auto_exposure_) {
    // V4L2: 1 = manual exposure mode, 3 = aperture priority auto
    capture_.set(cv::CAP_PROP_AUTO_EXPOSURE, 1);
    if (exposure_ >= 0.0) capture_.set(cv::CAP_PROP_EXPOSURE, exposure_);
  } else {
    capture_.set(cv::CAP_PROP_AUTO_EXPOSURE, 3);
  }
  if (gain_ >= 0.0) capture_.set(cv::CAP_PROP_GAIN, gain_);

  opened_ = true;
  tools::logger()->info(
    "[UsbCamera] opened {}: {}x{} @ {:.0f} fps (requested), exposure={:.0f}, gain={:.0f}, "
    "auto_exposure={}",
    device, static_cast<int>(capture_.get(cv::CAP_PROP_FRAME_WIDTH)),
    static_cast<int>(capture_.get(cv::CAP_PROP_FRAME_HEIGHT)),
    capture_.get(cv::CAP_PROP_FPS), capture_.get(cv::CAP_PROP_EXPOSURE),
    capture_.get(cv::CAP_PROP_GAIN), auto_exposure_);
}

bool UsbCamera::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  if (!opened_ || !capture_.isOpened()) return false;

  cv::Mat frame;
  if (!capture_.read(frame) || frame.empty()) return false;

  img = frame;
  timestamp = std::chrono::steady_clock::now();
  return true;
}
}  // namespace io
