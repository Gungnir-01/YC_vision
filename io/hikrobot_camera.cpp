#include "io/hikrobot_camera.hpp"

#include <opencv2/imgproc.hpp>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "tools/logger.hpp"
#include "tools/yaml.hpp"

#ifdef YC_HAS_MVS
#include "MvCameraControl.h"
#endif

// ============================================================================
// HikrobotCamera：海康 MV-CS016-10UC（USB3 Vision）MVS SDK 后端
//
// 这个文件只做三件事：
//   1. 枚举/打开相机，把相机参数设成视觉算法需要的固定值；
//   2. 从 MVS 取一帧 BayerRG8，转成 OpenCV 的 BGR cv::Mat；
//   3. 把帧交给 Camera 采集线程，主循环不直接碰 SDK。
//
// 关键约定：
//   - 相机原生输出 BayerRG8（1440x1080，8 bit/像素），比 BGR8 省 3 倍 USB3 带宽；
//   - 相机端关闭自动曝光/自动增益/自动白平衡，保证阈值和颜色判断稳定；
//   - 时间戳目前用主机 steady_clock 取图完成时刻，不是曝光开始时刻；
//   - 真实曝光时间/触发时序的精度提升见 docs/待改进与精度提升.md。
//
// 没有 YC_HAS_MVS 时（CMake 没找到 SDK），本文件只保留一个“明确报错”的桩，
// 这样 Mock/USB 相机和不接相机的开发机仍能正常编译。
// ============================================================================

namespace io
{
#ifdef YC_HAS_MVS
namespace
{
std::string bytes_to_string(const unsigned char * data, std::size_t max_length)
{
  std::size_t length = 0;
  while (length < max_length && data[length] != 0) ++length;
  return std::string(reinterpret_cast<const char *>(data), length);
}

[[noreturn]] void throw_mvs_error(const std::string & operation, int ret)
{
  throw std::runtime_error(operation + " failed, MVS error code=" + std::to_string(ret));
}

void require_mvs(int ret, const std::string & operation)
{
  if (ret != MV_OK) throw_mvs_error(operation, ret);
}

int get_int(void * handle, const char * key, int fallback, bool warn = true)
{
  MVCC_INTVALUE_EX value{};
  const int ret = MV_CC_GetIntValueEx(handle, key, &value);
  if (ret != MV_OK) {
    if (warn) tools::logger()->warn("[Hikrobot] get {} failed: {}", key, ret);
    return fallback;
  }
  return static_cast<int>(value.nCurValue);
}

double get_float(void * handle, const char * key, double fallback, bool warn = true)
{
  MVCC_FLOATVALUE value{};
  const int ret = MV_CC_GetFloatValue(handle, key, &value);
  if (ret != MV_OK) {
    if (warn) tools::logger()->warn("[Hikrobot] get {} failed: {}", key, ret);
    return fallback;
  }
  return value.fCurValue;
}

void set_enum_string(
  void * handle, const char * key, const char * value, bool required = true)
{
  const int ret = MV_CC_SetEnumValueByString(handle, key, value);
  if (ret != MV_OK) {
    if (required) throw_mvs_error(std::string("set ") + key + "=" + value, ret);
    tools::logger()->warn("[Hikrobot] set {}={} failed: {}", key, value, ret);
  }
}

void set_bool(void * handle, const char * key, bool value, bool required = false)
{
  const int ret = MV_CC_SetBoolValue(handle, key, value);
  if (ret != MV_OK) {
    if (required) throw_mvs_error(std::string("set ") + key, ret);
    tools::logger()->warn("[Hikrobot] set {}={} failed: {}", key, value, ret);
  }
}

bool get_bool(void * handle, const char * key, bool fallback)
{
  bool value = fallback;
  const int ret = MV_CC_GetBoolValue(handle, key, &value);
  if (ret != MV_OK) {
    tools::logger()->warn("[Hikrobot] get {} failed: {}", key, ret);
    return fallback;
  }
  return value;
}

void set_float(void * handle, const char * key, double value, bool required = true)
{
  const int ret = MV_CC_SetFloatValue(handle, key, static_cast<float>(value));
  if (ret != MV_OK) {
    if (required) throw_mvs_error(std::string("set ") + key, ret);
    tools::logger()->warn("[Hikrobot] set {}={} failed: {}", key, value, ret);
  }
}

void set_int(void * handle, const char * key, std::int64_t value, bool required = true)
{
  const int ret = MV_CC_SetIntValueEx(handle, key, value);
  if (ret != MV_OK) {
    if (required) throw_mvs_error(std::string("set ") + key, ret);
    tools::logger()->warn("[Hikrobot] set {}={} failed: {}", key, value, ret);
  }
}

int bayer_to_bgr_code(MvGvspPixelType pixel_type)
{
  // 注意 OpenCV 的 2BGR 命名与 Hikrobot/MVS 的 Bayer 命名是“反”的：
  //   OpenCV COLOR_BayerBG2BGR 对应 RGGB，COLOR_BayerRG2BGR 对应 BGGR
  //   （见 opencv2/imgproc.hpp 中的注释）。
  // MV-CS016-10UC 返回 PixelType_Gvsp_BayerRG8（RGGB），应使用
  // COLOR_BayerBG2BGR；否则 R/B 通道会互换，蓝色灯条会显示成红色。
  switch (pixel_type) {
    case PixelType_Gvsp_BayerRG8:  // RGGB
      return cv::COLOR_BayerBG2BGR;
    case PixelType_Gvsp_BayerGR8:  // GRBG
      return cv::COLOR_BayerGB2BGR;
    case PixelType_Gvsp_BayerGB8:  // GBRG
      return cv::COLOR_BayerGR2BGR;
    case PixelType_Gvsp_BayerBG8:  // BGGR
      return cv::COLOR_BayerRG2BGR;
    default:
      return -1;
  }
}
}  // namespace

HikrobotCamera::HikrobotCamera(const std::string & config_path)
{
  const auto yaml = tools::load(config_path);
  const auto camera = yaml["camera"];
  const auto hik = camera["hikrobot"];

  width_ = tools::read<int>(hik, "width", 1440);
  height_ = tools::read<int>(hik, "height", 1080);
  fps_ = tools::read<double>(hik, "fps", 120.0);
  const double exposure_ms = tools::read<double>(camera, "exposure_ms", 2.0);
  exposure_us_ = tools::read<double>(hik, "exposure_us", exposure_ms * 1000.0);
  gain_db_ = tools::read<double>(hik, "gain_db", 0.0);
  device_index_ = tools::read<int>(hik, "device_index", 0);
  timeout_ms_ = tools::read<int>(hik, "timeout_ms", 1000);
  image_node_num_ = tools::read<int>(hik, "image_node_num", 4);
  serial_number_ = tools::read<std::string>(hik, "serial_number", "");
  pixel_format_ = tools::read<std::string>(hik, "pixel_format", "BayerRG8");

  if (width_ < 64) width_ = 1440;
  if (height_ < 64) height_ = 1080;
  if (fps_ < 1.0) fps_ = 120.0;
  if (exposure_us_ < 1.0) exposure_us_ = 1000.0;
  if (timeout_ms_ < 100) timeout_ms_ = 1000;
  if (image_node_num_ < 1) image_node_num_ = 1;

  open_device();
}

HikrobotCamera::~HikrobotCamera() { close_device(); }

void HikrobotCamera::open_device()
{
  // MV_CC_GetSDKVersion() 的格式是 0xAABBCCDD，例如 0x04010202 = 4.1.2.2。
  // 现场排查“装的是哪版 MVS / 和现场是否一致”时，先看这行日志。
  const unsigned int sdk_version = MV_CC_GetSDKVersion();
  tools::logger()->info(
    "[Hikrobot] MVS SDK version {}.{}.{}.{}", (sdk_version >> 24) & 0xFF,
    (sdk_version >> 16) & 0xFF, (sdk_version >> 8) & 0xFF, sdk_version & 0xFF);

  // 只枚举 USB3 Vision 设备。MV_USB_DEVICE 包含 USB3/USB2；CS016 必须走 USB3 口。
  // 多相机时优先用 serial_number 选择，device_index 只适合单相机或顺序稳定场景。
  MV_CC_DEVICE_INFO_LIST device_list{};
  const int enum_ret = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
  if (enum_ret != MV_OK) {
    throw std::runtime_error(
      "[Hikrobot] MV_CC_EnumDevices failed, MVS error code=" + std::to_string(enum_ret) +
      "。请确认 MVS Linux SDK 安装完整、LD_LIBRARY_PATH 指向 /opt/MVS/lib/64，"
      "并检查相机 USB3/供电/权限。");
  }

  if (device_list.nDeviceNum == 0) {
    throw std::runtime_error(
      "[Hikrobot] 未发现 USB3 相机。检查 USB3 线、供电、udev/权限；"
      "确认相机直连上位机 USB3 口且未被 MVS 客户端占用。");
  }

  tools::logger()->info("[Hikrobot] found {} USB device(s)", device_list.nDeviceNum);
  const MV_CC_DEVICE_INFO * selected = nullptr;

  for (unsigned int i = 0; i < device_list.nDeviceNum; ++i) {
    const MV_CC_DEVICE_INFO * info = device_list.pDeviceInfo[i];
    if (info == nullptr) continue;
    const auto & usb = info->SpecialInfo.stUsb3VInfo;
    const std::string model = bytes_to_string(usb.chModelName, INFO_MAX_BUFFER_SIZE);
    const std::string serial = bytes_to_string(usb.chSerialNumber, INFO_MAX_BUFFER_SIZE);
    tools::logger()->info("[Hikrobot] device[{}] model='{}' serial='{}'", i, model, serial);

    if (!serial_number_.empty()) {
      if (serial == serial_number_) selected = info;
    } else if (static_cast<int>(i) == device_index_) {
      selected = info;
    }

    if (selected == info) model_name_ = model;
  }

  if (selected == nullptr) {
    if (serial_number_.empty()) {
      throw std::runtime_error(
        "[Hikrobot] device_index=" + std::to_string(device_index_) +
        " 超出枚举数量；请修改 camera.hikrobot.device_index 或 serial_number");
    }
    throw std::runtime_error("[Hikrobot] 未找到序列号: " + serial_number_);
  }

  const int create_ret = MV_CC_CreateHandle(&handle_, selected);
  if (create_ret != MV_OK) {
    handle_ = nullptr;
    throw_mvs_error("MV_CC_CreateHandle", create_ret);
  }

  const int open_ret = MV_CC_OpenDevice(handle_);
  if (open_ret != MV_OK) {
    MV_CC_DestroyHandle(handle_);
    handle_ = nullptr;
    throw_mvs_error("MV_CC_OpenDevice (检查相机是否被 MVS 客户端占用)", open_ret);
  }
  opened_ = true;

  try {
    // 设置顺序是有讲究的：
    //   1. 先关触发、设连续采集，避免相机停在触发等待状态；
    //   2. 先设 PixelFormat，再设 ROI；某些相机切格式后 ROI 会回到默认；
    //   3. 先关自动曝光/增益/白平衡，再写固定值，否则自动算法会把值改回去；
    //   4. 帧率限制放在最后，StartGrabbing 之前。
    set_enum_string(handle_, "TriggerMode", "Off");          // 自由运行，不用硬触发
    set_enum_string(handle_, "AcquisitionMode", "Continuous");
    set_enum_string(handle_, "PixelFormat", pixel_format_.c_str());

    set_int(handle_, "OffsetX", 0, false);                   // ROI 从左上角开始
    set_int(handle_, "OffsetY", 0, false);
    set_int(handle_, "Width", width_);
    set_int(handle_, "Height", height_);

    // 比赛必须锁曝光/增益：自动曝光会让二值化阈值和灯条颜色漂移。
    set_enum_string(handle_, "ExposureAuto", "Off");
    set_float(handle_, "ExposureTime", exposure_us_);        // 单位：微秒
    set_enum_string(handle_, "GainAuto", "Off", false);
    set_float(handle_, "Gain", gain_db_, false);             // 单位：dB
    set_enum_string(handle_, "BalanceWhiteAuto", "Off", false);
    // 不要用相机硬件 ReverseX/ReverseY 做倒置补偿：BayerRG8 下硬件翻转可能改变
    // Bayer 相位，导致 R/B 通道互换；相机倒置统一由 io::Camera 按 camera.rotate_180
    // 做软件旋转（在 Bayer 转 BGR 之后进行，颜色和坐标都更可控）。
    set_bool(handle_, "ReverseX", false, false);
    set_bool(handle_, "ReverseY", false, false);
    // 读回确认：若相机持久化保存过 ReverseX/Y=true 或写入失败，会与软件 rotate_180
    // 叠加成“双翻转”，Bayer 相位/颜色也可能异常。这里读回并显式告警。
    const bool hardware_reverse_x = get_bool(handle_, "ReverseX", false);
    const bool hardware_reverse_y = get_bool(handle_, "ReverseY", false);
    if (hardware_reverse_x || hardware_reverse_y) {
      tools::logger()->warn(
        "[Hikrobot] hardware ReverseX={} ReverseY={} still enabled; camera.rotate_180 is applied "
        "in software, keep both false (hardware reverse may also swap Bayer R/B)",
        hardware_reverse_x, hardware_reverse_y);
    }

    // 限制帧率可以降低 USB3 带宽和 CPU；设不上时只告警，相机可能仍按最高帧率输出。
    set_bool(handle_, "AcquisitionFrameRateEnable", true, false);
    set_float(handle_, "AcquisitionFrameRate", fps_, false);

    // SDK 内部缓存节点：主循环偶尔慢一拍时不至于立刻丢帧；
    // 真正的“丢旧留新”在 io::Camera 的容量 2 队列里完成。
    if (MV_CC_SetImageNodeNum(handle_, static_cast<unsigned int>(image_node_num_)) != MV_OK) {
      tools::logger()->warn("[Hikrobot] MV_CC_SetImageNodeNum({}) failed", image_node_num_);
    }

    require_mvs(MV_CC_StartGrabbing(handle_), "MV_CC_StartGrabbing");
    grabbing_ = true;
  } catch (...) {
    // 任何一步失败都回滚：StopGrabbing/CloseDevice/DestroyHandle，避免句柄泄漏。
    close_device();
    throw;
  }

  width_ = get_int(handle_, "Width", width_);
  height_ = get_int(handle_, "Height", height_);
  const double actual_exposure = get_float(handle_, "ExposureTime", exposure_us_);
  const double actual_gain = get_float(handle_, "Gain", gain_db_);
  const double actual_fps = get_float(handle_, "AcquisitionFrameRate", fps_, false);

  tools::logger()->info(
    "[Hikrobot] opened model='{}' serial='{}' {}x{} format={} exposure={:.0f} us gain={:.1f} dB "
    "fps={:.1f}",
    model_name_, serial_number_.empty() ? "(auto)" : serial_number_, width_, height_,
    pixel_format_, actual_exposure, actual_gain, actual_fps);
}

void HikrobotCamera::close_device()
{
  if (handle_ == nullptr) return;

  if (grabbing_) {
    const int ret = MV_CC_StopGrabbing(handle_);
    if (ret != MV_OK) tools::logger()->warn("[Hikrobot] MV_CC_StopGrabbing failed: {}", ret);
    grabbing_ = false;
  }

  if (opened_) {
    const int ret = MV_CC_CloseDevice(handle_);
    if (ret != MV_OK) tools::logger()->warn("[Hikrobot] MV_CC_CloseDevice failed: {}", ret);
    opened_ = false;
  }

  const int ret = MV_CC_DestroyHandle(handle_);
  if (ret != MV_OK) tools::logger()->warn("[Hikrobot] MV_CC_DestroyHandle failed: {}", ret);
  handle_ = nullptr;
}

bool HikrobotCamera::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  if (!opened_ || !grabbing_ || handle_ == nullptr) return false;

  // MV_CC_GetImageBuffer 从 SDK 内部缓存取一帧，成功时必须配对调用
  // MV_CC_FreeImageBuffer；否则缓存节点很快耗尽，表现为“取几帧后卡死”。
  MV_FRAME_OUT frame{};
  const int ret = MV_CC_GetImageBuffer(handle_, &frame, static_cast<unsigned int>(timeout_ms_));
  if (ret != MV_OK) {
    ++failures_;
    if (failures_ == 1 || failures_ % 100 == 0) {
      tools::logger()->warn("[Hikrobot] MV_CC_GetImageBuffer failed: {} ({} times)", ret, failures_);
    }
    return false;
  }
  failures_ = 0;

  const unsigned int width =
    frame.stFrameInfo.nExtendWidth > 0 ? frame.stFrameInfo.nExtendWidth : frame.stFrameInfo.nWidth;
  const unsigned int height =
    frame.stFrameInfo.nExtendHeight > 0 ? frame.stFrameInfo.nExtendHeight : frame.stFrameInfo.nHeight;
  const auto pixel_type = frame.stFrameInfo.enPixelType;

  // ========================================================================
  // 像素格式转换
  //   BayerRG8/BayerGR8/BayerGB8/BayerBG8 -> cv::cvtColor -> BGR
  //   Mono8 -> GRAY2BGR
  //   BGR8/RGB8 -> 直接/换通道
  // 注意：cv::Mat 只是包裹 SDK 的 pBufAddr，不做拷贝；cvtColor 完成前不能
  // 调 FreeImageBuffer，否则会读已释放内存。
  // ========================================================================
  bool converted = false;
  cv::Mat bgr;

  const bool is_bgr =
    pixel_type == PixelType_Gvsp_BGR8_Packed || pixel_type == PixelType_Gvsp_RGB8_Packed;
  const int channels = is_bgr ? 3 : 1;
  const std::size_t expected_bytes =
    static_cast<std::size_t>(width) * static_cast<std::size_t>(height) *
    static_cast<std::size_t>(channels);

  if (frame.pBufAddr == nullptr || frame.stFrameInfo.nFrameLen < expected_bytes) {
    tools::logger()->warn(
      "[Hikrobot] invalid frame: buffer={}, frameLen={}, expected>={}",
      static_cast<bool>(frame.pBufAddr), frame.stFrameInfo.nFrameLen, expected_bytes);
  } else {
    try {
      const cv::Mat raw(static_cast<int>(height), static_cast<int>(width), CV_8UC(channels),
                        frame.pBufAddr);
      const int bayer_code = bayer_to_bgr_code(pixel_type);

      if (bayer_code >= 0) {
        cv::cvtColor(raw, bgr, bayer_code);
        converted = true;
      } else if (pixel_type == PixelType_Gvsp_Mono8) {
        cv::cvtColor(raw, bgr, cv::COLOR_GRAY2BGR);
        converted = true;
      } else if (pixel_type == PixelType_Gvsp_BGR8_Packed) {
        raw.copyTo(bgr);
        converted = true;
      } else if (pixel_type == PixelType_Gvsp_RGB8_Packed) {
        cv::cvtColor(raw, bgr, cv::COLOR_RGB2BGR);
        converted = true;
      } else if (!warned_unsupported_) {
        warned_unsupported_ = true;
        tools::logger()->warn(
          "[Hikrobot] unsupported pixel type {}; set camera.hikrobot.pixel_format to BayerRG8",
          static_cast<int>(pixel_type));
      }
    } catch (const cv::Exception & e) {
      tools::logger()->warn("[Hikrobot] pixel conversion failed: {}", e.what());
    }
  }

  const int free_ret = MV_CC_FreeImageBuffer(handle_, &frame);
  if (free_ret != MV_OK) {
    tools::logger()->warn("[Hikrobot] MV_CC_FreeImageBuffer failed: {}", free_ret);
  }

  if (!converted) return false;

  img = bgr;
  timestamp = std::chrono::steady_clock::now();
  return true;
}

#else  // YC_HAS_MVS

HikrobotCamera::HikrobotCamera(const std::string & config_path)
{
  (void)config_path;
  throw std::runtime_error(
    "编译时未找到海康 MVS SDK（MvCameraControl.h/libMvCameraControl.so）。\n"
    "请安装海康机器人 MVS Linux SDK，然后重新配置：\n"
    "  cmake -S . -B build -DMVS_SDK_ROOT=/opt/MVS\n"
    "运行前设置：export LD_LIBRARY_PATH=/opt/MVS/lib/64:$LD_LIBRARY_PATH\n"
    "详见 README「海康 MV-CS016-10UC」一节。");
}

HikrobotCamera::~HikrobotCamera() = default;

bool HikrobotCamera::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  (void)img;
  (void)timestamp;
  return false;
}

#endif  // YC_HAS_MVS
}  // namespace io
