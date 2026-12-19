// io/winbridge_camera.hpp — 通过 TCP 从 Windows 侧 MVS 取图服务接收原始 Bayer 帧。
//
// 适用场景：WSL2 用 usbipd 转发 USB3 Vision 相机时，U3V 命令通道在
// 虚拟 USB 总线上超时（见 docs/WSL相机桥接.md 与 usbipd-win #699）。
// 此时把“取图”留在 Windows 原生 MVS，WSL 仍作为算法上位机：
//
//   Windows MVS SDK -> tools/wsl_camera_bridge/win_camera_feed.py
//        └─ TCP(127.0.0.1:5720, WSL2 localhost forwarding) ─┐
//                                                           ▼
//   WSL: io::WinBridgeCamera (本文件) -> Camera -> 检测/解算/跟踪
//
// 协议：36 字节小端头 + 原始像素负载
//   "YCCM" | version(u32) | frame_id(u32) | width(u32) | height(u32)
//   | pixel_type(u32) | payload_len(u32) | timestamp_ns(u64)
#ifndef IO__WINBRIDGE_CAMERA_HPP
#define IO__WINBRIDGE_CAMERA_HPP

#include <cstdint>
#include <string>
#include <vector>

#include "io/camera.hpp"

namespace io
{
class WinBridgeCamera : public CameraBase
{
public:
  explicit WinBridgeCamera(const std::string & config_path);
  ~WinBridgeCamera() override;

  bool read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) override;

private:
  bool accept_client(int timeout_ms);
  void close_client();
  bool recv_exact(std::uint8_t * data, std::size_t size, int timeout_ms);
  int wait_readable(int fd, int timeout_ms) const;

  int listen_fd_ = -1;
  int client_fd_ = -1;
  int port_ = 5720;
  int width_ = 1440;
  int height_ = 1080;
  int timeout_ms_ = 1000;
  std::uint32_t pixel_type_ = 0;
  int bayer_code_ = -1;
  bool logged_first_frame_ = false;
  std::vector<std::uint8_t> buffer_;
};
}  // namespace io

#endif  // IO__WINBRIDGE_CAMERA_HPP
