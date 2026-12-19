#include "io/winbridge_camera.hpp"

#include <opencv2/imgproc.hpp>

#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdexcept>
#include <sys/select.h>
#include <sys/socket.h>
#include <tuple>
#include <unistd.h>

#include <algorithm>

#include "tools/logger.hpp"
#include "tools/yaml.hpp"

namespace io
{
namespace
{
constexpr std::size_t kHeaderSize = 36;
constexpr std::uint32_t kProtocolVersion = 1;
constexpr char kMagic[4] = {'Y', 'C', 'C', 'M'};

std::uint32_t read_u32_le(const std::uint8_t * p)
{
  return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
         (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
}

std::uint64_t read_u64_le(const std::uint8_t * p)
{
  return static_cast<std::uint64_t>(read_u32_le(p)) |
         (static_cast<std::uint64_t>(read_u32_le(p + 4)) << 32);
}

// 只接受 8-bit Bayer；MV-CS016-10UC 在 BayerRG8 下为 1 byte/pixel。
// 注意 OpenCV 的 2BGR 命名与 Hikrobot/MVS 的 Bayer 命名相反：
//   OpenCV COLOR_BayerBG2BGR = RGGB，COLOR_BayerRG2BGR = BGGR。
// 因此 MVS BayerRG8（RGGB）必须走 COLOR_BayerBG2BGR，否则蓝色灯条会变成红色。
std::pair<std::uint32_t, int> bayer_format(const std::string & pixel_format)
{
  if (pixel_format == "BayerRG8") return {0x01080009u, cv::COLOR_BayerBG2BGR};
  if (pixel_format == "BayerGR8") return {0x01080008u, cv::COLOR_BayerGB2BGR};
  if (pixel_format == "BayerGB8") return {0x0108000Au, cv::COLOR_BayerGR2BGR};
  if (pixel_format == "BayerBG8") return {0x0108000Bu, cv::COLOR_BayerRG2BGR};
  throw std::runtime_error(
    "camera.winbridge.pixel_format 仅支持 BayerRG8/BayerGR8/BayerGB8/BayerBG8，收到: " +
    pixel_format);
}
}  // namespace

WinBridgeCamera::WinBridgeCamera(const std::string & config_path)
{
  const auto yaml = tools::load(config_path);
  const auto wb = yaml["camera"]["winbridge"];

  port_ = tools::read<int>(wb, "port", 5720);
  width_ = tools::read<int>(wb, "width", 1440);
  height_ = tools::read<int>(wb, "height", 1080);
  timeout_ms_ = tools::read<int>(wb, "timeout_ms", 1000);
  const std::string pixel_format = tools::read<std::string>(wb, "pixel_format", "BayerRG8");

  if (port_ < 1 || port_ > 65535) {
    throw std::runtime_error("camera.winbridge.port 超出范围: " + std::to_string(port_));
  }
  if (width_ < 64 || height_ < 64) {
    throw std::runtime_error(
      "camera.winbridge 宽高非法: " + std::to_string(width_) + "x" + std::to_string(height_));
  }
  if (timeout_ms_ < 100) timeout_ms_ = 100;
  std::tie(pixel_type_, bayer_code_) = bayer_format(pixel_format);
  buffer_.resize(static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_));

  listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
  if (listen_fd_ < 0) {
    throw std::runtime_error(
      std::string("[WinBridge] socket() 失败: ") + std::strerror(errno));
  }

  int reuse = 1;
  ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(static_cast<std::uint16_t>(port_));

  if (::bind(listen_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
    const std::string err = std::strerror(errno);
    ::close(listen_fd_);
    listen_fd_ = -1;
    throw std::runtime_error(
      "[WinBridge] 监听端口 " + std::to_string(port_) + " 失败: " + err +
      "；请确认端口未被占用（或修改 camera.winbridge.port）");
  }
  if (::listen(listen_fd_, 1) < 0) {
    const std::string err = std::strerror(errno);
    ::close(listen_fd_);
    listen_fd_ = -1;
    throw std::runtime_error("[WinBridge] listen() 失败: " + err);
  }

  tools::logger()->info(
    "[WinBridge] listening on 0.0.0.0:{} ({}x{}, {}, timeout={}ms)；"
    "请在 Windows 侧运行 tools/wsl_camera_bridge/win_camera_feed.py（它连接 127.0.0.1:{}）",
    port_, width_, height_, pixel_format, timeout_ms_, port_);
}

WinBridgeCamera::~WinBridgeCamera()
{
  close_client();
  if (listen_fd_ >= 0) {
    ::close(listen_fd_);
    listen_fd_ = -1;
  }
}

int WinBridgeCamera::wait_readable(int fd, int timeout_ms) const
{
  fd_set read_fds;
  FD_ZERO(&read_fds);
  FD_SET(fd, &read_fds);

  timeval tv{};
  tv.tv_sec = timeout_ms / 1000;
  tv.tv_usec = (timeout_ms % 1000) * 1000;

  const int ret = ::select(fd + 1, &read_fds, nullptr, nullptr, &tv);
  if (ret < 0) return errno == EINTR ? 0 : -1;
  return ret;
}

bool WinBridgeCamera::accept_client(int timeout_ms)
{
  if (listen_fd_ < 0) return false;
  const int ready = wait_readable(listen_fd_, timeout_ms);
  if (ready <= 0) return false;

  sockaddr_in peer{};
  socklen_t peer_len = sizeof(peer);
  const int fd = ::accept(listen_fd_, reinterpret_cast<sockaddr *>(&peer), &peer_len);
  if (fd < 0) {
    if (errno != EINTR) {
      tools::logger()->warn("[WinBridge] accept() 失败: {}", std::strerror(errno));
    }
    return false;
  }

  int one = 1;
  ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  int rcvbuf = 16 * 1024 * 1024;
  ::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

  char ip[INET_ADDRSTRLEN] = {0};
  ::inet_ntop(AF_INET, &peer.sin_addr, ip, sizeof(ip));
  tools::logger()->info(
    "[WinBridge] Windows frame feed connected from {}:{}；开始接收 {}x{} {}",
    ip, ntohs(peer.sin_port), width_, height_,
    pixel_type_ == 0x01080009u ? "BayerRG8" : "Bayer");
  client_fd_ = fd;
  return true;
}

void WinBridgeCamera::close_client()
{
  if (client_fd_ >= 0) {
    ::close(client_fd_);
    client_fd_ = -1;
    tools::logger()->info("[WinBridge] frame feed disconnected; waiting for reconnect");
  }
}

bool WinBridgeCamera::recv_exact(std::uint8_t * data, std::size_t size, int timeout_ms)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  std::size_t received = 0;

  while (received < size) {
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
                             deadline - std::chrono::steady_clock::now())
                             .count();
    if (remaining <= 0) return false;
    const int ready = wait_readable(client_fd_, static_cast<int>(std::max<long long>(remaining, 1)));
    if (ready <= 0) return false;

    const ssize_t n = ::recv(client_fd_, data + received, size - received, 0);
    if (n == 0) return false;
    if (n < 0) {
      if (errno == EINTR) continue;
      tools::logger()->warn("[WinBridge] recv() 失败: {}", std::strerror(errno));
      return false;
    }
    received += static_cast<std::size_t>(n);
  }
  return true;
}

bool WinBridgeCamera::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  if (client_fd_ < 0 && !accept_client(timeout_ms_)) return false;

  std::uint8_t header[kHeaderSize];
  if (!recv_exact(header, sizeof(header), timeout_ms_)) {
    close_client();
    return false;
  }

  if (std::memcmp(header, kMagic, sizeof(kMagic)) != 0) {
    tools::logger()->warn("[WinBridge] 帧头 magic 不匹配，断开并等待 Windows 端重连");
    close_client();
    return false;
  }

  const std::uint32_t version = read_u32_le(header + 4);
  const std::uint32_t frame_id = read_u32_le(header + 8);
  const std::uint32_t width = read_u32_le(header + 12);
  const std::uint32_t height = read_u32_le(header + 16);
  const std::uint32_t pixel_type = read_u32_le(header + 20);
  const std::uint32_t payload_len = read_u32_le(header + 24);
  const std::uint64_t windows_ts_ns = read_u64_le(header + 28);

  if (version != kProtocolVersion) {
    tools::logger()->warn("[WinBridge] 协议版本不匹配: {} != {}", version, kProtocolVersion);
    close_client();
    return false;
  }
  if (width != static_cast<std::uint32_t>(width_) ||
      height != static_cast<std::uint32_t>(height_)) {
    tools::logger()->warn(
      "[WinBridge] 收到尺寸 {}x{} 与配置 {}x{} 不一致，请让 Windows 端与 YAML 对齐",
      width, height, width_, height_);
    close_client();
    return false;
  }
  if (pixel_type != pixel_type_ || payload_len != buffer_.size()) {
    tools::logger()->warn(
      "[WinBridge] 像素格式/长度不匹配: pixel_type=0x{:08X}, payload={}（期望 type=0x{:08X}, len={}）",
      pixel_type, payload_len, pixel_type_, buffer_.size());
    close_client();
    return false;
  }

  if (!recv_exact(buffer_.data(), buffer_.size(), timeout_ms_)) {
    close_client();
    return false;
  }

  const cv::Mat raw(height_, width_, CV_8UC1, buffer_.data());
  cv::cvtColor(raw, img, bayer_code_);
  timestamp = std::chrono::steady_clock::now();

  if (!logged_first_frame_) {
    logged_first_frame_ = true;
    tools::logger()->info(
      "[WinBridge] first frame received: id={}, {}x{}, {} bytes, Windows ts={} ns",
      frame_id, width, height, payload_len, windows_ts_ns);
  }
  return true;
}
}  // namespace io
