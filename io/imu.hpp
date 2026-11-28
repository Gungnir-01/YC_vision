// io/imu.hpp — IMU 抽象：Mock 与达妙 DM IMU
#ifndef IO__IMU_HPP
#define IO__IMU_HPP

#include <chrono>
#include <memory>
#include <string>

#include "tools/math_tools.hpp"

namespace io
{
class ImuBase
{
public:
  virtual ~ImuBase() = default;

  // 返回 body -> world 的四元数；实现必须内部完成时间插值，且不阻塞主循环
  virtual tools::Quaterniond imu_at(std::chrono::steady_clock::time_point timestamp) = 0;
};

class Imu
{
public:
  explicit Imu(const std::string & config_path);
  ~Imu();

  Imu(const Imu &) = delete;
  Imu & operator=(const Imu &) = delete;

  tools::Quaterniond imu_at(std::chrono::steady_clock::time_point timestamp);

private:
  std::unique_ptr<ImuBase> imu_;
};
}  // namespace io

#endif  // IO__IMU_HPP
