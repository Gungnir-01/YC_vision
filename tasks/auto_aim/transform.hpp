// tasks/auto_aim/transform.hpp — 相机系 / 云台系 / 世界系变换
//
// 相机系 x右/y下/z前；云台系 x前/y左/z上；世界系 z上。
// 哨兵用 IMU 四元数 + R_gimbal2imubody 求 R_gimbal2world；
// 步兵用下位机 yaw/pitch 求 R_gimbal2world（无 IMU，无法补偿底盘旋转）。
#ifndef AUTO_AIM__TRANSFORM_HPP
#define AUTO_AIM__TRANSFORM_HPP

#include <opencv2/core.hpp>

#include <string>

#include "tools/math_tools.hpp"

namespace auto_aim
{
class Transform
{
public:
  explicit Transform(const std::string & config_path);

  // 哨兵：q 为 IMU body -> world
  void set_R_gimbal2world(const tools::Quaterniond & q);

  // 步兵：由下位机云台角度得到 world = 初始云台系
  // yaw 左正，pitch 下正
  void set_gimbal_angles(double yaw, double pitch);

  const cv::Matx33d & R_gimbal2world() const { return R_gimbal2world_; }
  const cv::Matx33d & R_camera2gimbal() const { return R_camera2gimbal_; }
  const cv::Vec3d & t_camera2gimbal() const { return t_camera2gimbal_; }

  cv::Vec3d camera2gimbal(const cv::Vec3d & xyz_in_camera) const;
  cv::Vec3d gimbal2world(const cv::Vec3d & xyz_in_gimbal) const;
  cv::Vec3d world2gimbal(const cv::Vec3d & xyz_in_world) const;
  cv::Vec3d world2camera(const cv::Vec3d & xyz_in_world) const;

  // 当前云台在世界系中的 yaw / pitch(下正) / roll
  cv::Vec3d ypr() const;

private:
  cv::Matx33d R_gimbal2imubody_ = cv::Matx33d::eye();
  cv::Matx33d R_camera2gimbal_ = cv::Matx33d::eye();
  cv::Vec3d t_camera2gimbal_{0.0, 0.0, 0.0};
  cv::Matx33d R_gimbal2world_ = cv::Matx33d::eye();
};
}  // namespace auto_aim

#endif  // AUTO_AIM__TRANSFORM_HPP
