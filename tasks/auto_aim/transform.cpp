#include "tasks/auto_aim/transform.hpp"

#include <stdexcept>
#include <vector>

#include "tools/logger.hpp"
#include "tools/yaml.hpp"

// ============================================================================
// Transform：三个坐标系之间的桥
//
//   相机系 (Camera)  x右  y下  z前      —— OpenCV / solvePnP
//   云台系 (Gimbal)  x前  y左  z上      —— 目标相对云台
//   世界系 (World)   z上；原点=云台旋转中心/初始位置 —— EKF / 绝对角度
//
// 关键矩阵（都在 configs/transform.* 中）：
//   R_camera2gimbal, t_camera2gimbal : 外参，相机在云台上的安装位置/姿态
//   R_gimbal2imubody                : 云台到 IMU body 的安装矩阵（哨兵）
//
// 变换公式：
//   p_gimbal = R_camera2gimbal * p_camera + t_camera2gimbal
//   p_world  = R_gimbal2world  * p_gimbal
//   p_gimbal = R_gimbal2world^T * p_world
//   p_camera = R_camera2gimbal^T * (p_gimbal - t_camera2gimbal)
//
// 哨兵：R_gimbal2imubody^T * R_imubody2world * R_gimbal2imubody
// 步兵：Rz(yaw) * Ry(pitch_down)，没有 IMU，所以不能补偿底盘旋转。
// ============================================================================

namespace auto_aim
{
namespace
{
cv::Matx33d vector_to_matx33d(const std::vector<double> & values, const std::string & name)
{
  if (values.size() != 9) {
    throw std::runtime_error(name + " must contain 9 numbers");
  }
  return cv::Matx33d(
    values[0], values[1], values[2], values[3], values[4], values[5], values[6], values[7],
    values[8]);
}

cv::Vec3d vector_to_vec3d(const std::vector<double> & values, const std::string & name)
{
  if (values.size() != 3) {
    throw std::runtime_error(name + " must contain 3 numbers");
  }
  return cv::Vec3d(values[0], values[1], values[2]);
}
}  // namespace

Transform::Transform(const std::string & config_path)
{
  const auto yaml = tools::load(config_path);
  const auto transform = yaml["transform"];

  const std::vector<double> identity3 = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  const auto R_gimbal2imubody =
    tools::read<std::vector<double>>(transform, "R_gimbal2imubody", identity3);
  const auto R_camera2gimbal =
    tools::read<std::vector<double>>(transform, "R_camera2gimbal", identity3);
  const auto t_camera2gimbal =
    tools::read<std::vector<double>>(transform, "t_camera2gimbal", {0, 0, 0});

  // 配置里都是行优先展开的 3x3 矩阵：
  //   [r00,r01,r02, r10,r11,r12, r20,r21,r22]
  // 这些值必须来自标定/工装测量；单位阵只是占位，不能用于实车瞄准。
  R_gimbal2imubody_ = vector_to_matx33d(R_gimbal2imubody, "R_gimbal2imubody");
  R_camera2gimbal_ = vector_to_matx33d(R_camera2gimbal, "R_camera2gimbal");
  t_camera2gimbal_ = vector_to_vec3d(t_camera2gimbal, "t_camera2gimbal");

  tools::logger()->info("[Transform] calibration loaded");
}

void Transform::set_R_gimbal2world(const tools::Quaterniond & q)
{
  // 哨兵路径：q 是 IMU body -> world。
  // 先用安装矩阵把云台系转到 IMU body 系，在世界系里旋转，再转回云台系：
  //   R_gimbal2world = R_gimbal2imubody^T * R_imubody2world * R_gimbal2imubody
  // 如果 R_gimbal2imubody 填错，底盘旋转时目标世界坐标会“画圈”。
  const cv::Matx33d R_imubody2world = q.normalized().to_rotation_matrix();
  R_gimbal2world_ = R_gimbal2imubody_.t() * R_imubody2world * R_gimbal2imubody_;
}

void Transform::set_gimbal_angles(double yaw, double pitch)
{
  // 步兵路径：没有 IMU，只能把下位机反馈的云台角当成世界姿态。
  // 约定：yaw 左正、pitch 下正；roll 先忽略（步兵不参与 roll 补偿）。
  R_gimbal2world_ = tools::rotation_matrix(cv::Vec3d(yaw, pitch, 0.0));
}

cv::Vec3d Transform::camera2gimbal(const cv::Vec3d & xyz_in_camera) const
{
  // 先旋转到云台姿态，再平移：相机原点不在云台旋转中心时，t 不能漏。
  return R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;
}

cv::Vec3d Transform::gimbal2world(const cv::Vec3d & xyz_in_gimbal) const
{
  return R_gimbal2world_ * xyz_in_gimbal;
}

cv::Vec3d Transform::world2gimbal(const cv::Vec3d & xyz_in_world) const
{
  return R_gimbal2world_.t() * xyz_in_world;
}

cv::Vec3d Transform::world2camera(const cv::Vec3d & xyz_in_world) const
{
  // camera2gimbal 的逆变换：先去平移，再转回相机系。
  // 用途：重投影验证、离线调试、未来把世界系预测点画回图像。
  const cv::Vec3d xyz_in_gimbal = world2gimbal(xyz_in_world);
  return R_camera2gimbal_.t() * (xyz_in_gimbal - t_camera2gimbal_);
}

cv::Vec3d Transform::ypr() const { return tools::eulers(R_gimbal2world_); }
}  // namespace auto_aim
