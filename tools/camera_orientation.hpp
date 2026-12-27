// tools/camera_orientation.hpp — 相机倒置安装（rotate_180）辅助
//
// 约定（详见 README「相机倒置安装（camera.rotate_180）」）：
//   - camera.rotate_180: true 表示相机物理上倒置，采集到的原始帧上下左右颠倒；
//     io::Camera 在入队前把原始帧旋转 180°，检测/显示/录像/采图看到的都是正立画面。
//   - transform.camera_matrix / distort_coeffs 对应当前送入算法的画面：
//     rotate_180=true 时必须填旋转 180° 后的内参/畸变。本文件提供 180° 换算：
//     主点镜像到 (W-1-cx, H-1-cy)、切向 p1/p2 取反，fx/fy/k1/k2/k3 不变；
//     该换算做两次会回到原值，便于切回正装或校验配置。
//   - transform.R_camera2gimbal / t_camera2gimbal 对应旋转后（正立画面）相机系；
//     相机倒置安装并用 rotate_180 把画面转回正立时，等效相机系与正装一致。
#ifndef TOOLS__CAMERA_ORIENTATION_HPP
#define TOOLS__CAMERA_ORIENTATION_HPP

#include <opencv2/core.hpp>

#include <vector>

namespace tools
{
// 原地把图像旋转 180°（等价于上下翻转 + 左右翻转）。
void rotate_image_180(cv::Mat & img);

// 把“原始画面”的相机内参换算为“旋转 180° 后画面”的等效内参：
//   fx/fy 不变；cx' = (W-1)-cx，cy' = (H-1)-cy。
// width/height 是画面实际尺寸（与标定分辨率一致）。该变换是自反的。
cv::Matx33d rotated_180_camera_matrix(
  const cv::Matx33d & camera_matrix, int width, int height);

// 把“原始画面”的畸变系数换算为“旋转 180° 后画面”的等效值：
// OpenCV 顺序 [k1, k2, p1, p2, k3, k4, k5, k6]：径向项不变，切向 p1/p2 取反。
// 该变换是自反的；系数少于 4 个（没有切向项）时原样返回。
// 仅支持标准/有理模型（4/5/8 个系数）；12/14 系数（tilt/thin-prism）需额外换算，
// 传入时显式抛 std::invalid_argument，避免静默算错。
std::vector<double> rotated_180_distort_coeffs(const std::vector<double> & distort_coeffs);
}  // namespace tools

#endif  // TOOLS__CAMERA_ORIENTATION_HPP
