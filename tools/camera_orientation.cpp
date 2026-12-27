#include "tools/camera_orientation.hpp"

#include <stdexcept>

namespace tools
{
void rotate_image_180(cv::Mat & img)
{
  if (img.empty()) return;

  // 不直接原地 flip：先输出到临时 Mat，兼容 ROI/非连续内存，也避免调用方共享
  // 同一块图像数据时被意外改写。
  cv::Mat rotated;
  cv::flip(img, rotated, -1);
  img = rotated;
}

cv::Matx33d rotated_180_camera_matrix(
  const cv::Matx33d & camera_matrix, int width, int height)
{
  if (width <= 0 || height <= 0) {
    throw std::invalid_argument("rotated_180_camera_matrix requires positive image width/height");
  }

  cv::Matx33d rotated = camera_matrix;
  // cv::flip(..., -1) 把像素 (u, v) 映射到 (W-1-u, H-1-v)；
  // 等效相机系绕光轴转 180°（x'=-x, y'=-y, z'=z），因此主点镜像、fx/fy 不变。
  rotated(0, 2) = static_cast<double>(width - 1) - camera_matrix(0, 2);
  rotated(1, 2) = static_cast<double>(height - 1) - camera_matrix(1, 2);
  return rotated;
}

std::vector<double> rotated_180_distort_coeffs(const std::vector<double> & distort_coeffs)
{
  if (distort_coeffs.size() > 8) {
    // 12/14 系数还包含 tilt/thin-prism 项（s1..s4、tauX/tauY），其 180° 变换不只是
    // 取反 p1/p2；这里直接拒绝，避免给出看似可用实则偏掉的换算结果。
    throw std::invalid_argument(
      "rotated_180_distort_coeffs supports standard/rational models (<= 8 coefficients); "
      "tilt/thin-prism models need extra conversion");
  }

  std::vector<double> rotated = distort_coeffs;
  // OpenCV 畸变顺序：k1, k2, p1, p2, k3, k4, k5, k6。
  // 180° 旋转下径向项不变；切向项 p1/p2 随坐标轴反向而取反。
  if (rotated.size() >= 4) {
    rotated[2] = -rotated[2];
    rotated[3] = -rotated[3];
  }
  return rotated;
}
}  // namespace tools
