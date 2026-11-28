#include "tasks/auto_aim/armor.hpp"

#include <algorithm>
#include <cmath>

namespace auto_aim
{
Lightbar::Lightbar(const cv::RotatedRect & rotated_rect, std::size_t id)
: id(id), rotated_rect(rotated_rect)
{
  // minAreaRect 给出 4 个角点，但顺序不保证；灯条是竖直细长矩形，
  // 按 y 排序后：前两个是上端两角，后两个是下端两角。
  std::vector<cv::Point2f> corners(4);
  rotated_rect.points(corners.data());
  std::sort(corners.begin(), corners.end(), [](const cv::Point2f & a, const cv::Point2f & b) {
    return a.y < b.y;
  });

  // 用上/下两角的中点作为灯条端点，比直接用 minAreaRect 角点更稳定；
  // 后续 PnP 的装甲板 4 角点就是左右灯条的 top/bottom。
  center = rotated_rect.center;
  top = (corners[0] + corners[1]) / 2.0f;
  bottom = (corners[2] + corners[3]) / 2.0f;
  top2bottom = bottom - top;

  points.push_back(top);
  points.push_back(bottom);

  // 宽取上端两点距离；长取 top->bottom；ratio 用于灯条几何过滤。
  // 灯条应接近竖直，所以 angle 接近 π/2，angle_error 接近 0。
  width = cv::norm(corners[0] - corners[1]);
  angle = std::atan2(top2bottom.y, top2bottom.x);
  angle_error = std::abs(angle - CV_PI / 2.0);
  length = cv::norm(top2bottom);
  ratio = width > 1e-6 ? length / width : 0.0;
}

Armor::Armor(const Lightbar & left, const Lightbar & right)
: color(left.color), left(left), right(right), duplicated(false)
{
  center = (left.center + right.center) / 2.0f;

  points.push_back(left.top);
  points.push_back(right.top);
  points.push_back(right.bottom);
  points.push_back(left.bottom);

  // 目标准装甲板几何：
  //   width      = 左右灯条中心距（图像 px）
  //   ratio      = width / 长灯条长度（越大越像大装甲板）
  //   side_ratio = 长灯条 / 短灯条（左右灯条应等长）
  //   roll       = 左右灯条中心连线的方向
  //   rectangular_error = 灯条方向与该连线法向的偏差；越接近 π/2 越像矩形。
  const cv::Point2f left2right = right.center - left.center;
  const double width = cv::norm(left2right);
  const double max_lightbar_length = std::max(left.length, right.length);
  const double min_lightbar_length = std::min(left.length, right.length);

  ratio = max_lightbar_length > 1e-6 ? width / max_lightbar_length : 0.0;
  side_ratio = min_lightbar_length > 1e-6 ? max_lightbar_length / min_lightbar_length : 1e9;

  const double roll = std::atan2(left2right.y, left2right.x);
  const double left_error = std::abs(left.angle - roll - CV_PI / 2.0);
  const double right_error = std::abs(right.angle - roll - CV_PI / 2.0);
  rectangular_error = std::max(left_error, right_error);
}
}  // namespace auto_aim
