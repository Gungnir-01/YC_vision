#include "tasks/auto_aim/classifier.hpp"

namespace auto_aim
{
Color Classifier::color(const cv::Mat & bgr_img, const std::vector<cv::Point> & contour) const
{
  if (bgr_img.empty() || contour.empty()) return red;

  long long red_sum = 0;
  long long blue_sum = 0;

  for (const auto & point : contour) {
    if (point.x < 0 || point.y < 0 || point.x >= bgr_img.cols || point.y >= bgr_img.rows) continue;
    const auto & pixel = bgr_img.at<cv::Vec3b>(point);
    blue_sum += pixel[0];
    red_sum += pixel[2];
  }

  return blue_sum > red_sum ? blue : red;
}
}  // namespace auto_aim
