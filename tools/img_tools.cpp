#include "tools/img_tools.hpp"

namespace tools
{
void draw_point(cv::Mat & img, const cv::Point & point, const cv::Scalar & color, int radius)
{
  cv::circle(img, point, radius, color, -1);
}

void draw_points(
  cv::Mat & img, const std::vector<cv::Point> & points, const cv::Scalar & color, int thickness)
{
  if (points.empty()) return;
  for (std::size_t i = 0; i < points.size(); ++i) {
    cv::line(img, points[i], points[(i + 1) % points.size()], color, thickness);
    cv::circle(img, points[i], thickness, color, -1);
  }
}

void draw_points(
  cv::Mat & img, const std::vector<cv::Point2f> & points, const cv::Scalar & color,
  int thickness)
{
  if (points.empty()) return;
  for (std::size_t i = 0; i < points.size(); ++i) {
    cv::line(img, points[i], points[(i + 1) % points.size()], color, thickness);
    cv::circle(img, points[i], thickness, color, -1);
  }
}

void draw_text(
  cv::Mat & img, const std::string & text, const cv::Point & point, const cv::Scalar & color,
  double font_scale, int thickness)
{
  cv::putText(
    img, text, point, cv::FONT_HERSHEY_SIMPLEX, font_scale, color, thickness, cv::LINE_AA);
}
}  // namespace tools
