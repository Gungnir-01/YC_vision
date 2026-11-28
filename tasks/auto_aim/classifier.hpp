// tasks/auto_aim/classifier.hpp — 阶段一：只做红蓝颜色判断
#ifndef AUTO_AIM__CLASSIFIER_HPP
#define AUTO_AIM__CLASSIFIER_HPP

#include <opencv2/core.hpp>

#include <vector>

#include "tasks/auto_aim/armor.hpp"

namespace auto_aim
{
class Classifier
{
public:
  // 通过轮廓内 B/R 通道累加值判断灯条颜色。
  // 数字/兵种识别留到阶段二（tiny_resnet / YOLO），这里不造假实现。
  Color color(const cv::Mat & bgr_img, const std::vector<cv::Point> & contour) const;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__CLASSIFIER_HPP
