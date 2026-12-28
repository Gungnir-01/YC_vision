// tasks/auto_aim/traditional_detector.hpp — 传统二值化装甲板检测后端
//
// 检测顺序：灰度/颜色通道 -> 阈值 -> 轮廓 -> 灯条几何/颜色 -> 左右配对 ->
//           装甲板几何 -> 大小板 -> 共用灯条去重。
#ifndef AUTO_AIM__TRADITIONAL_DETECTOR_HPP
#define AUTO_AIM__TRADITIONAL_DETECTOR_HPP

#include <list>
#include <string>

#include "tasks/auto_aim/classifier.hpp"
#include "tasks/auto_aim/detector_backend.hpp"

namespace auto_aim
{
class TraditionalDetector : public DetectorBackend
{
public:
  explicit TraditionalDetector(const std::string & config_path);

  std::list<Armor> detect(const cv::Mat & bgr_img, DetectionDebug * debug) override;
  std::string name() const override;

  // 分阶段接口（供 ROI/分簇离线探针和后续整车 ROI 复用）：
  // detect() == pair_lightbars(detect_lightbars(img))，原有行为不变。
  std::list<Lightbar> detect_lightbars(const cv::Mat & bgr_img, DetectionDebug * debug = nullptr) const;
  std::list<Armor> pair_lightbars(
    const std::list<Lightbar> & lightbars, DetectionDebug * debug = nullptr) const;

private:
  bool check_geometry(const Lightbar & lightbar) const;
  bool check_geometry(const Armor & armor) const;

  ArmorType get_type(const Armor & armor) const;

  Classifier classifier_;

  double threshold_ = 150.0;
  std::string threshold_channel_ = "gray";  // gray | enemy | blue | red | max
  double max_angle_error_ = 0.0;
  double min_lightbar_ratio_ = 1.5;
  double max_lightbar_ratio_ = 20.0;
  double min_lightbar_length_ = 8.0;
  double min_lightbar_area_ = 0.0;  // px^2，滤掉反光/装订环等小亮点

  double min_armor_ratio_ = 1.0;
  double max_armor_ratio_ = 5.0;
  double max_side_ratio_ = 1.5;
  double max_rectangular_error_ = 0.0;

  double big_armor_ratio_ = 3.0;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__TRADITIONAL_DETECTOR_HPP
