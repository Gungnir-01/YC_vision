// tasks/auto_aim/traditional_detector.hpp — 传统二值化装甲板检测后端
//
// 检测顺序：灰度/颜色通道 -> 阈值 -> 轮廓 -> 灯条几何/颜色 -> 左右配对 ->
//           装甲板几何 -> 大小板 -> 共用灯条去重。
#ifndef AUTO_AIM__TRADITIONAL_DETECTOR_HPP
#define AUTO_AIM__TRADITIONAL_DETECTOR_HPP

#include <cstddef>
#include <list>
#include <string>

#include "tasks/auto_aim/classifier.hpp"
#include "tasks/auto_aim/detector_backend.hpp"

namespace auto_aim
{
// 灯条级地面反光抑制参数（detector.suppress_reflections / reflection_*）。
// 物理依据：光滑地面像一面水平镜，真灯条下方的反光与其 x 近似对齐（水平对称）、
// 长度相近/略短、角度相近、垂直间距约为灯条长度的数倍。配对前先去掉“下方的反光
// 灯条”，可避免反光灯条与真灯条/反光灯条组成误装甲板；真板灯条保留。
struct ReflectionSuppressionParams
{
  bool enabled = false;
  double max_dx_ratio = 0.35;        // |dx| / 上方灯条长度
  double gap_min_ratio = 1.2;        // dy / 上方灯条长度
  double gap_max_ratio = 6.5;        // dy / 上方灯条长度
  double length_ratio_min = 0.45;    // 下方灯条长度 / 上方灯条长度
  double length_ratio_max = 1.15;    // 反光通常略短，但不排除高光拉长
  double angle_tol_deg = 20.0;       // 两根灯条方向角允许差
};

// 若下方灯条与上方灯条在 x 上近似对齐、颜色相同、角度/长度/垂直间距符合
// 地面镜像反光特征，则把下方灯条标记为反光并在 lightbars 中移除。
// 返回移除的灯条数量。不会修改保留下来的灯条。
std::size_t suppress_reflection_lightbars(
  std::list<Lightbar> & lightbars, const ReflectionSuppressionParams & params);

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

  ReflectionSuppressionParams reflection_params_;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__TRADITIONAL_DETECTOR_HPP
