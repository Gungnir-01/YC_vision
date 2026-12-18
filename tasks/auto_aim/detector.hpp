// tasks/auto_aim/detector.hpp — 传统二值化装甲板检测器
//
// 输入：BGR cv::Mat
// 输出：std::list<Armor>（只有 2D 信息，3D 由 Solver 填）
// 参数：configs/*.yaml 的 detector.*；构造时把角度从度转弧度。
//
// 检测顺序：灰度 -> 阈值 -> 轮廓 -> 灯条几何/颜色 -> 左右配对 ->
//           装甲板几何 -> 大小板 -> 共用灯条去重。
#ifndef AUTO_AIM__DETECTOR_HPP
#define AUTO_AIM__DETECTOR_HPP

#include <list>
#include <string>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/classifier.hpp"

namespace auto_aim
{
// 调试输出：可视化工具用来展示“检测器内部看到了什么”。
// 只有传入指针时才会填充，正常主循环传 nullptr，不增加运行开销。
struct DetectionDebug
{
  cv::Mat binary;                        // 阈值后的二值图（单通道）
  std::vector<Lightbar> lightbars;       // 通过灯条几何过滤的灯条
  std::vector<Armor> candidate_armors;   // 配对成功、去重前的装甲板候选
};

class Detector
{
public:
  explicit Detector(const std::string & config_path);

  // 输入 BGR 图像，输出候选装甲板（未做 PnP）。
  // debug 非空时额外返回二值图/灯条/配对候选，供可视化页面使用。
  std::list<Armor> detect(const cv::Mat & bgr_img, DetectionDebug * debug = nullptr);

private:
  bool check_geometry(const Lightbar & lightbar) const;
  bool check_geometry(const Armor & armor) const;

  ArmorType get_type(const Armor & armor) const;

  Classifier classifier_;

  double threshold_ = 150.0;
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

#endif  // AUTO_AIM__DETECTOR_HPP
