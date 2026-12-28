#include "tasks/auto_aim/traditional_detector.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <vector>

#include "tasks/auto_aim/detector.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

// ============================================================================
// TraditionalDetector：不依赖神经网络的传统二值化装甲板检测
//
// 完整流程（每个箭头都对应下面一段代码）：
//   BGR 图
//    → 灰度 cv::cvtColor
//    → 二值化 cv::threshold(threshold_)
//    → 轮廓 cv::findContours(RETR_EXTERNAL)
//    → 每个轮廓 cv::minAreaRect → Lightbar
//    → 灯条几何过滤：角度/长宽比/最短长度
//    → 灯条颜色：轮廓内 B/R 通道累加
//    → 按中心 x 排序
//    → 左右两两配对 → Armor
//    → 装甲板几何过滤：宽长比/左右长度比/矩形误差
//    → 大小板分类：ratio > big_armor_ratio_ ? big : small
//    → 共用灯条去重
//
// 参数全部来自 configs/*.yaml 的 detector.*；yaml 里角度是“度”，
// 构造函数里统一转成弧度，后面算法只用弧度。
//
// 这一层的输出只有 2D 信息；3D 距离/姿态由 Solver 完成。
// ============================================================================

namespace auto_aim
{
TraditionalDetector::TraditionalDetector(const std::string & config_path)
{
  const auto yaml = tools::load(config_path);
  const auto detector = yaml["detector"];

  threshold_ = tools::read<double>(detector, "threshold", 150.0);
  threshold_channel_ = tools::read<std::string>(detector, "threshold_channel", "gray");
  const std::string enemy_color = tools::read<std::string>(yaml, "enemy_color", "blue");
  if (
    threshold_channel_ != "gray" && threshold_channel_ != "enemy" &&
    threshold_channel_ != "blue" && threshold_channel_ != "red" &&
    threshold_channel_ != "max") {
    tools::logger()->warn(
      "[TraditionalDetector] unknown threshold_channel '{}', fallback to gray",
      threshold_channel_);
    threshold_channel_ = "gray";
  }
  if (threshold_channel_ == "enemy") {
    threshold_channel_ = (enemy_color == "red") ? "red" : "blue";
  }
  max_angle_error_ = tools::deg2rad(tools::read<double>(detector, "max_angle_error", 45.0));
  min_lightbar_ratio_ = tools::read<double>(detector, "min_lightbar_ratio", 1.5);
  max_lightbar_ratio_ = tools::read<double>(detector, "max_lightbar_ratio", 20.0);
  min_lightbar_length_ = tools::read<double>(detector, "min_lightbar_length", 8.0);
  min_lightbar_area_ = tools::read<double>(detector, "min_lightbar_area", 0.0);

  min_armor_ratio_ = tools::read<double>(detector, "min_armor_ratio", 1.0);
  max_armor_ratio_ = tools::read<double>(detector, "max_armor_ratio", 5.0);
  max_side_ratio_ = tools::read<double>(detector, "max_side_ratio", 1.5);
  max_rectangular_error_ =
    tools::deg2rad(tools::read<double>(detector, "max_rectangular_error", 25.0));
  big_armor_ratio_ = tools::read<double>(detector, "big_armor_ratio", 3.0);

  tools::logger()->info(
    "[TraditionalDetector] channel={}, threshold={:.0f}, lightbar ratio=[{:.1f},{:.1f}], "
    "length>{:.1f}, armor ratio=[{:.1f},{:.1f}], big_ratio>{:.1f}, min_area={:.1f}px2",
    threshold_channel_,
    threshold_, min_lightbar_ratio_, max_lightbar_ratio_, min_lightbar_length_, min_armor_ratio_,
    max_armor_ratio_, big_armor_ratio_, min_lightbar_area_);
}

std::string TraditionalDetector::name() const { return "traditional"; }

std::list<Armor> TraditionalDetector::detect(const cv::Mat & bgr_img, DetectionDebug * debug)
{
  if (debug != nullptr) *debug = DetectionDebug{};
  const auto lightbars = detect_lightbars(bgr_img, debug);
  return pair_lightbars(lightbars, debug);
}

std::list<Lightbar> TraditionalDetector::detect_lightbars(
  const cv::Mat & bgr_img, DetectionDebug * debug) const
{
  std::list<Lightbar> lightbars;
  if (bgr_img.empty()) return lightbars;

  // 步骤 1：选通道 + 阈值。灯条是画面里最亮的区域，阈值后应变成白色连通域。
  // 蓝色 LED 在灰度里权重低（0.114*B），远距离/未过曝时 gray 峰值可能 <200；
  // threshold_channel: enemy/blue/red/max 可直接用敌方颜色通道，蓝条更稳。
  // threshold 对曝光/增益非常敏感；换场地/改曝光后必须重新确认。
  cv::Mat threshold_img;
  if (threshold_channel_ == "blue") {
    cv::extractChannel(bgr_img, threshold_img, 0);
  } else if (threshold_channel_ == "red") {
    cv::extractChannel(bgr_img, threshold_img, 2);
  } else if (threshold_channel_ == "max") {
    cv::Mat blue_ch, red_ch;
    cv::extractChannel(bgr_img, blue_ch, 0);
    cv::extractChannel(bgr_img, red_ch, 2);
    cv::max(blue_ch, red_ch, threshold_img);
  } else {
    cv::cvtColor(bgr_img, threshold_img, cv::COLOR_BGR2GRAY);
  }

  cv::Mat binary_img;
  cv::threshold(threshold_img, binary_img, threshold_, 255, cv::THRESH_BINARY);
  if (debug != nullptr) debug->binary = binary_img.clone();

  // 步骤 2：只找外轮廓。灯条内部一般是实心白色区域，外轮廓足够。
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(binary_img, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

  std::size_t lightbar_id = 0;

  // 步骤 3：轮廓 → 最小外接旋转矩形 → 灯条。
  // 先用几何条件把明显不是灯条的东西（碎片、方框、圆形反光）过滤掉，
  // 再做颜色判断，减少无意义的像素访问。
  for (const auto & contour : contours) {
    // 面积过滤：反光点、装订环、屏幕小高光经常只有几十像素面积，
    // min_lightbar_area 是比“长度”更直接的过滤手段（长度受透视/距离影响）。
    // 默认 0 表示不启用；用真实数据调参时再打开。
    if (cv::contourArea(contour) < min_lightbar_area_) continue;

    const cv::RotatedRect rotated_rect = cv::minAreaRect(contour);
    Lightbar lightbar(rotated_rect, lightbar_id);
    if (!check_geometry(lightbar)) continue;

    // 颜色判断：在原始 BGR 图上累加轮廓像素的 B/R 通道。
    // 蓝色灯条 B 通道更大，红色灯条 R 通道更大。
    lightbar.color = classifier_.color(bgr_img, contour);
    lightbars.push_back(lightbar);
    ++lightbar_id;
  }

  // 步骤 4：按 x 排序。装甲板的左右灯条在图像中必然一左一右；
  // 排序后只让“当前灯条”和它右边的灯条配对，避免左右颠倒和重复配对。
  if (debug != nullptr) {
    debug->lightbars.assign(lightbars.begin(), lightbars.end());
  }
  return lightbars;
}

std::list<Armor> TraditionalDetector::pair_lightbars(
  const std::list<Lightbar> & input_lightbars, DetectionDebug * debug) const
{
  std::list<Armor> armors;
  if (input_lightbars.empty()) return armors;

  std::list<Lightbar> lightbars = input_lightbars;
  lightbars.sort([](const Lightbar & a, const Lightbar & b) { return a.center.x < b.center.x; });

  for (auto left = lightbars.begin(); left != lightbars.end(); ++left) {
    for (auto right = std::next(left); right != lightbars.end(); ++right) {
      // 左右灯条必须同色；红蓝混配一定是误配对。
      if (left->color != right->color) continue;

      // 用两根灯条构造装甲板，并在构造函数里计算 ratio/side_ratio/rectangular_error。
      Armor armor(*left, *right);
      if (!check_geometry(armor)) continue;

      // 大小板决定 PnP 的 3D 宽度：小板 135 mm，大板 230 mm。
      armor.type = get_type(armor);
      armors.push_back(armor);
    }
  }

  if (debug != nullptr) {
    debug->candidate_armors.assign(armors.begin(), armors.end());
  }

  // 步骤 5：共用灯条去重。
  // 一个灯条可能同时和左右多个灯条组成多块“装甲板”；这些是同一目标的不同配对。
  // 保留图像面积更小的那一块（通常更近、灯条更长、PnP 更可信）。
  for (auto armor1 = armors.begin(); armor1 != armors.end(); ++armor1) {
    for (auto armor2 = std::next(armor1); armor2 != armors.end(); ++armor2) {
      const bool shares =
        armor1->left.id == armor2->left.id || armor1->left.id == armor2->right.id ||
        armor1->right.id == armor2->left.id || armor1->right.id == armor2->right.id;
      if (!shares) continue;

      const double area1 = static_cast<double>(cv::norm(armor1->left.center - armor1->right.center)) *
                           std::max(armor1->left.length, armor1->right.length);
      const double area2 = static_cast<double>(cv::norm(armor2->left.center - armor2->right.center)) *
                           std::max(armor2->left.length, armor2->right.length);

      if (area1 <= area2) {
        armor2->duplicated = true;
      } else {
        armor1->duplicated = true;
      }
    }
  }

  armors.remove_if([](const Armor & armor) { return armor.duplicated; });
  return armors;
}

bool TraditionalDetector::check_geometry(const Lightbar & lightbar) const
{
  // 灯条应接近竖直：angle_error 越小越像灯条；
  // 长宽比限制排除方形反光/碎片；最短长度排除远距离噪点。
  const bool angle_ok = lightbar.angle_error < max_angle_error_;
  const bool ratio_ok =
    lightbar.ratio > min_lightbar_ratio_ && lightbar.ratio < max_lightbar_ratio_;
  const bool length_ok = lightbar.length > min_lightbar_length_;
  return angle_ok && ratio_ok && length_ok;
}

bool TraditionalDetector::check_geometry(const Armor & armor) const
{
  // 装甲板级过滤：
  //   ratio：两灯条中心距 / 灯条长度，太大/太小都不像标准装甲板；
  //   side_ratio：左右灯条长度比，应接近 1；
  //   rectangular_error：灯条方向和两灯条连线法向的偏差，判断“是不是一块矩形板”。
  const bool ratio_ok = armor.ratio > min_armor_ratio_ && armor.ratio < max_armor_ratio_;
  const bool side_ratio_ok = armor.side_ratio < max_side_ratio_;
  const bool rectangular_error_ok = armor.rectangular_error < max_rectangular_error_;
  return ratio_ok && side_ratio_ok && rectangular_error_ok;
}

ArmorType TraditionalDetector::get_type(const Armor & armor) const
{
  // 经验阈值：大装甲板（230 mm）在图像里更“宽”，ratio 更大；
  // 该阈值与相机距离/角度有关，换镜头/赛道后应结合实测调整。
  return armor.ratio > big_armor_ratio_ ? ArmorType::big : ArmorType::small;
}
}  // namespace auto_aim
