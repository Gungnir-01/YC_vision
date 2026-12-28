#include "tasks/auto_aim/yolo_obb.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace auto_aim
{
namespace
{
constexpr float kLetterboxPadding = 114.0f;

double round_like_python(double value) { return std::nearbyint(value); }

cv::Point2f map_point(const cv::Point2f & p, double scale, float pad_x, float pad_y)
{
  return {
    static_cast<float>((static_cast<double>(p.x) - pad_x) / scale),
    static_cast<float>((static_cast<double>(p.y) - pad_y) / scale)};
}

float box_area(const std::array<cv::Point2f, 4> & corners)
{
  // 相邻边叉积求和，角度不依赖点序方向。
  double twice_area = 0.0;
  for (std::size_t i = 0; i < corners.size(); ++i) {
    const auto & a = corners[i];
    const auto & b = corners[(i + 1) % corners.size()];
    twice_area += static_cast<double>(a.x) * b.y - static_cast<double>(a.y) * b.x;
  }
  return static_cast<float>(std::abs(twice_area) * 0.5);
}

struct Aabb
{
  float x1 = 0.0f;
  float y1 = 0.0f;
  float x2 = 0.0f;
  float y2 = 0.0f;
};

Aabb aabb_of(const std::array<cv::Point2f, 4> & corners)
{
  Aabb box{std::numeric_limits<float>::max(), std::numeric_limits<float>::max(),
           std::numeric_limits<float>::lowest(), std::numeric_limits<float>::lowest()};
  for (const auto & p : corners) {
    box.x1 = std::min(box.x1, p.x);
    box.y1 = std::min(box.y1, p.y);
    box.x2 = std::max(box.x2, p.x);
    box.y2 = std::max(box.y2, p.y);
  }
  return box;
}

bool aabb_overlap(const Aabb & a, const Aabb & b)
{
  return a.x1 <= b.x2 && b.x1 <= a.x2 && a.y1 <= b.y2 && b.y1 <= a.y2;
}

float rotated_iou(const std::array<cv::Point2f, 4> & a, const std::array<cv::Point2f, 4> & b)
{
  if (!aabb_overlap(aabb_of(a), aabb_of(b))) return 0.0f;

  std::vector<cv::Point2f> polygon;
  const std::vector<cv::Point2f> poly_a(a.begin(), a.end());
  const std::vector<cv::Point2f> poly_b(b.begin(), b.end());
  const float intersection = cv::intersectConvexConvex(poly_a, poly_b, polygon);
  if (!(intersection > 0.0f)) return 0.0f;

  const float union_area = box_area(a) + box_area(b) - intersection;
  return union_area > 1e-6f ? intersection / union_area : 0.0f;
}
}  // namespace

std::vector<YoloObbClass> parse_yolo_obb_classes(const std::vector<std::string> & names)
{
  if (names.size() != 4) {
    throw std::runtime_error(
      "detector.yolo.classes 必须正好包含 blue_small/blue_big/red_small/red_big 四类");
  }

  std::set<std::string> seen;
  std::vector<YoloObbClass> classes;
  classes.reserve(names.size());
  for (const auto & name : names) {
    if (!seen.insert(name).second) {
      throw std::runtime_error("detector.yolo.classes 有重复类别：" + name);
    }

    YoloObbClass cls;
    if (name == "blue_small") {
      cls.color = Color::blue;
      cls.type = ArmorType::small;
    } else if (name == "blue_big") {
      cls.color = Color::blue;
      cls.type = ArmorType::big;
    } else if (name == "red_small") {
      cls.color = Color::red;
      cls.type = ArmorType::small;
    } else if (name == "red_big") {
      cls.color = Color::red;
      cls.type = ArmorType::big;
    } else {
      throw std::runtime_error(
        "detector.yolo.classes 含未知类别 '" + name +
        "'，只支持 blue_small/blue_big/red_small/red_big");
    }
    classes.push_back(cls);
  }

  // names 大小为 4 且无重复，到这里必然四类齐全。
  return classes;
}

YoloObbInput prepare_yolo_obb_input(
  const cv::Mat & bgr_img, int input_width, int input_height, float * destination,
  bool imagenet_normalize)
{
  if (bgr_img.empty()) throw std::invalid_argument("YOLO 输入图像为空");
  if (bgr_img.depth() != CV_8U) throw std::invalid_argument("YOLO 输入图像必须是 8 bit");
  if (input_width <= 0 || input_height <= 0) {
    throw std::invalid_argument("YOLO 输入尺寸必须为正数");
  }
  if (destination == nullptr) throw std::invalid_argument("YOLO 输入张量缓冲区为空");

  cv::Mat bgr;
  if (bgr_img.channels() == 3) {
    bgr = bgr_img;
  } else if (bgr_img.channels() == 1) {
    cv::cvtColor(bgr_img, bgr, cv::COLOR_GRAY2BGR);
  } else if (bgr_img.channels() == 4) {
    cv::cvtColor(bgr_img, bgr, cv::COLOR_BGRA2BGR);
  } else {
    throw std::invalid_argument("YOLO 输入图像通道数不受支持");
  }

  const int src_w = bgr.cols;
  const int src_h = bgr.rows;
  const double scale =
    std::min(static_cast<double>(input_width) / src_w, static_cast<double>(input_height) / src_h);
  const int new_w =
    std::max(static_cast<int>(round_like_python(src_w * scale)), 1);
  const int new_h =
    std::max(static_cast<int>(round_like_python(src_h * scale)), 1);

  const int dw = std::max(input_width - new_w, 0);
  const int dh = std::max(input_height - new_h, 0);
  const int left = static_cast<int>(round_like_python(dw / 2.0 - 0.1));
  const int top = static_cast<int>(round_like_python(dh / 2.0 - 0.1));
  const int right = dw - left;
  const int bottom = dh - top;

  cv::Mat resized;
  if (src_w == new_w && src_h == new_h) {
    resized = bgr;
  } else {
    cv::resize(bgr, resized, cv::Size(new_w, new_h), 0.0, 0.0, cv::INTER_LINEAR);
  }

  cv::Mat padded;
  cv::copyMakeBorder(
    resized, padded, top, bottom, left, right, cv::BORDER_CONSTANT,
    cv::Scalar(kLetterboxPadding, kLetterboxPadding, kLetterboxPadding));

  if (padded.cols != input_width || padded.rows != input_height || padded.channels() != 3) {
    throw std::runtime_error("YOLO letterbox 结果尺寸异常");
  }

  cv::Mat rgb;
  cv::cvtColor(padded, rgb, cv::COLOR_BGR2RGB);

  YoloObbInput input;
  input.input_width = input_width;
  input.input_height = input_height;
  input.scale = scale;
  input.pad_x = static_cast<float>(left);
  input.pad_y = static_cast<float>(top);

  const std::size_t plane = static_cast<std::size_t>(input_width) * input_height;

  // ImageNet 归一化（可选，外部）：RGB/255 → (x-mean)/std；顺序与训练一致。
  static constexpr double kMean[3] = {0.485, 0.456, 0.406};
  static constexpr double kStd[3] = {0.229, 0.224, 0.225};
  std::vector<cv::Mat> channels;
  cv::split(rgb, channels);
  for (std::size_t c = 0; c < 3; ++c) {
    cv::Mat channel_f;
    if (imagenet_normalize) {
      channels[c].convertTo(channel_f, CV_32F, 1.0 / (255.0 * kStd[c]), -kMean[c] / kStd[c]);
    } else {
      channels[c].convertTo(channel_f, CV_32F, 1.0 / 255.0);
    }
    if (!channel_f.isContinuous()) channel_f = channel_f.clone();
    std::memcpy(destination + c * plane, channel_f.ptr<float>(), plane * sizeof(float));
  }
  return input;
}

std::vector<YoloObbCandidate> decode_yolo_obb(
  const float * output, std::size_t channels, std::size_t anchors, int num_classes,
  float score_threshold)
{
  std::vector<YoloObbCandidate> candidates;
  if (output == nullptr || anchors == 0) return candidates;
  if (num_classes <= 0) throw std::invalid_argument("YOLO 类别数必须为正数");

  const std::size_t expected_channels = static_cast<std::size_t>(4 + num_classes + 1);
  if (channels != expected_channels) {
    throw std::runtime_error(
      "YOLO 输出通道数不匹配：期望 4+nc+1=" + std::to_string(expected_channels) + "，实际 " +
      std::to_string(channels));
  }

  const float * xs = output;
  const float * ys = output + anchors;
  const float * ws = output + anchors * 2;
  const float * hs = output + anchors * 3;
  const float * angle = output + anchors * static_cast<std::size_t>(4 + num_classes);

  for (std::size_t i = 0; i < anchors; ++i) {
    float best_score = -std::numeric_limits<float>::infinity();
    int best_class = -1;
    for (int c = 0; c < num_classes; ++c) {
      const float score =
        output[(static_cast<std::size_t>(4) + static_cast<std::size_t>(c)) * anchors + i];
      if (score > best_score) {
        best_score = score;
        best_class = c;
      }
    }
    if (best_class < 0 || !std::isfinite(best_score) || best_score < score_threshold) continue;

    const float x = xs[i];
    const float y = ys[i];
    const float w = ws[i];
    const float h = hs[i];
    const float a = angle[i];
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(w) || !std::isfinite(h) ||
        !std::isfinite(a) || w <= 0.0f || h <= 0.0f) {
      continue;
    }

    YoloObbCandidate candidate;
    candidate.center = {x, y};
    candidate.size = {w, h};
    candidate.angle = a;
    candidate.score = best_score;
    candidate.class_id = best_class;
    candidates.push_back(candidate);
  }
  return candidates;
}

std::array<cv::Point2f, 4> yolo_obb_corners(const YoloObbCandidate & candidate)
{
  const double cos_value = std::cos(candidate.angle);
  const double sin_value = std::sin(candidate.angle);
  const double half_w = candidate.size.width * 0.5;
  const double half_h = candidate.size.height * 0.5;

  const cv::Point2f right(
    static_cast<float>(candidate.center.x + half_w * cos_value),
    static_cast<float>(candidate.center.y + half_w * sin_value));
  const cv::Point2f left(
    static_cast<float>(candidate.center.x - half_w * cos_value),
    static_cast<float>(candidate.center.y - half_w * sin_value));
  const cv::Point2f vec2(
    static_cast<float>(-half_h * sin_value), static_cast<float>(half_h * cos_value));

  // 与 Ultralytics xywhr2xyxyxyxy 相同的边界顺序。
  return {right + vec2, right - vec2, left - vec2, left + vec2};
}

std::vector<YoloObbCandidate> nms_yolo_obb(
  std::vector<YoloObbCandidate> candidates, float iou_threshold, int max_detections)
{
  if (candidates.empty() || max_detections <= 0) return {};
  if (iou_threshold < 0.0f) iou_threshold = 0.0f;
  if (iou_threshold > 1.0f) iou_threshold = 1.0f;

  std::stable_sort(
    candidates.begin(), candidates.end(),
    [](const YoloObbCandidate & a, const YoloObbCandidate & b) { return a.score > b.score; });

  std::vector<YoloObbCandidate> kept;
  std::vector<std::array<cv::Point2f, 4>> kept_corners;
  kept.reserve(static_cast<std::size_t>(max_detections));
  kept_corners.reserve(static_cast<std::size_t>(max_detections));

  for (const auto & candidate : candidates) {
    const auto corners = yolo_obb_corners(candidate);
    bool suppressed = false;
    for (const auto & kept_corner : kept_corners) {
      if (rotated_iou(corners, kept_corner) > iou_threshold) {
        suppressed = true;
        break;
      }
    }
    // 同一块装甲板可能被同时预测成红/蓝两个类别，因此这里做类别无关 NMS。
    if (suppressed) continue;
    kept.push_back(candidate);
    kept_corners.push_back(corners);
    if (static_cast<int>(kept.size()) >= max_detections) break;
  }
  return kept;
}

std::array<cv::Point2f, 4> yolo_obb_armor_points(
  const YoloObbCandidate & candidate, double scale, float pad_x, float pad_y)
{
  if (!(scale > 0.0)) throw std::invalid_argument("YOLO 还原坐标时 scale 必须为正数");

  YoloObbCandidate mapped;
  mapped.center = map_point(candidate.center, scale, pad_x, pad_y);
  mapped.size = {
    static_cast<float>(candidate.size.width / scale),
    static_cast<float>(candidate.size.height / scale)};
  mapped.angle = candidate.angle;
  mapped.score = candidate.score;
  mapped.class_id = candidate.class_id;

  auto corners = yolo_obb_corners(mapped);
  std::sort(corners.begin(), corners.end(), [](const cv::Point2f & a, const cv::Point2f & b) {
    if (a.x != b.x) return a.x < b.x;
    return a.y < b.y;
  });

  cv::Point2f left_top = corners[0];
  cv::Point2f left_bottom = corners[1];
  cv::Point2f right_top = corners[2];
  cv::Point2f right_bottom = corners[3];
  if (left_bottom.y < left_top.y) std::swap(left_top, left_bottom);
  if (right_bottom.y < right_top.y) std::swap(right_top, right_bottom);

  return {left_top, right_top, right_bottom, left_bottom};
}

std::list<Armor> yolo_obb_to_armors(
  const std::vector<YoloObbCandidate> & candidates,
  const std::vector<YoloObbClass> & classes, double scale, float pad_x, float pad_y)
{
  std::list<Armor> armors;
  for (const auto & candidate : candidates) {
    if (candidate.class_id < 0 || static_cast<std::size_t>(candidate.class_id) >= classes.size()) {
      continue;
    }

    const auto & cls = classes[static_cast<std::size_t>(candidate.class_id)];
    const auto points = yolo_obb_armor_points(candidate, scale, pad_x, pad_y);
    Armor armor;
    armor.color = cls.color;
    armor.type = cls.type;
    armor.name = ArmorName::not_armor;
    armor.center = {
      (points[0].x + points[1].x + points[2].x + points[3].x) * 0.25f,
      (points[0].y + points[1].y + points[2].y + points[3].y) * 0.25f};
    armor.points = {points[0], points[1], points[2], points[3]};
    const float long_side = std::max(candidate.size.width, candidate.size.height);
    const float short_side = std::min(candidate.size.width, candidate.size.height);
    armor.ratio = short_side > 1e-6f ? static_cast<double>(long_side / short_side) : 0.0;
    armors.push_back(std::move(armor));
  }
  return armors;
}
}  // namespace auto_aim
