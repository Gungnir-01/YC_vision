// tests/yolo_obb_test.cpp — YOLO-OBB 预处理/解码/NMS/角点顺序单元测试
//
// 不加载真实模型，不依赖 OpenVINO；测试的是与框架无关的纯几何逻辑。
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <vector>

#include <opencv2/core.hpp>

#include "tasks/auto_aim/yolo_obb.hpp"

namespace
{
int failures = 0;

#define CHECK(condition)                                                       \
  do {                                                                         \
    if (!(condition)) {                                                        \
      std::printf("  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, #condition);     \
      ++failures;                                                              \
    }                                                                          \
  } while (false)

#define CHECK_NEAR(actual, expected, tolerance)                                \
  do {                                                                         \
    const double actual_value = static_cast<double>(actual);                   \
    const double expected_value = static_cast<double>(expected);               \
    if (std::abs(actual_value - expected_value) > (tolerance)) {               \
      std::printf(                                                             \
        "  [FAIL] %s:%d: %s = %.6f, expected %.6f +/- %.6f\n", __FILE__,       \
        __LINE__, #actual, actual_value, expected_value,                       \
        static_cast<double>(tolerance));                                       \
      ++failures;                                                              \
    }                                                                          \
  } while (false)

auto_aim::YoloObbCandidate make_candidate(
  float score, int class_id, float cx = 100.0f, float cy = 100.0f, float w = 40.0f,
  float h = 20.0f, float angle = 0.0f)
{
  auto_aim::YoloObbCandidate candidate;
  candidate.center = {cx, cy};
  candidate.size = {w, h};
  candidate.angle = angle;
  candidate.score = score;
  candidate.class_id = class_id;
  return candidate;
}

void test_letterbox()
{
  cv::Mat image(72, 96, CV_8UC3, cv::Scalar(10, 20, 30));  // B=10, G=20, R=30
  std::vector<float> tensor(3 * 96 * 96, 0.0f);
  const auto input = auto_aim::prepare_yolo_obb_input(image, 96, 96, tensor.data());

  CHECK_NEAR(input.scale, 1.0, 1e-9);
  CHECK_NEAR(input.pad_x, 0.0f, 1e-6);
  CHECK_NEAR(input.pad_y, 12.0f, 1e-6);
  CHECK_NEAR(tensor[0], 114.0f / 255.0f, 1e-6);  // padding, channel R
  CHECK_NEAR(tensor[3 * 96 * 12], 30.0f / 255.0f, 1e-6);  // first image row, R
  CHECK_NEAR(tensor[96 * 96 + 3 * 96 * 12], 20.0f / 255.0f, 1e-6);  // G
  CHECK_NEAR(tensor[2 * 96 * 96 + 3 * 96 * 12], 10.0f / 255.0f, 1e-6);  // B

  bool threw = false;
  try {
    auto_aim::prepare_yolo_obb_input(image, 96, 96, nullptr);
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  CHECK(threw);
}

void test_decode()
{
  constexpr int kClasses = 4;
  constexpr int kAnchors = 3;
  constexpr int kChannels = 4 + kClasses + 1;
  std::vector<float> output(static_cast<std::size_t>(kChannels) * kAnchors, 0.0f);

  auto set = [&](int channel, int anchor, float value) {
    output[static_cast<std::size_t>(channel) * kAnchors + anchor] = value;
  };

  // anchor 0: class 2, score 0.9, w=20 h=10 angle=0.2
  set(0, 0, 100.0f);
  set(1, 0, 120.0f);
  set(2, 0, 20.0f);
  set(3, 0, 10.0f);
  set(4 + 2, 0, 0.9f);
  set(8, 0, 0.2f);
  // anchor 1: below threshold
  set(4 + 1, 1, 0.2f);
  // anchor 2: score passes but width invalid
  set(4 + 3, 2, 0.8f);
  set(2, 2, 0.0f);

  const auto candidates =
    auto_aim::decode_yolo_obb(output.data(), kChannels, kAnchors, kClasses, 0.35f);
  CHECK(candidates.size() == 1);
  if (!candidates.empty()) {
    CHECK(candidates[0].class_id == 2);
    CHECK_NEAR(candidates[0].score, 0.9, 1e-6);
    CHECK_NEAR(candidates[0].center.x, 100.0, 1e-6);
    CHECK_NEAR(candidates[0].center.y, 120.0, 1e-6);
    CHECK_NEAR(candidates[0].size.width, 20.0, 1e-6);
    CHECK_NEAR(candidates[0].size.height, 10.0, 1e-6);
    CHECK_NEAR(candidates[0].angle, 0.2, 1e-6);
  }

  bool threw = false;
  try {
    auto_aim::decode_yolo_obb(output.data(), kChannels - 1, kAnchors, kClasses, 0.35f);
  } catch (const std::runtime_error &) {
    threw = true;
  }
  CHECK(threw);
}

void test_nms()
{
  std::vector<auto_aim::YoloObbCandidate> candidates;
  candidates.push_back(make_candidate(0.9f, 0));
  candidates.push_back(make_candidate(0.8f, 2));  // same box, different class
  candidates.push_back(make_candidate(0.7f, 1, 300.0f, 300.0f));

  auto kept = auto_aim::nms_yolo_obb(candidates, 0.45f, 30);
  CHECK(kept.size() == 2);
  if (kept.size() == 2) {
    CHECK_NEAR(kept[0].score, 0.9, 1e-6);
    CHECK(kept[1].class_id == 1);
  }

  candidates.push_back(make_candidate(0.95f, 3));
  kept = auto_aim::nms_yolo_obb(candidates, 0.45f, 1);
  CHECK(kept.size() == 1);
}

void test_corner_order_and_mapping()
{
  const auto axis = make_candidate(0.9f, 0);
  const auto points = auto_aim::yolo_obb_armor_points(axis, 1.0, 0.0f, 0.0f);
  // 左上(80,90)、右上(120,90)、右下(120,110)、左下(80,110)
  CHECK_NEAR(points[0].x, 80.0, 1e-4);
  CHECK_NEAR(points[0].y, 90.0, 1e-4);
  CHECK_NEAR(points[1].x, 120.0, 1e-4);
  CHECK_NEAR(points[1].y, 90.0, 1e-4);
  CHECK_NEAR(points[2].x, 120.0, 1e-4);
  CHECK_NEAR(points[2].y, 110.0, 1e-4);
  CHECK_NEAR(points[3].x, 80.0, 1e-4);
  CHECK_NEAR(points[3].y, 110.0, 1e-4);

  const auto rotated = make_candidate(0.9f, 0, 100.0f, 100.0f, 40.0f, 20.0f, 0.5f);
  const auto rotated_points = auto_aim::yolo_obb_armor_points(rotated, 1.0, 0.0f, 0.0f);
  CHECK(rotated_points[0].x <= rotated_points[1].x);
  CHECK(rotated_points[3].x <= rotated_points[2].x);
  CHECK(rotated_points[0].y < rotated_points[3].y);
  CHECK(rotated_points[1].y < rotated_points[2].y);

  // 输入 960、原图 1440 宽，scale=2/3；center 在 960 图上是 (320,360)。
  const auto scaled =
    auto_aim::yolo_obb_armor_points(make_candidate(0.9f, 0, 320.0f, 360.0f), 2.0 / 3.0, 0.0f, 120.0f);
  CHECK_NEAR(scaled[0].x + scaled[1].x, 960.0, 1e-3);
  CHECK_NEAR(scaled[0].y + scaled[3].y, 720.0, 1e-3);

  const auto classes = auto_aim::parse_yolo_obb_classes({"red_big", "blue_small", "red_small", "blue_big"});
  auto armors = auto_aim::yolo_obb_to_armors({make_candidate(0.9f, 2)}, classes, 1.0, 0.0f, 0.0f);
  CHECK(armors.size() == 1);
  if (!armors.empty()) {
    const auto & armor = armors.front();
    CHECK(armor.color == auto_aim::Color::red);
    CHECK(armor.type == auto_aim::ArmorType::small);
    CHECK(armor.points.size() == 4);
    CHECK(armor.name == auto_aim::ArmorName::not_armor);
  }
}

void test_class_parsing()
{
  const auto classes =
    auto_aim::parse_yolo_obb_classes({"blue_small", "blue_big", "red_small", "red_big"});
  CHECK(classes.size() == 4);
  CHECK(classes[0].color == auto_aim::Color::blue);
  CHECK(classes[0].type == auto_aim::ArmorType::small);
  CHECK(classes[3].color == auto_aim::Color::red);
  CHECK(classes[3].type == auto_aim::ArmorType::big);

  bool threw = false;
  try {
    auto_aim::parse_yolo_obb_classes({"blue_small", "blue_small", "red_small", "red_big"});
  } catch (const std::runtime_error &) {
    threw = true;
  }
  CHECK(threw);

  threw = false;
  try {
    auto_aim::parse_yolo_obb_classes({"blue_small", "blue_big", "red_small", "not_armor"});
  } catch (const std::runtime_error &) {
    threw = true;
  }
  CHECK(threw);
}
}  // namespace

int main()
{
  test_letterbox();
  test_decode();
  test_nms();
  test_corner_order_and_mapping();
  test_class_parsing();
  if (failures == 0) {
    std::printf("yolo_obb_test: all passed\n");
    return 0;
  }
  std::printf("yolo_obb_test: %d failure(s)\n", failures);
  return 1;
}
