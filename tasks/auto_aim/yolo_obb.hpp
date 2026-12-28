// tasks/auto_aim/yolo_obb.hpp — YOLO-OBB 后端的纯几何/张量工具
//
// 这些函数不依赖 OpenVINO，方便单元测试，也保证预处理/解码逻辑只有一处实现。
// 网络契约（与 Ultralytics 导出的 YOLOv8-OBB 一致）：
//   输入  [1, 3, H, W] float32，RGB、0..1、等比 letterbox（填充 114）
//   输出  [1, 4 + nc + 1, N] float32
//         前 4 行 = x,y,w,h（输入图像像素，已解码）
//         中间 nc 行 = 已 sigmoid 的类别分数
//         最后 1 行 = 角度（弧度，约 -pi/4 .. 3pi/4）
//          不包含 NMS。
#ifndef AUTO_AIM__YOLO_OBB_HPP
#define AUTO_AIM__YOLO_OBB_HPP

#include <array>
#include <cstddef>
#include <list>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "tasks/auto_aim/armor.hpp"

namespace auto_aim
{
// YOLO 预处理的输出：还原原图坐标所需的 letterbox 参数。
// NCHW 张量写入调用方提供的 destination（长度必须为 3*input_width*input_height），
// 这样 OpenVINO 后端可以直接写进已分配的 input tensor，避免每帧再分配/拷贝一次。
struct YoloObbInput
{
  int input_width = 0;
  int input_height = 0;
  double scale = 1.0;
  float pad_x = 0.0f;
  float pad_y = 0.0f;
};

struct YoloObbClass
{
  Color color = Color::blue;
  ArmorType type = ArmorType::small;
};

struct YoloObbCandidate
{
  cv::Point2f center;      // 输入图像坐标，像素
  cv::Size2f size;         // w/h，输入图像像素
  float angle = 0.0f;      // 弧度，Ultralytics OBB 角度约定
  float score = 0.0f;
  int class_id = -1;
};

// 解析 detector.yolo.classes：必须正好包含四类且不重复。
std::vector<YoloObbClass> parse_yolo_obb_classes(const std::vector<std::string> & names);

// BGR 图 → RGB、letterbox、/255 的 NCHW 张量。
// imagenet_normalize=true 时再按外部 ImageNet mean/std 归一化：当前 pretrain 权重实测
// 只有加外部归一化才能正常检出（仅 /255 时分数 <0.001）；manifest 里“baked-in”描述与
// 该权重实际不一致，因此做成配置开关，换模型时按导出脚本重新确认。
// destination 必须至少有 3*input_width*input_height 个 float。
YoloObbInput prepare_yolo_obb_input(
  const cv::Mat & bgr_img, int input_width, int input_height, float * destination,
  bool imagenet_normalize = false);

// 从网络原始输出中筛选候选框；阈值比较使用 score >= score_threshold。
std::vector<YoloObbCandidate> decode_yolo_obb(
  const float * output, std::size_t channels, std::size_t anchors, int num_classes,
  float score_threshold);

// 类别无关 OBB NMS，按分数降序保留。
std::vector<YoloObbCandidate> nms_yolo_obb(
  std::vector<YoloObbCandidate> candidates, float iou_threshold, int max_detections);

// 生成原始候选框的四角点（输入图像坐标，按边界顺序排列）。
std::array<cv::Point2f, 4> yolo_obb_corners(const YoloObbCandidate & candidate);

// 还原到原图坐标，并按现有 PnP 约定输出：左上、右上、右下、左下。
// 该约定与传统检测器一致（按图像 x 分左右灯条，每条内按 y 分上下）。
std::array<cv::Point2f, 4> yolo_obb_armor_points(
  const YoloObbCandidate & candidate, double scale, float pad_x, float pad_y);

// NMS 之后的候选 → Armor（填四角点、中心、颜色、大小板；不填灯条字段）。
std::list<Armor> yolo_obb_to_armors(
  const std::vector<YoloObbCandidate> & candidates,
  const std::vector<YoloObbClass> & classes, double scale, float pad_x, float pad_y);
}  // namespace auto_aim

#endif  // AUTO_AIM__YOLO_OBB_HPP
