// tasks/auto_aim/armor.hpp — 灯条/装甲板数据结构
//
// 这是整个传统视觉链路最基础的数据结构：
//   Detector 产出 Armor（此时只有 2D 信息），
//   Solver 再往 Armor 里填 3D 信息（xyz/ypr/重投影误差）。
//
// 读源码时注意两套几何：
//   1. Lightbar / Armor 的 2D 字段（像素、角度、比值）用于检测和几何过滤；
//   2. xyz_in_* / ypr_in_* 是 PnP 之后的 3D 结果，单位是米/弧度。
// 不要把图像像素和 3D 米混在一起。
#ifndef AUTO_AIM__ARMOR_HPP
#define AUTO_AIM__ARMOR_HPP

#include <opencv2/core.hpp>

#include <cstddef>
#include <vector>

namespace auto_aim
{
// 装甲板颜色。阶段一由轮廓内 B/R 通道累加值判断；extinguish 预留给熄灭/不可见灯条。
enum Color
{
  blue = 0,
  red = 1,
  extinguish = 2
};

// 装甲板尺寸类型：决定 solvePnP 用 135 mm 还是 230 mm 的 3D 模型宽度。
enum ArmorType
{
  big = 0,
  small = 1
};

// 数字/兵种。阶段一没有数字分类器，Detector 一律填 not_armor；
// Tracker 目前只用 type/位置，不依赖 name。阶段二接入 tiny_resnet/YOLO 后再填。
enum ArmorName
{
  one = 0,
  two,
  three,
  four,
  five,
  sentry,
  outpost,
  base,
  not_armor
};

// 一根灯条。由 cv::minAreaRect 构造，核心几何量如下。
struct Lightbar
{
  std::size_t id = 0;  // Detector 内部编号，用于“共用灯条去重”
  Color color = blue;  // 由轮廓内 B/R 通道累加判断

  // 图像坐标（像素），origin 在左上角，x 右、y 下
  cv::Point2f center;              // 旋转矩形中心
  cv::Point2f top;                 // 灯条上端中点（按 y 排序后取）
  cv::Point2f bottom;              // 灯条下端中点
  cv::Point2f top2bottom;          // bottom - top，方向向量
  std::vector<cv::Point2f> points; // {top, bottom}，调试/画图用

  double angle = 0.0;        // top->bottom 与图像 x 轴的夹角（rad）
  double angle_error = 0.0;  // 与竖直方向 π/2 的偏差（rad）；灯条应接近竖直
  double length = 0.0;       // 灯条长（px），= |top2bottom|
  double width = 0.0;        // 灯条宽（px），旋转矩形短边
  double ratio = 0.0;        // length / width；细长灯条通常 > 1.5
  cv::RotatedRect rotated_rect;  // minAreaRect 原始结果，调试/后续精修用

  Lightbar() = default;
  Lightbar(const cv::RotatedRect & rotated_rect, std::size_t id);
};

// 一块装甲板：左右两根同色灯条 + 后续 PnP 结果。
struct Armor
{
  Color color = blue;  // 左右灯条必须同色
  Lightbar left;
  Lightbar right;

  // 图像坐标（像素）
  cv::Point2f center;              // 左右灯条中心的中点（不是 4 角对角线交点）
  std::vector<cv::Point2f> points; // 左上、右上、右下、左下；顺序必须与 PnP 3D 模型一致

  // 2D 几何过滤量（单位：无量纲/弧度）
  double ratio = 0.0;              // 两灯条中心距 / 长灯条长度（越大越像大装甲板）
  double side_ratio = 0.0;         // 长灯条 / 短灯条；左右灯条长度应接近，比值接近 1
  double rectangular_error = 0.0;  // 灯条方向与“两灯条连线法向”的偏差（rad）
  // ratio 的计算方式与同济一致：宽度用两灯条中心距，高度用长灯条长度；
  // big_armor_ratio 阈值决定大/小装甲板，进而决定 PnP 用哪个 3D 模型。

  ArmorType type = small;
  ArmorName name = not_armor;  // 阶段一为 not_armor（没有数字分类）
  bool duplicated = false;     // 共用灯条去重时被标记为重复

  // ===== Solver::solve 之后才有意义的 3D 字段 =====
  bool solved = false;              // PnP 是否成功且通过重投影阈值
  double reprojection_error = 0.0;  // 4 个角点的平均重投影误差（px）
  double distance = 0.0;            // 目标到云台原点的距离（m），= |xyz_in_gimbal|

  // 坐标系：相机系 = x右/y下/z前；云台系 = x前/y左/z上；世界系 = z上。
  // 单位：米；角度：弧度。
  cv::Vec3d xyz_in_gimbal;  // 装甲板中心在云台系的位置
  cv::Vec3d xyz_in_world;   // 装甲板中心在世界系的位置（EKF 量测用这个）
  cv::Vec3d ypr_in_gimbal;  // 装甲板姿态（yaw, pitch, roll），云台系
  cv::Vec3d ypr_in_world;   // 装甲板姿态，世界系
  cv::Vec3d ypd_in_world;   // 球坐标 (yaw, pitch, distance)，调试/日志用

  Armor() = default;
  Armor(const Lightbar & left, const Lightbar & right);
};
}  // namespace auto_aim

#endif  // AUTO_AIM__ARMOR_HPP
