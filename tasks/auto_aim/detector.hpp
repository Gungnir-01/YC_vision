// tasks/auto_aim/detector.hpp — 装甲板检测门面（可切换检测后端）
//
// 输入：BGR cv::Mat
// 输出：std::list<Armor>（只有 2D 信息，3D 由 Solver 填）
//
// 后端由 configs/*.yaml 的 detector.backend 选择：
//   traditional：传统二值化检测（默认）
//   yolo       ：OpenVINO 推理的 MobileNetV3-Small + YOLO-OBB 检测插件
//
// 下游只依赖 Detector::detect() 与 Armor，不关心后端实现。
#ifndef AUTO_AIM__DETECTOR_HPP
#define AUTO_AIM__DETECTOR_HPP

#include <list>
#include <memory>
#include <string>

#include "tasks/auto_aim/armor.hpp"

namespace auto_aim
{
// 调试输出：可视化工具用来展示“检测器内部看到了什么”。
// 只有传入指针时才会填充，正常主循环传 nullptr，不增加运行开销。
// YOLO 后端没有二值图/灯条内部量，只填 candidate_armors；其他字段保持为空。
struct DetectionDebug
{
  cv::Mat binary;                        // 传统后端：阈值后的二值图（单通道）
  std::vector<Lightbar> lightbars;       // 传统后端：通过灯条几何过滤的灯条
  std::vector<Armor> candidate_armors;   // 配对成功、去重前的装甲板候选
};

class DetectorBackend;

class Detector
{
public:
  explicit Detector(const std::string & config_path);
  ~Detector();

  Detector(const Detector &) = delete;
  Detector & operator=(const Detector &) = delete;

  // 输入 BGR 图像，输出候选装甲板（未做 PnP）。
  // debug 非空时额外返回后端可提供的调试信息。
  std::list<Armor> detect(const cv::Mat & bgr_img, DetectionDebug * debug = nullptr);

  // 启动日志/离线工具用：traditional 或 yolo。
  std::string backend_name() const;

private:
  std::unique_ptr<DetectorBackend> backend_;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__DETECTOR_HPP
