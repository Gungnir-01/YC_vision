// tasks/auto_aim/yolo_detector.hpp — MobileNetV3-Small + YOLO-OBB 检测后端
//
// 依赖 OpenVINO；只有以 -DYC_WITH_OPENVINO=ON 构建时才可加载模型。
// 模型输入/输出契约见 yolo_obb.hpp；OpenVINO 对象全部藏在 Impl 里，头文件不暴露。
#ifndef AUTO_AIM__YOLO_DETECTOR_HPP
#define AUTO_AIM__YOLO_DETECTOR_HPP

#include <list>
#include <memory>
#include <string>

#include "tasks/auto_aim/detector_backend.hpp"

namespace auto_aim
{
class YoloObbDetector : public DetectorBackend
{
public:
  explicit YoloObbDetector(const std::string & config_path);
  ~YoloObbDetector() override;

  YoloObbDetector(const YoloObbDetector &) = delete;
  YoloObbDetector & operator=(const YoloObbDetector &) = delete;

  std::list<Armor> detect(const cv::Mat & bgr_img, DetectionDebug * debug) override;
  std::string name() const override;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__YOLO_DETECTOR_HPP
