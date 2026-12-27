#include "tasks/auto_aim/detector.hpp"

#include <memory>
#include <stdexcept>
#include <string>

#include "tasks/auto_aim/detector_backend.hpp"
#include "tasks/auto_aim/traditional_detector.hpp"
#include "tasks/auto_aim/yolo_detector.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"

namespace auto_aim
{
Detector::Detector(const std::string & config_path)
{
  const auto yaml = tools::load(config_path);
  const auto detector = yaml["detector"];
  const std::string backend = tools::read<std::string>(detector, "backend", "traditional");

  if (backend == "traditional") {
    backend_ = std::make_unique<TraditionalDetector>(config_path);
  } else if (backend == "yolo") {
    backend_ = std::make_unique<YoloObbDetector>(config_path);
  } else {
    throw std::runtime_error("未知的 detector.backend '" + backend + "'（可选 traditional / yolo）");
  }

  tools::logger()->info("[Detector] backend={}", backend_->name());
}

Detector::~Detector() = default;

std::list<Armor> Detector::detect(const cv::Mat & bgr_img, DetectionDebug * debug)
{
  return backend_->detect(bgr_img, debug);
}

std::string Detector::backend_name() const { return backend_->name(); }
}  // namespace auto_aim
