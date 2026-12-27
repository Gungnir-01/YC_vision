// tasks/auto_aim/detector_backend.hpp — 检测后端的抽象接口
//
// 所有后端输入同一张 BGR 图，输出同一种 Armor（2D 四点、颜色、大小板）。
// DetectionDebug 只在 detector.hpp 中完整定义；这里只需要指针。
#ifndef AUTO_AIM__DETECTOR_BACKEND_HPP
#define AUTO_AIM__DETECTOR_BACKEND_HPP

#include <list>
#include <string>

#include <opencv2/core.hpp>

#include "tasks/auto_aim/armor.hpp"

namespace auto_aim
{
struct DetectionDebug;

class DetectorBackend
{
public:
  virtual ~DetectorBackend() = default;

  virtual std::list<Armor> detect(const cv::Mat & bgr_img, DetectionDebug * debug) = 0;
  virtual std::string name() const = 0;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__DETECTOR_BACKEND_HPP
