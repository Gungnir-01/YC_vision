// src/aim_view.hpp — 实时调试窗口：相机画面 + 候选装甲板 + 锁定/多目标轨迹 + HUD
//
// 供 infantry_main / sentry_main 的 --display 使用；也可在离线工具里复用。
// 画面只做可视化，不修改任何算法状态。
#ifndef SRC__AIM_VIEW_HPP
#define SRC__AIM_VIEW_HPP

#include <opencv2/core.hpp>

#include <list>
#include <string>
#include <vector>

#include "io/command.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_aim/tracker.hpp"

namespace aim_view
{
struct Info
{
  std::string robot = "YC_vision";    // SENTRY / INFANTRY
  std::string gimbal_mode = "IDLE";   // IDLE / AUTO_AIM
  std::string tracker_state = "lost"; // lost / tracking / temp_lost / idle
  int armors = 0;
  double fps = 0.0;
  double latency_ms = -1.0; // <0 表示当前没有视觉延迟数据（如 IDLE）
  double distance_m = 0.0;
};

// 在 img 上绘制：
//   - 细黄框：所有已解算的候选装甲板
//   - 粗绿框 + LOCKED：当前锁定的目标（tracking）
//   - 粗橙框 + TEMP LOST：短暂丢失时保留的最后锁定位置
//   - 多目标时：其余跟踪轨迹用蓝色框 + TRACK #id 标注；HUD 显示 tracks 数与选中目标 #id/兵种
//   - 顶部 HUD：模式/FPS/延迟/候选数/目标状态/距离/命令角/开火
//   - 左下角按键提示
void draw(
  cv::Mat & img, const std::list<auto_aim::Armor> & armors,
  const auto_aim::Armor * locked_armor, const std::list<auto_aim::Target> & targets,
  const io::Command & command, const Info & info);

// 多目标版本：额外传入 Tracker::tracks()，用于显示其余目标与选中目标编号/兵种。
void draw(
  cv::Mat & img, const std::list<auto_aim::Armor> & armors,
  const auto_aim::Armor * locked_armor, const std::list<auto_aim::Target> & targets,
  const io::Command & command, const Info & info,
  const std::vector<auto_aim::TrackInfo> & tracks);

// 打开/刷新 OpenCV 窗口；返回 false 表示用户按 q/ESC 或关闭了窗口。
bool show(cv::Mat & img, const std::string & window_name);
}  // namespace aim_view

#endif  // SRC__AIM_VIEW_HPP
