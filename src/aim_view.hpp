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
#include "tasks/auto_aim/aim_debug.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/fire_controller.hpp"
#include "tasks/auto_aim/projection.hpp"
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
  // 可选：HUD 追加开火/发送状态；旧调用方留空即可。
  std::string fire_mode;       // NO_FIRE / AUTO_AIM / AUTO_FIRE
  bool friction_on = false;    // 仅按上行命令推断；下位机无反馈
  bool send_enabled = true;
};

// 实时 EKF/提前弹道/开火/链路叠加层（只读；指针在 draw() 期间有效）。
// 由 sentry_main / infantry_main / auto_aim_offline_test / preview_serial 填充。
struct DebugOverlay
{
  const auto_aim::AimDebug * aim = nullptr;
  const auto_aim::Projection * projection = nullptr;
  const auto_aim::FireStatus * fire = nullptr;

  // 发送/链路状态（HUD 的 TX 层；下位机执行层无反馈，单独标明 n/a）
  bool tx_enabled = true;          // 当前允许发送 0x0001
  double tx_hz = 0.0;              // 实际发送频率；0=每相机帧
  double tx_age_ms = -1.0;         // 距最近一次发送的毫秒数；<0 表示尚未发送
  int tx_fire_mode = -1;           // 最近一次发送的 fire_mode（-1=未发）
  int tx_target_state = -1;        // 最近一次发送的 target_state
  bool heartbeat_enabled = false;
  bool heartbeat_active = false;

  // 安全状态：手动模式（下位机 IDLE，VRA/SWD 可直接开火）、安全跟踪、开火闸。
  bool manual_mode = false;       // true: 下位机不在 AUTO_AIM；上位机不发送；手动 VRA/SWD 可开火
  bool safe_tracking = false;     // true: --tracking-only，仅 NO_FIRE（摩擦轮 OFF/拨弹停）
  bool live_fire_armed = false;   // true: 显式 --allow-fire 且配置 auto_fire=true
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

// M2 整车框（只读可视化）：用 TrackInfo 的 11D 整车状态（vehicle_center / vehicle_radius /
// armor_centers）和 Projection，把“环 + 车体余量”的 3D 采样点投影成像素外接框。
// 该框仅用于画面显示，不参与检测、跟踪、瞄准或开火；M1 灯条聚类不在此路径。
// 返回 false 表示该轨迹不是整车轨迹 / 没有有效投影（如目标在相机后方或画面外）。
bool vehicle_box_px(
  const auto_aim::TrackInfo & track, const auto_aim::Projection & projection,
  cv::Rect & box_out);

// 多目标版本：额外传入 Tracker::tracks()，用于显示其余目标与选中目标编号/兵种。
// overlay 非空时绘制 EKF 提前量/弹道/开火/链路叠加层与右侧面板；为空保持旧行为。
// 11D 整车轨迹在 overlay.projection 可用时额外画一层细的淡紫色整车框（M2），
// 选中目标用较亮颜色，其余轨迹用暗色；这是纯可视化叠加，不改变任何控制量。
void draw(
  cv::Mat & img, const std::list<auto_aim::Armor> & armors,
  const auto_aim::Armor * locked_armor, const std::list<auto_aim::Target> & targets,
  const io::Command & command, const Info & info,
  const std::vector<auto_aim::TrackInfo> & tracks,
  const DebugOverlay * overlay = nullptr);

// 打开/刷新 OpenCV 窗口；返回 false 表示用户按 q/ESC 或关闭了窗口。
bool show(cv::Mat & img, const std::string & window_name);
}  // namespace aim_view

#endif  // SRC__AIM_VIEW_HPP
