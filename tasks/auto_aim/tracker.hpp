// tasks/auto_aim/tracker.hpp — 单目标跟踪 + 丢失状态机
//
// lost -> tracking -> temp_lost -> lost。
// - lost：连续 min_detect_count 帧后建 Target；
// - tracking：EKF 预测 + 最近邻关联；
// - temp_lost：继续预测控制，但 updated=false，Aimer 不允许开火。
// 当前只维护一个 Target；3v3 多目标并行跟踪是 P1。
#ifndef AUTO_AIM__TRACKER_HPP
#define AUTO_AIM__TRACKER_HPP

#include <opencv2/core.hpp>

#include <chrono>
#include <list>
#include <string>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/target.hpp"

namespace auto_aim
{
class Tracker
{
public:
  explicit Tracker(const std::string & config_path);

  // armors 需已经过 Solver::solve
  std::list<Target> track(
    const std::list<Armor> & armors, std::chrono::steady_clock::time_point timestamp,
    cv::Size image_size);

  std::string state() const;

  // 最近一次锁定/关联到的装甲板（含 2D 灯条/角点与 PnP 结果），仅供调试窗口高亮。
  // tracking 时为当前帧观测；temp_lost 时保留最后一次观测；lost 时返回 nullptr。
  const Armor * tracked_armor() const
  {
    return has_tracked_armor_ ? &tracked_armor_ : nullptr;
  }

private:
  enum class State
  {
    lost,
    tracking,
    temp_lost
  };

  static const char * state_name(State state);
  bool is_valid_armor(const Armor & armor) const;
  double score(const Armor & armor, cv::Size image_size) const;
  const Armor * select_best(const std::list<Armor> & armors, cv::Size image_size) const;
  const Armor * associate(
    const std::list<Armor> & armors, std::chrono::steady_clock::time_point timestamp) const;
  void reset_target();

  Color enemy_color_ = blue;
  TargetParams params_;
  Target target_;

  State state_ = State::lost;
  std::string battle_mode_ = "1v1";

  int min_detect_count_ = 3;
  int max_temp_lost_count_ = 15;
  double association_radius_ = 1.0;

  int detect_count_ = 0;
  int temp_lost_count_ = 0;
  bool candidate_valid_ = false;
  cv::Vec3d candidate_xyz_;

  Armor tracked_armor_;
  bool has_tracked_armor_ = false;

  std::chrono::steady_clock::time_point last_timestamp_;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__TRACKER_HPP
