#include "tasks/auto_aim/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

// ============================================================================
// Tracker：把逐帧装甲板观测变成稳定 Target
//
// 三个状态：
//   lost      —— 还没有可信目标；每帧累积候选，连续 min_detect_count 帧后建 Target
//   tracking  —— 正常跟踪；用 EKF 预测位置和当前候选做最近邻关联
//   temp_lost —— 本帧没关联上；继续返回预测 Target（可控制），但 updated=false
//                所以 Aimer 不会开火；超过 max_temp_lost_count 回到 lost
//
// 候选选择（lost 时）：
//   1v1：更偏向图像中心（已经在准心附近的目标）
//   3v3：加权 3D 距离 + 图像中心，给后续多目标策略留接口
//
// 关联（tracking 时）：
//   同 ArmorType + 世界系位置离 EKF 预测最近 + 在 association_radius 内。
//   用世界系而不是图像系，是因为哨兵云台/底盘可能旋转，图像坐标会动。
//
// 注意：当前只维护一个 Target；3v3 的“多目标并行跟踪”是 P1，
//       现在是多候选筛选 + 单目标跟踪。
// ============================================================================

namespace auto_aim
{
Tracker::Tracker(const std::string & config_path)
: last_timestamp_(std::chrono::steady_clock::now())
{
  const auto yaml = tools::load(config_path);
  const auto tracker = yaml["tracker"];

  const std::string enemy_color = tools::read<std::string>(yaml, "enemy_color", "blue");
  enemy_color_ = enemy_color == "red" ? Color::red : Color::blue;

  battle_mode_ = tools::read<std::string>(tracker, "battle_mode", "1v1");
  min_detect_count_ = tools::read<int>(tracker, "min_detect_count", 3);
  max_temp_lost_count_ = tools::read<int>(tracker, "max_temp_lost_count", 15);
  association_radius_ = tools::read<double>(tracker, "association_radius", 1.0);

  params_.accel_noise = tools::read<double>(tracker, "accel_noise", 5.0);
  params_.measurement_noise = tools::read<double>(tracker, "measurement_noise", 0.05);
  params_.max_speed = tools::read<double>(tracker, "max_speed", 20.0);

  if (min_detect_count_ < 1) min_detect_count_ = 1;
  if (max_temp_lost_count_ < 1) max_temp_lost_count_ = 1;
  if (association_radius_ < 0.1) association_radius_ = 0.1;

  tools::logger()->info(
    "[Tracker] enemy={}, battle_mode={}, min_detect={}, max_temp_lost={}, association={:.2f} m",
    enemy_color == "red" ? "red" : "blue", battle_mode_, min_detect_count_,
    max_temp_lost_count_, association_radius_);
}

std::list<Target> Tracker::track(
  const std::list<Armor> & armors, std::chrono::steady_clock::time_point timestamp,
  cv::Size image_size)
{
  const double dt = tools::delta_time(timestamp, last_timestamp_);
  last_timestamp_ = timestamp;

  // 相机断流/主循环卡顿：dt 变大时旧状态不可信，直接重置。
  if (state_ != State::lost && dt > 0.1) {
    tools::logger()->warn("[Tracker] large dt {:.3f}s, reset", dt);
    state_ = State::lost;
    reset_target();
    detect_count_ = 0;
    temp_lost_count_ = 0;
  }

  // ---------------- lost：捕获阶段 ----------------
  if (state_ == State::lost) {
    const Armor * candidate = select_best(armors, image_size);
    if (candidate == nullptr) {
      detect_count_ = 0;
      candidate_valid_ = false;
      return {};
    }

    // 如果候选突然跳了 >0.5 m，认为不是同一个目标，重新计数，
    // 避免把两次不同误检累加成“连续检测”。
    if (!candidate_valid_ || cv::norm(candidate->xyz_in_world - candidate_xyz_) > 0.5) {
      detect_count_ = 0;
    }

    candidate_valid_ = true;
    candidate_xyz_ = candidate->xyz_in_world;
    ++detect_count_;

    if (detect_count_ < min_detect_count_) return {};

    // 连续检测足够多，才创建 Target。
    // 这样可以显著降低单帧误检造成的“假锁定”。
    target_ = Target(params_);
    target_.init(*candidate, timestamp);
    tracked_armor_ = *candidate;
    has_tracked_armor_ = true;
    state_ = State::tracking;
    temp_lost_count_ = 0;
    detect_count_ = 0;
    tools::logger()->info(
      "[Tracker] target acquired type={}, distance={:.2f} m",
      target_.type() == ArmorType::big ? "big" : "small", target_.distance());
    return {target_};
  }

  // ---------------- tracking / temp_lost ----------------
  // 每帧先清 updated；只有本帧真正关联到量测时才重新置 true。
  // Aimer 用 updated 判断“能不能开火”，所以短暂丢失期间只控制、不开火。
  target_.clear_updated();

  const Armor * matched = associate(armors, timestamp);
  if (matched == nullptr) {
    ++temp_lost_count_;
    state_ = State::temp_lost;
    if (temp_lost_count_ > max_temp_lost_count_) {
      tools::logger()->info("[Tracker] target lost");
      state_ = State::lost;
      reset_target();
      temp_lost_count_ = 0;
      return {};
    }
    return {target_};
  }

  target_.update(*matched, timestamp);
  tracked_armor_ = *matched;
  has_tracked_armor_ = true;
  if (target_.diverged()) {
    tools::logger()->warn("[Tracker] target diverged, reset");
    state_ = State::lost;
    reset_target();
    temp_lost_count_ = 0;
    return {};
  }

  state_ = State::tracking;
  temp_lost_count_ = 0;
  return {target_};
}

std::string Tracker::state() const { return state_name(state_); }

const char * Tracker::state_name(State state)
{
  switch (state) {
    case State::lost:
      return "lost";
    case State::tracking:
      return "tracking";
    case State::temp_lost:
      return "temp_lost";
    default:
      return "unknown";
  }
}

bool Tracker::is_valid_armor(const Armor & armor) const
{
  return armor.solved && armor.color == enemy_color_;
}

double Tracker::score(const Armor & armor, cv::Size image_size) const
{
  // 候选打分：越小越好。
  // 1v1 更看重“离图像中心近”（云台已经大致指向的目标）；
  // 3v3 更看重 3D 距离（威胁更大/更近），中心权重降低。
  const cv::Point2f image_center(
    static_cast<float>(image_size.width) * 0.5f, static_cast<float>(image_size.height) * 0.5f);
  const double diagonal = std::max(1.0, cv::norm(cv::Point2f(
                                        static_cast<float>(image_size.width),
                                        static_cast<float>(image_size.height))));
  const double center_distance = cv::norm(armor.center - image_center) / diagonal;
  const double depth = std::min(armor.distance / 10.0, 1.0);

  const bool v3 = battle_mode_ == "3v3";
  const double center_weight = v3 ? 0.4 : 0.8;
  const double depth_weight = v3 ? 0.6 : 0.2;
  return center_weight * center_distance + depth_weight * depth;
}

const Armor * Tracker::select_best(const std::list<Armor> & armors, cv::Size image_size) const
{
  const Armor * best = nullptr;
  double best_score = std::numeric_limits<double>::infinity();

  for (const auto & armor : armors) {
    if (!is_valid_armor(armor)) continue;
    const double current = score(armor, image_size);
    if (best == nullptr || current < best_score) {
      best = &armor;
      best_score = current;
    }
  }
  return best;
}

const Armor * Tracker::associate(
  const std::list<Armor> & armors, std::chrono::steady_clock::time_point timestamp) const
{
  // 关联门限：基础半径 + 速度*时间的外推余量。
  // 目标越快/两帧间隔越大，允许的位置偏差越大；上限 +1 m，避免门限无限大。
  const cv::Vec3d predicted = target_.predicted_xyz(timestamp);
  const double speed = cv::norm(target_.velocity());
  const double dt = std::max(0.0, tools::delta_time(timestamp, target_.last_update()));
  const double radius = association_radius_ + std::min(1.0, speed * dt);

  const Armor * best = nullptr;
  double best_distance = std::numeric_limits<double>::infinity();

  for (const auto & armor : armors) {
    if (!is_valid_armor(armor)) continue;
    if (armor.type != target_.type()) continue;

    const double distance = cv::norm(armor.xyz_in_world - predicted);
    if (distance > radius) continue;

    if (best == nullptr || distance < best_distance) {
      best = &armor;
      best_distance = distance;
    }
  }
  return best;
}

void Tracker::reset_target()
{
  target_ = Target(params_);
  tracked_armor_ = Armor{};
  has_tracked_armor_ = false;
}
}  // namespace auto_aim
