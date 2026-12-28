#include "tasks/auto_aim/tracker.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

// ============================================================================
// Tracker：把逐帧装甲板观测变成稳定 Target
//
// 两种模式，由 tracker.battle_mode 选择：
//
// 1v1（battle_mode != "3v3"，保持原行为）——单目标状态机：
//   lost      —— 还没有可信目标；每帧累积候选，连续 min_detect_count 帧后建 Target
//   tracking  —— 正常跟踪；用 EKF 预测位置和当前候选做最近邻关联
//   temp_lost —— 本帧没关联上；继续返回预测 Target（可控制），但 updated=false
//                所以 Aimer 不会开火；超过 max_temp_lost_count 回到 lost
//   候选选择更偏向图像中心；关联要求同 ArmorType + 世界系位置在门限内。
//
// 3v3（battle_mode == "3v3"）——多目标并行跟踪 + 优先级选目标：
//   每条 Track 独立维护 EKF 与状态：
//     tentative —— 新观测建轨，连续命中 min_detect_count 帧后转 tracking；
//                  未命中立即删除（避免单帧误检堆积）。
//     tracking  —— 正常跟踪；未关联转 temp_lost。
//     temp_lost —— 保留 max_temp_lost_count 帧预测，期间可恢复；超时删除。
//   数据关联：对每条轨迹用 EKF 预测当前位置，门限
//     association_radius + min(association_max_margin, |v| * dt_since_update)，
//     要求 ArmorType 相同、颜色为敌方色；把所有可行 (轨迹, 观测) 按世界系距离
//     从小到大全局贪心分配，保证每条观测最多分给一条轨迹、每条轨迹最多一个观测。
//     用世界系而不是图像系，是因为哨兵云台/底盘可能旋转，图像坐标会动。
//   target diverged 的轨迹删除；dt > 0.1 s 或 dt < 0（断流/时间戳异常）重置全部轨迹。
//
// 选目标：
//   优先级分组由 tracker.target_priority.{infantry,sentry,heavy} 配置，默认
//     步兵={two,three,four,five} > 哨兵={sentry} > 重装={one}；
//     未配置/not_armor/未列出的 ArmorName 优先级为 0（未知，回退原 score，排在已知兵种之后）。
//   规则：
//     - 当前选中轨迹只要还活着（tracking 或 temp_lost 宽限期内）就保持锁定；
//     - 同优先级（或更低优先级）挑战者不切换（滞回），避免每帧来回切；
//     - 只有更高优先级的轨迹进入 tracking（已确认且本帧可见）才切换；
//     - 当前轨迹删除（lost）后重新选：先比优先级；同优先级优先本帧可见(tracking)，
//       再比 score，最后先建轨优先；
//     - 同优先级内用原 score()（3v3 权重）做 tie-break，score 相同则先建轨优先。
//   注意：1v1 不使用优先级映射，仍完全按原 score 选候选。
//
// 输出约定：
//   track() 返回 std::list<Target>，front() 为选中目标，其余已确认活动目标随后；
//   Aimer 只使用 front()。tentative 轨迹不返回。1v1 最多返回 1 个 Target。
// ============================================================================

namespace auto_aim
{
namespace
{
constexpr double kMaxDt = 0.1;  // s，与 1v1 一致：相机断流/卡顿阈值

// 优先级数值越大越优先；0 = 未知（回退 score，排在已知兵种之后）。
constexpr int kPriorityUnknown = 0;
constexpr int kPriorityHeavy = 1;
constexpr int kPrioritySentry = 2;
constexpr int kPriorityInfantry = 3;

constexpr std::size_t kArmorNameCount = static_cast<std::size_t>(not_armor) + 1;

const char * priority_group_name(int priority)
{
  switch (priority) {
    case kPriorityInfantry:
      return "infantry";
    case kPrioritySentry:
      return "sentry";
    case kPriorityHeavy:
      return "heavy";
    default:
      return "unknown";
  }
}

const char * armor_name_name(ArmorName name)
{
  switch (name) {
    case one:
      return "one";
    case two:
      return "two";
    case three:
      return "three";
    case four:
      return "four";
    case five:
      return "five";
    case sentry:
      return "sentry";
    case outpost:
      return "outpost";
    case base:
      return "base";
    case not_armor:
      return "not_armor";
    default:
      return "unknown";
  }
}

std::string normalize_token(const std::string & raw)
{
  std::string out;
  out.reserve(raw.size());
  for (const char c : raw) {
    if (c == ' ' || c == '\t' || c == '\r' || c == '\n') continue;
    out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
  }
  return out;
}

// 配置里支持 ArmorName 枚举名，也兼容数字写法 "1"~"5"（便于后续按用户确认的号数映射）。
bool parse_armor_name(const std::string & raw, ArmorName & name)
{
  static const std::pair<const char *, ArmorName> kNames[] = {
    {"one", one},       {"two", two},     {"three", three},   {"four", four},
    {"five", five},     {"sentry", sentry}, {"outpost", outpost}, {"base", base},
    {"not_armor", not_armor}, {"1", one}, {"2", two},         {"3", three},
    {"4", four},        {"5", five},
  };
  const std::string token = normalize_token(raw);
  for (const auto & entry : kNames) {
    if (token == entry.first) {
      name = entry.second;
      return true;
    }
  }
  return false;
}

// 从 tracker.target_priority.{infantry,sentry,heavy} 读取分组映射；缺省用默认假设。
// 写入顺序由低优先级到高优先级，重复项保留更高优先级并告警。
void load_priority_map(
  const tools::Yaml & tracker, std::array<int, kArmorNameCount> & priorities)
{
  priorities.fill(kPriorityUnknown);

  if (tracker.has("target_priority") &&
      tracker["target_priority"].type() != tools::Yaml::Type::mapping) {
    tools::logger()->warn(
      "[Tracker] tracker.target_priority is not a mapping (expected infantry/sentry/heavy lists), "
      "use default mapping");
  }

  const std::vector<std::string> default_heavy = {"one"};
  const std::vector<std::string> default_sentry = {"sentry"};
  const std::vector<std::string> default_infantry = {"two", "three", "four", "five"};

  auto group = [&](const char * key, const std::vector<std::string> & fallback) {
    if (!tracker.has("target_priority")) return fallback;
    const auto & priority_config = tracker["target_priority"];
    if (!priority_config.has(key)) return fallback;
    try {
      return priority_config[key].as<std::vector<std::string>>();
    } catch (const std::exception & e) {
      tools::logger()->warn(
        "[Tracker] invalid tracker.target_priority.{} ({}), use default", key, e.what());
      return fallback;
    }
  };

  const auto heavy = group("heavy", default_heavy);
  const auto sentry = group("sentry", default_sentry);
  const auto infantry = group("infantry", default_infantry);

  auto assign = [&](const std::vector<std::string> & names, int priority, const char * group_name) {
    for (const auto & raw : names) {
      ArmorName name = not_armor;
      if (!parse_armor_name(raw, name)) {
        tools::logger()->warn(
          "[Tracker] target_priority.{}: unknown armor name '{}', ignored", group_name, raw);
        continue;
      }
      if (name == not_armor) {
        tools::logger()->warn(
          "[Tracker] target_priority.{}: 'not_armor' cannot be mapped, ignored", group_name);
        continue;
      }
      const std::size_t index = static_cast<std::size_t>(name);
      if (priorities[index] != kPriorityUnknown && priorities[index] != priority) {
        tools::logger()->warn(
          "[Tracker] target_priority: '{}' appears in both {} and {}, keep higher priority",
          raw, priority_group_name(priorities[index]), priority_group_name(priority));
        if (priorities[index] > priority) continue;
      }
      priorities[index] = priority;
    }
  };

  assign(heavy, kPriorityHeavy, "heavy");
  assign(sentry, kPrioritySentry, "sentry");
  assign(infantry, kPriorityInfantry, "infantry");
}

// 生效映射的紧凑摘要，启动日志用。
std::string priority_summary(const std::array<int, kArmorNameCount> & priorities)
{
  std::string result;
  const int order[] = {kPriorityInfantry, kPrioritySentry, kPriorityHeavy};
  for (const int priority : order) {
    if (!result.empty()) result += " ";
    result += priority_group_name(priority);
    result += "=[";
    bool first = true;
    for (std::size_t i = 0; i < kArmorNameCount; ++i) {
      if (priorities[i] != priority) continue;
      if (!first) result += ",";
      result += armor_name_name(static_cast<ArmorName>(i));
      first = false;
    }
    result += "]";
  }
  return result;
}

bool finite_xyz(const cv::Vec3d & xyz)
{
  return std::isfinite(xyz[0]) && std::isfinite(xyz[1]) && std::isfinite(xyz[2]);
}

VehicleMeasurement vehicle_measurement_from_armor(const Armor & armor)
{
  VehicleMeasurement m;
  m.xyz_in_world = armor.xyz_in_world;
  m.normal_yaw_in_world = armor.normal_yaw_in_world;
  m.normal_yaw_valid = armor.normal_yaw_valid;
  m.type = armor.type;
  m.reprojection_error = armor.reprojection_error;
  return m;
}

VehicleMeasurement vehicle_measurement_from_pose(const ArmorPose & pose)
{
  VehicleMeasurement m;
  m.xyz_in_world = pose.xyz_in_world;
  m.normal_yaw_in_world = pose.normal_yaw_in_world;
  m.normal_yaw_valid = pose.valid;
  m.type = pose.type;
  m.reprojection_error = pose.reprojection_error;
  return m;
}

struct VehicleObservation
{
  const Armor * armor = nullptr;
  // 主解 + Solver 提供的 small/big/IPPE 候选；用于车辆关联时选最自洽的观测。
  std::vector<VehicleMeasurement> measurements;
};

VehicleObservation make_vehicle_observation(const Armor & armor)
{
  VehicleObservation obs;
  obs.armor = &armor;
  const auto add = [&](const VehicleMeasurement & m) {
    if (!m.normal_yaw_valid || !finite_xyz(m.xyz_in_world)) return;
    for (const auto & existing : obs.measurements) {
      const double pos_diff = cv::norm(existing.xyz_in_world - m.xyz_in_world);
      const double yaw_diff =
        std::abs(tools::limit_rad(existing.normal_yaw_in_world - m.normal_yaw_in_world));
      if (existing.type == m.type && pos_diff < 0.01 && yaw_diff < 0.03) return;
    }
    obs.measurements.push_back(m);
  };
  for (const auto & pose : armor.pose_variants) {
    if (!pose.valid) continue;
    add(vehicle_measurement_from_pose(pose));
  }
  // 主解总是加入（若候选列表已含主解则按几何去重），保证候选开关关闭/
  // Armor 由测试直接构造时仍可用。
  add(vehicle_measurement_from_armor(armor));
  return obs;
}

constexpr double kVehicleTypeMismatchPenalty = 6.0;  // 代价单位与 match_plate 的归一化残差一致
}  // namespace

Tracker::Tracker(const std::string & config_path)
: last_timestamp_(std::chrono::steady_clock::now())
{
  const auto yaml = tools::load(config_path);
  const auto tracker = yaml["tracker"];

  const std::string enemy_color = tools::read<std::string>(yaml, "enemy_color", "blue");
  enemy_color_ = enemy_color == "red" ? Color::red : Color::blue;

  battle_mode_ = tools::read<std::string>(tracker, "battle_mode", "1v1");
  multi_target_ = battle_mode_ == "3v3";
  const std::string model = tools::read<std::string>(tracker, "model", "cv6");
  min_detect_count_ = tools::read<int>(tracker, "min_detect_count", 3);
  max_temp_lost_count_ = tools::read<int>(tracker, "max_temp_lost_count", 15);
  association_radius_ = tools::read<double>(tracker, "association_radius", 1.0);
  association_max_margin_ = tools::read<double>(tracker, "association_max_margin", 1.0);

  params_.accel_noise = tools::read<double>(tracker, "accel_noise", 5.0);
  params_.measurement_noise = tools::read<double>(tracker, "measurement_noise", 0.05);
  params_.max_speed = tools::read<double>(tracker, "max_speed", 20.0);

  if (min_detect_count_ < 1) min_detect_count_ = 1;
  if (max_temp_lost_count_ < 1) max_temp_lost_count_ = 1;
  if (association_radius_ < 0.1) association_radius_ = 0.1;
  if (!std::isfinite(association_max_margin_) || association_max_margin_ < 0.0) {
    association_max_margin_ = 1.0;
  }

  armor_priority_.fill(kPriorityUnknown);
  load_priority_map(tracker, armor_priority_);

  // vehicle 11 维整车模型配置（当前只用于 3v3；1v1 保持 cv6）。
  vehicle_model_ = model == "vehicle" && multi_target_;
  if (model == "vehicle" && !multi_target_) {
    tools::logger()->warn(
      "[Tracker] tracker.model=vehicle is currently only supported for battle_mode=3v3; "
      "fallback to cv6 for battle_mode={}",
      battle_mode_);
  }
  const auto vehicle = tracker["vehicle"];
  vehicle_params_.armor_num = tools::read<int>(vehicle, "armor_num", 4);
  vehicle_params_.radius_prior = tools::read<double>(vehicle, "radius_prior", 0.18);
  vehicle_params_.radius_min = tools::read<double>(vehicle, "radius_min", 0.06);
  vehicle_params_.radius_max = tools::read<double>(vehicle, "radius_max", 0.45);
  vehicle_params_.secondary_radius_prior =
    tools::read<double>(vehicle, "secondary_radius_prior", 0.0);
  vehicle_params_.secondary_radius_max =
    tools::read<double>(vehicle, "secondary_radius_max", 0.12);
  vehicle_params_.height_offset_prior = tools::read<double>(vehicle, "height_offset_prior", 0.0);
  vehicle_params_.height_offset_max = tools::read<double>(vehicle, "height_offset_max", 0.10);
  vehicle_params_.center_accel_noise = tools::read<double>(vehicle, "center_accel_noise", 3.0);
  vehicle_params_.yaw_accel_noise = tools::read<double>(vehicle, "yaw_accel_noise", 3.0);
  vehicle_params_.radius_walk = tools::read<double>(vehicle, "radius_walk", 0.002);
  vehicle_params_.geometry_walk = tools::read<double>(vehicle, "geometry_walk", 0.001);
  vehicle_params_.measurement_xy_noise =
    tools::read<double>(vehicle, "measurement_xy_noise", 0.03);
  vehicle_params_.measurement_z_noise =
    tools::read<double>(vehicle, "measurement_z_noise", 0.03);
  const double yaw_noise_deg = tools::read<double>(vehicle, "measurement_yaw_noise_deg", 8.6);
  vehicle_params_.measurement_yaw_noise = std::max(1e-3, tools::deg2rad(yaw_noise_deg));
  vehicle_params_.max_speed = tools::read<double>(vehicle, "max_speed", 20.0);
  vehicle_params_.max_yaw_rate = tools::read<double>(vehicle, "max_yaw_rate", 15.0);
  vehicle_params_.max_nis = tools::read<double>(vehicle, "max_nis", 9.0);
  vehicle_params_.estimate_secondary_geometry =
    tools::read<bool>(vehicle, "estimate_secondary_geometry", false);
  vehicle_params_.yaw_measurement_enabled =
    tools::read<bool>(vehicle, "yaw_measurement_enabled", true);
  const std::string aim_plate_mode =
    tools::read<std::string>(vehicle, "aim_plate_mode", "tracked");
  vehicle_params_.aim_plate_mode =
    aim_plate_mode == "best_facing" ? AimPlateMode::best_facing : AimPlateMode::tracked;
  vehicle_assoc_dist_ = tools::read<double>(vehicle, "max_association_dist", 0.45);
  const double max_yaw_deg = tools::read<double>(vehicle, "max_plate_yaw_error_deg", 60.0);
  vehicle_max_plate_yaw_error_ = std::max(0.1, tools::deg2rad(max_yaw_deg));
  vehicle_type_consistency_ = tools::read<bool>(vehicle, "type_consistency", true);
  const std::string type_prior = tools::read<std::string>(vehicle, "type_prior", "auto");
  if (type_prior == "small") {
    vehicle_type_prior_ = static_cast<int>(small);
  } else if (type_prior == "big") {
    vehicle_type_prior_ = static_cast<int>(big);
  } else {
    vehicle_type_prior_ = -1;
  }
  vehicle_type_lock_hits_ = tools::read<int>(vehicle, "type_lock_hits", 5);
  vehicle_allow_type_switch_ = tools::read<bool>(vehicle, "allow_type_switch", false);
  vehicle_lost_timeout_s_ = tools::read<double>(vehicle, "lost_timeout_s", 0.35);
  vehicle_new_track_sep_ = tools::read<double>(vehicle, "new_track_exclusion_dist", 0.5);
  vehicle_max_observation_ratio_ =
    tools::read<double>(vehicle, "max_observation_ratio", 0.0);
  vehicle_recovery_max_reproj_ =
    tools::read<double>(vehicle, "recovery_max_reprojection_error_px", 2.5);
  vehicle_tentative_max_missed_ =
    tools::read<int>(vehicle, "tentative_max_missed_frames", 0);
  vehicle_min_plate_z_ = tools::read<double>(vehicle, "min_plate_z_m", -1.0e9);
  if (vehicle_assoc_dist_ < 0.05) vehicle_assoc_dist_ = 0.05;
  if (vehicle_type_lock_hits_ < 0) vehicle_type_lock_hits_ = 0;
  if (vehicle_lost_timeout_s_ < 0.05) vehicle_lost_timeout_s_ = 0.05;
  if (vehicle_new_track_sep_ < 0.1) vehicle_new_track_sep_ = 0.1;
  if (vehicle_max_observation_ratio_ < 0.0) vehicle_max_observation_ratio_ = 0.0;
  if (vehicle_tentative_max_missed_ < 0) vehicle_tentative_max_missed_ = 0;

  tools::logger()->info(
    "[Tracker] enemy={}, battle_mode={}, model={}, min_detect={}, max_temp_lost={}, "
    "association={:.2f} m",
    enemy_color == "red" ? "red" : "blue", battle_mode_, vehicle_model_ ? "vehicle" : "cv6",
    min_detect_count_, max_temp_lost_count_, association_radius_);

  if (multi_target_) {
    tools::logger()->info(
      "[Tracker] 3v3 multi-target mode; target_priority: {}; unknown/not_armor -> score fallback; "
      "association_max_margin={:.2f} m",
      priority_summary(armor_priority_), association_max_margin_);
  } else {
    tools::logger()->info("[Tracker] 1v1 single-target mode; target_priority ignored");
  }
  if (vehicle_model_) {
    tools::logger()->info(
      "[Tracker] vehicle11: armor_num={}, r_prior={:.3f} [{:.2f},{:.2f}], l_prior={:.3f}, "
      "h_prior={:.3f}, estimate_geometry={}, assoc_dist={:.2f} m, max_yaw_err={:.1f} deg, "
      "type_consistency={}, type_prior={}, lock_hits={}, lost_timeout={:.2f} s, "
      "max_obs_ratio={:.2f}, recovery_max_reproj={:.2f} px, tentative_max_missed={}, "
      "min_plate_z={:.3f}, aim_plate_mode={}",
      vehicle_params_.armor_num, vehicle_params_.radius_prior, vehicle_params_.radius_min,
      vehicle_params_.radius_max, vehicle_params_.secondary_radius_prior,
      vehicle_params_.height_offset_prior, vehicle_params_.estimate_secondary_geometry,
      vehicle_assoc_dist_, tools::rad2deg(vehicle_max_plate_yaw_error_),
      vehicle_type_consistency_,
      vehicle_type_prior_ < 0 ? "auto" : (vehicle_type_prior_ == static_cast<int>(small) ? "small" : "big"),
      vehicle_type_lock_hits_, vehicle_lost_timeout_s_,
      vehicle_max_observation_ratio_, vehicle_recovery_max_reproj_,
      vehicle_tentative_max_missed_, vehicle_min_plate_z_,
      vehicle_params_.aim_plate_mode == AimPlateMode::best_facing ? "best_facing" : "tracked");
  }
}

std::list<Target> Tracker::track(
  const std::list<Armor> & armors, std::chrono::steady_clock::time_point timestamp,
  cv::Size image_size)
{
  last_image_size_ = image_size;
  if (multi_target_ && vehicle_model_) return track_multi_vehicle(armors, timestamp, image_size);
  if (multi_target_) return track_multi(armors, timestamp, image_size);

  // ======================= 1v1：原单目标状态机（行为保持不变） =======================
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

// ============================================================================
// 3v3 多目标跟踪
// ============================================================================
std::list<Target> Tracker::track_multi(
  const std::list<Armor> & armors, std::chrono::steady_clock::time_point timestamp,
  cv::Size image_size)
{
  const double dt = tools::delta_time(timestamp, last_timestamp_);
  last_timestamp_ = timestamp;

  // 相机断流/主循环卡顿/时间戳倒退：旧轨迹不可信，全部重置。
  if (!tracks_.empty() && (!std::isfinite(dt) || dt > kMaxDt || dt < 0.0)) {
    tools::logger()->warn(
      "[Tracker] invalid/large dt {:.3f}s, reset {} track(s)", dt, tracks_.size());
    reset_multi();
  }

  // 1) 观测过滤：必须已解算、敌方颜色、坐标有限。
  std::vector<const Armor *> observations;
  observations.reserve(armors.size());
  for (const auto & armor : armors) {
    if (!is_valid_armor(armor)) continue;
    if (!finite_xyz(armor.xyz_in_world)) continue;
    observations.push_back(&armor);
  }

  // 本帧 updated 先清零；只有真正关联到量测的轨迹才会在 Target::update 里置 true。
  for (auto & track : tracks_) track.target.clear_updated();

  // 2) 预测 + 数据关联：构造可行边，按世界系距离全局贪心分配（每条观测/轨迹最多匹配一次）。
  const int n_tracks = static_cast<int>(tracks_.size());
  const int n_obs = static_cast<int>(observations.size());

  struct Edge
  {
    double distance = 0.0;
    int track = -1;
    int obs = -1;
  };
  std::vector<Edge> edges;
  edges.reserve(static_cast<std::size_t>(n_tracks) * static_cast<std::size_t>(n_obs));

  for (int ti = 0; ti < n_tracks; ++ti) {
    const Track & track = tracks_[static_cast<std::size_t>(ti)];
    const cv::Vec3d predicted = track.target.predicted_xyz(timestamp);
    const double speed = cv::norm(track.target.velocity());
    const double since_update =
      std::max(0.0, tools::delta_time(timestamp, track.target.last_update()));
    const double radius =
      association_radius_ + std::min(association_max_margin_, speed * since_update);

    for (int oi = 0; oi < n_obs; ++oi) {
      const Armor & armor = *observations[static_cast<std::size_t>(oi)];
      if (armor.type != track.type) continue;
      const double distance = cv::norm(armor.xyz_in_world - predicted);
      if (distance <= radius) edges.push_back({distance, ti, oi});
    }
  }

  std::sort(edges.begin(), edges.end(), [](const Edge & a, const Edge & b) {
    if (a.distance != b.distance) return a.distance < b.distance;
    if (a.track != b.track) return a.track < b.track;
    return a.obs < b.obs;
  });

  std::vector<int> matched_obs(static_cast<std::size_t>(n_tracks), -1);
  std::vector<bool> obs_used(static_cast<std::size_t>(n_obs), false);
  for (const auto & edge : edges) {
    const auto ti = static_cast<std::size_t>(edge.track);
    const auto oi = static_cast<std::size_t>(edge.obs);
    if (matched_obs[ti] >= 0 || obs_used[oi]) continue;
    matched_obs[ti] = edge.obs;
    obs_used[oi] = true;
  }

  // 3) 轨迹生命周期更新
  std::vector<bool> keep(static_cast<std::size_t>(n_tracks), true);
  for (int ti = 0; ti < n_tracks; ++ti) {
    const auto index = static_cast<std::size_t>(ti);
    Track & track = tracks_[index];
    const int oi = matched_obs[index];

    if (oi >= 0) {
      const Armor & armor = *observations[static_cast<std::size_t>(oi)];
      apply_observation(track, armor, timestamp, image_size);
      if (track.target.diverged()) {
        tools::logger()->warn("[Tracker] track #{} diverged, drop", track.id);
        keep[index] = false;
      }
      continue;
    }

    // 未关联：tentative 直接丢弃（要求连续命中）；已确认轨迹进入 temp_lost。
    track.detect_count = 0;
    if (track.state == TrackState::tentative) {
      tools::logger()->debug("[Tracker] tentative track #{} dropped (missed)", track.id);
      keep[index] = false;
      continue;
    }
    if (track.target.diverged()) {
      tools::logger()->warn("[Tracker] track #{} diverged while lost, drop", track.id);
      keep[index] = false;
      continue;
    }

    ++track.temp_lost_count;
    track.state = TrackState::temp_lost;
    if (track.temp_lost_count > max_temp_lost_count_) {
      tools::logger()->info(
        "[Tracker] track #{} lost after {} missed frames", track.id, track.temp_lost_count);
      keep[index] = false;
    }
  }

  // 4) 压缩存活轨迹
  std::vector<Track> surviving;
  surviving.reserve(tracks_.size() + observations.size());
  for (int ti = 0; ti < n_tracks; ++ti) {
    const auto index = static_cast<std::size_t>(ti);
    if (!keep[index]) continue;
    surviving.push_back(std::move(tracks_[index]));
  }
  tracks_ = std::move(surviving);

  // 5) 未关联观测 -> 新 tentative 轨迹
  for (int oi = 0; oi < n_obs; ++oi) {
    if (obs_used[static_cast<std::size_t>(oi)]) continue;
    add_track(*observations[static_cast<std::size_t>(oi)], timestamp, image_size);
  }

  // 6) 选目标（滞回/切换/重选）
  update_selection();

  // 7) 输出：选中目标在最前，其余已确认活动目标按选目标排序在后；tentative 不返回。
  std::list<Target> targets;
  for (const Track * track : ordered_tracks()) {
    if (track->state == TrackState::tentative) continue;
    targets.push_back(track->target);
  }
  return targets;
}

// ============================================================================
// 3v3 vehicle 11 维模式：整车轨迹 + 板相位关联
// ============================================================================
bool Tracker::vehicle_type_allowed(const Track & track, ArmorType type) const
{
  if (!vehicle_type_consistency_ || track.type == type) return true;
  // 配置了类型先验时（如当前 3v3 靶车/步兵全为 small），锁定为该类型后直接拒绝
  // 另一尺寸候选；否则小/大解在阈值附近翻面会制造幽灵轨迹。
  if (
    vehicle_type_prior_ >= 0 &&
    track.type == static_cast<ArmorType>(vehicle_type_prior_) &&
    type != static_cast<ArmorType>(vehicle_type_prior_)) {
    return false;
  }
  // 未确认/未锁定的 tentative 允许先尝试另一种大小板假设；一旦确认后默认锁定，
  // 避免 big/small 交替把同一辆车拆成两组距离/幽灵轨迹。
  if (track.state == TrackState::tentative || track.hits < vehicle_type_lock_hits_) return true;
  return vehicle_allow_type_switch_;
}

void Tracker::add_vehicle_track(
  const Armor & armor, const VehicleMeasurement & measurement, ArmorType type,
  std::chrono::steady_clock::time_point timestamp, cv::Size image_size)
{
  Track track;
  track.id = next_track_id_++;
  track.vehicle = true;
  track.type = type;
  track.target = Target(vehicle_params_);
  if (!track.target.init_vehicle(measurement, timestamp, 0)) {
    tools::logger()->debug("[Tracker] vehicle track init failed (invalid normal yaw)");
    return;
  }
  track.target.set_selected_armor_index(0);
  track.last_armor = armor;
  track.last_armor.type = type;
  track.has_armor = true;
  track.last_observed_plate = 0;
  track.score = score(track.last_armor, image_size);
  track.priority = priority_of(armor.name);
  track.armor_name = armor.name;
  track.detect_count = 1;
  track.hits = 1;
  track.temp_lost_count = 0;
  track.matched_this_frame = true;
  track.new_this_frame = true;
  track.counted_this_frame = true;  // 本帧首次命中已在 detect_count/hits 中计入
  track.selected_plate_matched = true;
  track.best_matched_plate = 0;
  track.best_match_cost = 0.0;
  track.plate_matched.fill(false);
  track.plate_matched[0] = true;

  if (min_detect_count_ <= 1) {
    track.state = TrackState::tracking;
    log_track_acquired(track);
  } else {
    track.state = TrackState::tentative;
    tools::logger()->debug(
      "[Tracker] vehicle track #{} tentative (type={}, distance={:.2f} m)", track.id,
      type == big ? "big" : "small", track.target.distance());
  }
  tracks_.push_back(std::move(track));
}

bool Tracker::apply_vehicle_observation(
  Track & track, const Armor & armor, const VehicleMeasurement & measurement, ArmorType type,
  int plate, std::chrono::steady_clock::time_point timestamp, cv::Size image_size)
{
  if (!measurement.normal_yaw_valid) return false;
  const int previous_selected = track.target.selected_armor_index();
  const VehicleUpdateResult result =
    track.target.update_vehicle(measurement, timestamp, plate, true);
  if (!result.accepted) {
    tools::logger()->debug(
      "[Tracker] vehicle track #{} obs rejected (plate={}, nis={:.2f}, pos_err={:.3f} m)",
      track.id, plate, result.nis, result.pos_error);
    return false;
  }

  track.matched_this_frame = true;
  track.plate_matched[plate] = true;
  if (track.type != type) track.type = type;
  track.last_observed_plate = plate;

  const int observed_priority = priority_of(armor.name);
  if (observed_priority > 0) {
    track.armor_name = armor.name;
    track.priority = observed_priority;
  } else if (track.priority == kPriorityUnknown) {
    track.armor_name = armor.name;
  }

  // 选中板：当前选中板本帧有观测则保持；否则取本帧残差最小的匹配板。
  const bool was_selected = plate == previous_selected;
  if (was_selected) track.selected_plate_matched = true;
  if (was_selected || track.best_matched_plate < 0 || result.pos_error < track.best_match_cost) {
    track.best_matched_plate = plate;
    track.best_match_cost = result.pos_error;
    track.last_armor = armor;
    track.last_armor.type = type;
    track.has_armor = true;
  }
  track.score = score(track.last_armor, image_size);

  if (!track.counted_this_frame && !track.new_this_frame) {
    ++track.detect_count;
    ++track.hits;
    track.counted_this_frame = true;
  }
  track.temp_lost_count = 0;
  return true;
}

std::list<Target> Tracker::track_multi_vehicle(
  const std::list<Armor> & armors, std::chrono::steady_clock::time_point timestamp,
  cv::Size image_size)
{
  const double dt = tools::delta_time(timestamp, last_timestamp_);
  last_timestamp_ = timestamp;
  if (!tracks_.empty() && (!std::isfinite(dt) || dt > kMaxDt || dt < 0.0)) {
    tools::logger()->warn(
      "[Tracker] invalid/large dt {:.3f}s, reset {} vehicle track(s)", dt, tracks_.size());
    reset_multi();
  }

  // 1) 观测：过滤 + 收集候选量测（小/大板 + IPPE 双解 + 主解）。
  std::vector<VehicleObservation> observations;
  observations.reserve(armors.size());
  for (const auto & armor : armors) {
    if (!is_valid_armor(armor) || !finite_xyz(armor.xyz_in_world)) continue;
    // 跨板误配过滤：前板+侧板灯条被配成一块“超宽板”时 ratio 明显大于真实板；
    // 这类观测会产生约 1.4 m / 大 wpx 的幽灵轨迹，直接丢弃（0=关闭）。
    if (vehicle_max_observation_ratio_ > 0.0 && armor.ratio > vehicle_max_observation_ratio_) {
      tools::logger()->debug(
        "[Tracker] drop armor with ratio {:.2f} > {:.2f} (likely cross-pair, wpx={:.1f})",
        armor.ratio, vehicle_max_observation_ratio_,
        cv::norm(armor.right.center - armor.left.center));
      continue;
    }
    // 地面反光过滤：陶瓷地板上的蓝灯倒影 PnP 后 z 明显低于真实板（如 -0.61 vs -0.36 m），
    // 且 ratio/wpx 与真板几乎一样；用世界系高度下限剔除（默认 -1e9=关闭，需按场地/云台高度标定）。
    if (vehicle_min_plate_z_ > -1.0e8 && armor.xyz_in_world[2] < vehicle_min_plate_z_) {
      tools::logger()->debug(
        "[Tracker] drop armor below min_plate_z: z={:.3f} < {:.3f} m (likely floor reflection)",
        armor.xyz_in_world[2], vehicle_min_plate_z_);
      continue;
    }
    VehicleObservation obs = make_vehicle_observation(armor);
    if (obs.measurements.empty()) {
      tools::logger()->debug("[Tracker] skip armor without valid normal yaw");
      continue;
    }
    observations.push_back(std::move(obs));
  }

  // 本帧状态清理。
  for (auto & track : tracks_) {
    track.target.clear_updated();
    track.matched_this_frame = false;
    track.counted_this_frame = false;
    track.new_this_frame = false;
    track.selected_plate_matched = false;
    track.best_matched_plate = -1;
    track.best_match_cost = std::numeric_limits<double>::infinity();
    track.plate_matched.fill(false);
  }

  struct Edge
  {
    double cost = 0.0;
    int track = -1;
    int obs = -1;
    int measurement = -1;
    int plate = -1;
    ArmorType type = small;
  };
  const int existing_track_count = static_cast<int>(tracks_.size());
  std::vector<Edge> edges;

  // 2) 已有车辆 × 观测 × 候选量测：先按“位置+法向匹配代价”生成候选边。
  for (int ti = 0; ti < existing_track_count; ++ti) {
    const Track & track = tracks_[static_cast<std::size_t>(ti)];
    const bool recovering =
      track.state != TrackState::tentative &&
      (track.temp_lost_count > 0 || track.state == TrackState::temp_lost);
    for (int oi = 0; oi < static_cast<int>(observations.size()); ++oi) {
      const auto & obs = observations[static_cast<std::size_t>(oi)];
      for (int mi = 0; mi < static_cast<int>(obs.measurements.size()); ++mi) {
        const auto & m = obs.measurements[static_cast<std::size_t>(mi)];
        if (!vehicle_type_allowed(track, m.type)) continue;
        // temp_lost 恢复时只接受高质量 PnP（重投影低）；否则坏配对会在协方差
        // 放大后被接受，把整车状态拖到错误板/错误距离，随后真观测反而被 NIS 拒绝。
        if (
          recovering && vehicle_recovery_max_reproj_ > 0.0 &&
          m.reprojection_error > vehicle_recovery_max_reproj_) {
          continue;
        }
        const PlateMatch match =
          track.target.match_plate(m, timestamp, vehicle_assoc_dist_, vehicle_max_plate_yaw_error_);
        if (match.plate < 0) continue;
        Edge edge;
        edge.cost = match.cost + (m.type == track.type ? 0.0 : kVehicleTypeMismatchPenalty);
        edge.track = ti;
        edge.obs = oi;
        edge.measurement = mi;
        edge.plate = match.plate;
        edge.type = m.type;
        edges.push_back(edge);
      }
    }
  }
  std::sort(edges.begin(), edges.end(), [](const Edge & a, const Edge & b) {
    if (a.cost != b.cost) return a.cost < b.cost;
    if (a.track != b.track) return a.track < b.track;
    if (a.obs != b.obs) return a.obs < b.obs;
    return a.plate < b.plate;
  });

  std::vector<bool> obs_used(observations.size(), false);
  for (const auto & edge : edges) {
    const auto ti = static_cast<std::size_t>(edge.track);
    const auto oi = static_cast<std::size_t>(edge.obs);
    if (obs_used[oi]) continue;
    Track & track = tracks_[ti];
    if (track.plate_matched[static_cast<std::size_t>(edge.plate)]) continue;
    const auto & obs = observations[oi];
    const auto & m = obs.measurements[static_cast<std::size_t>(edge.measurement)];
    if (apply_vehicle_observation(
          track, *obs.armor, m, edge.type, edge.plate, timestamp, image_size)) {
      obs_used[oi] = true;
    }
  }

  // 3) 未匹配观测：先尝试挂到已有/新建车辆轨迹的其余板；仍不匹配才建新轨迹。
  //    这样同一辆车同时露出多块板时不会生成多条幽灵轨迹。
  for (std::size_t oi = 0; oi < observations.size(); ++oi) {
    if (obs_used[oi]) continue;
    const auto & obs = observations[oi];

    struct Candidate
    {
      bool valid = false;
      double cost = 0.0;
      int track = -1;
      int measurement = -1;
      int plate = -1;
      ArmorType type = small;
      bool plate_used = false;
    };
    Candidate best;
    for (int ti = 0; ti < static_cast<int>(tracks_.size()); ++ti) {
      const Track & track = tracks_[static_cast<std::size_t>(ti)];
      const bool recovering =
        track.state != TrackState::tentative &&
        (track.temp_lost_count > 0 || track.state == TrackState::temp_lost);
      for (int mi = 0; mi < static_cast<int>(obs.measurements.size()); ++mi) {
        const auto & m = obs.measurements[static_cast<std::size_t>(mi)];
        if (!vehicle_type_allowed(track, m.type)) continue;
        if (
          recovering && vehicle_recovery_max_reproj_ > 0.0 &&
          m.reprojection_error > vehicle_recovery_max_reproj_) {
          continue;
        }
        const PlateMatch match =
          track.target.match_plate(m, timestamp, vehicle_assoc_dist_, vehicle_max_plate_yaw_error_);
        if (match.plate < 0) continue;
        if (track.plate_matched[static_cast<std::size_t>(match.plate)]) {
          // 同板重复观测：记录为可挂到该轨迹，但不再更新；优先尝试其他板。
          if (!best.valid) {
            best.valid = true;
            best.cost = match.cost + 1e6;
            best.track = ti;
            best.measurement = mi;
            best.plate = match.plate;
            best.type = m.type;
            best.plate_used = true;
          }
          continue;
        }
        const double cost =
          match.cost + (m.type == track.type ? 0.0 : kVehicleTypeMismatchPenalty);
        if (!best.valid || best.plate_used || cost < best.cost) {
          best.valid = true;
          best.cost = cost;
          best.track = ti;
          best.measurement = mi;
          best.plate = match.plate;
          best.type = m.type;
          best.plate_used = false;
        }
      }
    }

    if (best.valid) {
      if (!best.plate_used) {
        Track & track = tracks_[static_cast<std::size_t>(best.track)];
        const auto & m = obs.measurements[static_cast<std::size_t>(best.measurement)];
        apply_vehicle_observation(
          track, *obs.armor, m, best.type, best.plate, timestamp, image_size);
      }
      // 已挂到现有车辆（同板重复/NIS 拒绝也视为已归入该车），不再新建幽灵轨迹。
      obs_used[oi] = true;
      continue;
    }

    // 离群抑制：未匹配观测若落在已有车辆中心附近（且没通过门限），更可能是
    // 误配对/坏 PnP，而不是一辆新车；不要为它生成幽灵 tentative 轨迹。
    bool near_existing_vehicle = false;
    for (const auto & track : tracks_) {
      if (!track.target.initialized()) continue;
      const cv::Vec3d predicted_center = track.target.predicted_center(timestamp);
      if (cv::norm(obs.armor->xyz_in_world - predicted_center) < vehicle_new_track_sep_) {
        near_existing_vehicle = true;
        break;
      }
    }
    if (near_existing_vehicle) {
      tools::logger()->debug(
        "[Tracker] unmatched obs near existing vehicle, drop as outlier (distance={:.2f} m)",
        obs.armor->distance);
      obs_used[oi] = true;
      continue;
    }

    // 新车辆轨迹：优先用类型先验（未配置时用 detector 主类型）、法向有效的候选初始化。
    const ArmorType preferred_type =
      vehicle_type_prior_ >= 0 ? static_cast<ArmorType>(vehicle_type_prior_) : obs.armor->type;
    int init_mi = -1;
    for (int mi = 0; mi < static_cast<int>(obs.measurements.size()); ++mi) {
      const auto & m = obs.measurements[static_cast<std::size_t>(mi)];
      if (m.type == preferred_type && m.normal_yaw_valid) {
        init_mi = mi;
        break;
      }
    }
    if (init_mi < 0 && vehicle_type_prior_ >= 0) {
      for (int mi = 0; mi < static_cast<int>(obs.measurements.size()); ++mi) {
        const auto & m = obs.measurements[static_cast<std::size_t>(mi)];
        if (m.type == obs.armor->type && m.normal_yaw_valid) {
          init_mi = mi;
          break;
        }
      }
    }
    if (init_mi < 0) {
      for (int mi = 0; mi < static_cast<int>(obs.measurements.size()); ++mi) {
        if (obs.measurements[static_cast<std::size_t>(mi)].normal_yaw_valid) {
          init_mi = mi;
          break;
        }
      }
    }
    if (init_mi < 0) {
      obs_used[oi] = true;
      continue;
    }
    const auto & m = obs.measurements[static_cast<std::size_t>(init_mi)];
    add_vehicle_track(*obs.armor, m, m.type, timestamp, image_size);
    obs_used[oi] = true;
  }

  // 4) 生命周期：确认/丢失（时间制）/发散淘汰。
  std::vector<bool> keep(tracks_.size(), true);
  for (std::size_t ti = 0; ti < tracks_.size(); ++ti) {
    Track & track = tracks_[ti];
    if (track.target.diverged()) {
      tools::logger()->warn("[Tracker] vehicle track #{} diverged, drop", track.id);
      keep[ti] = false;
      continue;
    }
    if (track.matched_this_frame) {
      if (!track.selected_plate_matched && track.best_matched_plate >= 0) {
        track.target.set_selected_armor_index(track.best_matched_plate);
      }
      if (track.state == TrackState::tentative) {
        if (track.detect_count >= min_detect_count_) {
          track.state = TrackState::tracking;
          track.temp_lost_count = 0;
          log_track_acquired(track);
        }
      } else if (track.state == TrackState::temp_lost) {
        tools::logger()->info(
          "[Tracker] vehicle track #{} recovered after {} missed frame(s), distance={:.2f} m",
          track.id, track.temp_lost_count, track.target.distance());
        track.state = TrackState::tracking;
        track.temp_lost_count = 0;
      } else {
        track.state = TrackState::tracking;
        track.temp_lost_count = 0;
      }
      continue;
    }

    if (track.state == TrackState::tentative) {
      // 新轨迹确认前允许短暂漏帧（例如快速移动/运动模糊导致的 1~2 帧漏检），
      // 且不把已累计的 detect_count 清零；超过容忍帧数才丢弃。
      ++track.temp_lost_count;
      if (track.temp_lost_count > vehicle_tentative_max_missed_) {
        tools::logger()->debug("[Tracker] vehicle track #{} tentative dropped (missed)", track.id);
        keep[ti] = false;
      }
      continue;
    }
    track.detect_count = 0;
    ++track.temp_lost_count;
    track.state = TrackState::temp_lost;
    const double elapsed = tools::delta_time(timestamp, track.target.last_update());
    if (elapsed > vehicle_lost_timeout_s_) {
      tools::logger()->info(
        "[Tracker] vehicle track #{} lost after {} missed frame(s), {:.3f} s", track.id,
        track.temp_lost_count, elapsed);
      keep[ti] = false;
    }
  }

  std::vector<Track> surviving;
  surviving.reserve(tracks_.size());
  for (std::size_t ti = 0; ti < tracks_.size(); ++ti) {
    if (keep[ti]) surviving.push_back(std::move(tracks_[ti]));
  }
  tracks_ = std::move(surviving);

  // 5) 选车 + 输出（与 cv6 3v3 一致：selected 在 front，其余已确认活动轨迹随后）。
  update_selection();

  std::list<Target> targets;
  for (const Track * track : ordered_tracks()) {
    if (track->state == TrackState::tentative) continue;
    targets.push_back(track->target);
  }
  return targets;
}

int Tracker::priority_of(ArmorName name) const
{
  const auto index = static_cast<std::size_t>(name);
  if (index >= armor_priority_.size()) return kPriorityUnknown;
  return armor_priority_[index];
}

const Tracker::Track * Tracker::find_track(int id) const
{
  if (id < 0) return nullptr;
  for (const auto & track : tracks_) {
    if (track.id == id) return &track;
  }
  return nullptr;
}

void Tracker::apply_observation(
  Track & track, const Armor & armor, std::chrono::steady_clock::time_point timestamp,
  cv::Size image_size)
{
  const TrackState previous_state = track.state;
  const int previous_temp_lost = track.temp_lost_count;

  track.target.update(armor, timestamp);
  track.last_armor = armor;
  track.has_armor = true;

  // 身份/优先级：已知兵种会覆盖更新；未知/not_armor 观测不抹掉已知身份，
  // 避免数字分类器偶发掉帧把已确认的步兵降成未知。
  const int observed_priority = priority_of(armor.name);
  if (observed_priority > 0) {
    track.armor_name = armor.name;
    track.priority = observed_priority;
  } else if (track.priority == kPriorityUnknown) {
    track.armor_name = armor.name;
  }

  track.score = score(armor, image_size);
  ++track.detect_count;
  ++track.hits;
  track.temp_lost_count = 0;

  if (previous_state == TrackState::tentative) {
    if (track.detect_count >= min_detect_count_) {
      track.state = TrackState::tracking;
      log_track_acquired(track);
    }
    return;
  }

  track.state = TrackState::tracking;
  if (previous_state == TrackState::temp_lost) {
    tools::logger()->info(
      "[Tracker] track #{} recovered after {} missed frame(s), distance={:.2f} m", track.id,
      previous_temp_lost, track.target.distance());
  }
}

void Tracker::add_track(
  const Armor & armor, std::chrono::steady_clock::time_point timestamp, cv::Size image_size)
{
  Track track;
  track.id = next_track_id_++;
  track.target = Target(params_);
  track.target.init(armor, timestamp);
  track.type = armor.type;
  track.last_armor = armor;
  track.has_armor = true;
  track.score = score(armor, image_size);
  track.priority = priority_of(armor.name);
  track.armor_name = armor.name;
  track.detect_count = 1;
  track.temp_lost_count = 0;
  track.hits = 1;

  if (track.target.diverged()) {
    tools::logger()->warn("[Tracker] track #{} diverged at creation, drop", track.id);
    return;
  }

  if (min_detect_count_ <= 1) {
    track.state = TrackState::tracking;
    log_track_acquired(track);
  } else {
    track.state = TrackState::tentative;
    tools::logger()->debug(
      "[Tracker] track #{} tentative (name={}, priority={}, distance={:.2f} m)", track.id,
      armor_name_name(track.armor_name), priority_group_name(track.priority),
      track.target.distance());
  }
  tracks_.push_back(std::move(track));
}

void Tracker::log_track_acquired(const Track & track) const
{
  tools::logger()->info(
    "[Tracker] track #{} acquired type={} name={} priority={} distance={:.2f} m", track.id,
    track.type == big ? "big" : "small", armor_name_name(track.armor_name),
    priority_group_name(track.priority), track.target.distance());
}

bool Tracker::selection_better(const Track & a, const Track & b) const
{
  // 重新选目标的排序：
  // 1) 优先级高（步兵 > 哨兵 > 重装；未知=0 最低）；
  // 2) 同优先级本帧可见（tracking）优先于 temp_lost；
  // 3) 同优先级用原 score 做 tie-break（越小越优先）；4) 先建轨优先。
  if (a.priority != b.priority) return a.priority > b.priority;
  const bool a_tracking = a.state == TrackState::tracking;
  const bool b_tracking = b.state == TrackState::tracking;
  if (a_tracking != b_tracking) return a_tracking;
  if (a.score != b.score) return a.score < b.score;
  return a.id < b.id;
}

void Tracker::update_selection()
{
  const int previous_id = selected_id_;
  const Track * current = find_track(selected_id_);
  if (current != nullptr && current->state == TrackState::tentative) current = nullptr;

  const Track * chosen = current;
  const char * reason = nullptr;

  if (current == nullptr) {
    // 当前没有选中目标（首次或当前轨迹已丢失删除）：重新选。
    // 先比优先级；同优先级本帧可见(tracking)优先，再 score / id。
    const Track * best = nullptr;
    for (const auto & track : tracks_) {
      if (track.state == TrackState::tentative) continue;
      if (best == nullptr || selection_better(track, *best)) best = &track;
    }
    if (best != nullptr) {
      chosen = best;
      reason = previous_id >= 0 ? "reselect_after_loss" : "acquire";
    }
  } else {
    // 滞回：当前轨迹还活着就保持锁定；只有更高优先级且本帧确认可见（tracking）
    // 的挑战者才切换。同优先级/更低优先级一律不切，避免每帧来回切。
    const Track * challenger = nullptr;
    for (const auto & track : tracks_) {
      if (track.id == current->id) continue;
      if (track.state != TrackState::tracking) continue;
      if (track.priority <= current->priority) continue;
      if (challenger == nullptr || selection_better(track, *challenger)) challenger = &track;
    }
    if (challenger != nullptr) {
      chosen = challenger;
      reason = "higher_priority";
    }
  }

  const int new_id = chosen != nullptr ? chosen->id : -1;
  if (new_id == previous_id) {
    selected_id_ = new_id;
    return;
  }

  if (new_id < 0) {
    tools::logger()->info("[Tracker] selection cleared (track #{} lost)", previous_id);
  } else if (previous_id < 0) {
    tools::logger()->info(
      "[Tracker] selected track #{} (name={}, priority={}, distance={:.2f} m)", new_id,
      armor_name_name(chosen->armor_name), priority_group_name(chosen->priority),
      chosen->target.distance());
  } else {
    tools::logger()->info(
      "[Tracker] switch target #{} -> #{} (reason={}, name={}, priority={}, distance={:.2f} m)",
      previous_id, new_id, reason, armor_name_name(chosen->armor_name),
      priority_group_name(chosen->priority), chosen->target.distance());
  }
  selected_id_ = new_id;
}

std::vector<const Tracker::Track *> Tracker::ordered_tracks() const
{
  struct Entry
  {
    const Track * track = nullptr;
    bool selected = false;
    bool active = false;
  };

  std::vector<Entry> entries;
  entries.reserve(tracks_.size());
  for (const auto & track : tracks_) {
    const bool active = track.state != TrackState::tentative;
    entries.push_back({&track, active && track.id == selected_id_, active});
  }

  std::sort(entries.begin(), entries.end(), [](const Entry & a, const Entry & b) {
    if (a.selected != b.selected) return a.selected;
    if (a.active != b.active) return a.active;
    if (!a.active) return a.track->id < b.track->id;
    // 与重新选目标排序一致：优先级 -> 本帧可见 -> score -> id。
    if (a.track->priority != b.track->priority) return a.track->priority > b.track->priority;
    const bool a_tracking = a.track->state == TrackState::tracking;
    const bool b_tracking = b.track->state == TrackState::tracking;
    if (a_tracking != b_tracking) return a_tracking;
    if (a.track->score != b.track->score) return a.track->score < b.track->score;
    return a.track->id < b.track->id;
  });

  std::vector<const Track *> result;
  result.reserve(entries.size());
  for (const auto & entry : entries) result.push_back(entry.track);
  return result;
}

TrackInfo Tracker::make_info(const Track & track) const
{
  TrackInfo info;
  info.id = track.id;
  info.state = track_state_name(track.state);
  info.selected = track.id == selected_id_;
  info.updated = track.target.updated();
  info.priority = track.priority;
  info.priority_group = priority_group_name(track.priority);
  info.armor_name = track.armor_name;
  info.name = armor_name_name(track.armor_name);
  info.armor_type = track.type;
  info.detect_count = track.detect_count;
  info.temp_lost_count = track.temp_lost_count;
  info.hits = track.hits;
  info.score = track.score;
  info.armor = track.last_armor;
  info.target = track.target;
  info.vehicle = track.vehicle;
  if (track.vehicle && track.target.vehicle_mode() && track.target.initialized()) {
    const VehicleState s = track.target.vehicle_state();
    info.vehicle_center = s.center;
    info.vehicle_yaw = s.yaw;
    info.vehicle_yaw_rate = s.yaw_rate;
    info.vehicle_radius = s.radius;
    info.vehicle_secondary_radius = s.secondary_radius;
    info.vehicle_height_offset = s.height_offset;
    info.armor_count = track.target.armor_count();
    info.selected_armor = track.target.selected_armor_index();
    const auto stamp = track.target.last_update();
    info.armor_centers.reserve(static_cast<std::size_t>(info.armor_count));
    info.armor_yaws.reserve(static_cast<std::size_t>(info.armor_count));
    for (int k = 0; k < info.armor_count; ++k) {
      info.armor_centers.push_back(track.target.predicted_armor_xyz(k, stamp));
      info.armor_yaws.push_back(track.target.predicted_armor_yaw(k, stamp));
    }
  }
  return info;
}

void Tracker::reset_multi()
{
  tracks_.clear();
  selected_id_ = -1;
  // next_track_id_ 不归零：重置前后的轨迹 id 仍可区分，便于看日志。
}

std::string Tracker::state() const
{
  if (multi_target_) {
    const Track * selected = find_track(selected_id_);
    if (selected == nullptr || selected->state == TrackState::tentative) return "lost";
    return track_state_name(selected->state);
  }
  return state_name(state_);
}

const Armor * Tracker::tracked_armor() const
{
  if (multi_target_) {
    const Track * selected = find_track(selected_id_);
    if (selected == nullptr || !selected->has_armor) return nullptr;
    return &selected->last_armor;
  }
  return has_tracked_armor_ ? &tracked_armor_ : nullptr;
}

std::vector<TrackInfo> Tracker::tracks() const
{
  std::vector<TrackInfo> result;
  if (multi_target_) {
    result.reserve(tracks_.size());
    for (const Track * track : ordered_tracks()) result.push_back(make_info(*track));
    return result;
  }

  // 1v1：把单目标状态包装成一条 TrackInfo（id=1），便于统一日志/可视化接口。
  if (state_ == State::lost || !has_tracked_armor_) return result;
  TrackInfo info;
  info.id = 1;
  info.state = state_name(state_);
  info.selected = true;
  info.updated = target_.updated();
  info.priority = priority_of(tracked_armor_.name);
  info.priority_group = priority_group_name(info.priority);
  info.armor_name = tracked_armor_.name;
  info.name = armor_name_name(tracked_armor_.name);
  info.armor_type = tracked_armor_.type;
  info.detect_count = detect_count_;
  info.temp_lost_count = temp_lost_count_;
  info.hits = target_.update_count();
  if (last_image_size_.width > 0 && last_image_size_.height > 0) {
    info.score = score(tracked_armor_, last_image_size_);
  }
  info.armor = tracked_armor_;
  info.target = target_;
  result.push_back(std::move(info));
  return result;
}

int Tracker::selected_track_id() const
{
  if (multi_target_) return selected_id_;
  return (state_ == State::lost || !has_tracked_armor_) ? -1 : 1;
}

std::size_t Tracker::track_count() const
{
  if (multi_target_) return tracks_.size();
  return (state_ == State::lost || !has_tracked_armor_) ? 0 : 1;
}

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

const char * Tracker::track_state_name(TrackState state)
{
  switch (state) {
    case TrackState::tentative:
      return "tentative";
    case TrackState::tracking:
      return "tracking";
    case TrackState::temp_lost:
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
