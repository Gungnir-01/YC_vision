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

  tools::logger()->info(
    "[Tracker] enemy={}, battle_mode={}, min_detect={}, max_temp_lost={}, association={:.2f} m",
    enemy_color == "red" ? "red" : "blue", battle_mode_, min_detect_count_,
    max_temp_lost_count_, association_radius_);

  if (multi_target_) {
    tools::logger()->info(
      "[Tracker] 3v3 multi-target mode; target_priority: {}; unknown/not_armor -> score fallback; "
      "association_max_margin={:.2f} m",
      priority_summary(armor_priority_), association_max_margin_);
  } else {
    tools::logger()->info("[Tracker] 1v1 single-target mode; target_priority ignored");
  }
}

std::list<Target> Tracker::track(
  const std::list<Armor> & armors, std::chrono::steady_clock::time_point timestamp,
  cv::Size image_size)
{
  last_image_size_ = image_size;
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
