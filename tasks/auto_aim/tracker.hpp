// tasks/auto_aim/tracker.hpp — 跟踪器：1v1 单目标状态机 + 3v3 多目标轨迹与优先级选目标
//
// 1v1（battle_mode != "3v3"）：保持原有行为
//   lost -> tracking -> temp_lost -> lost；
//   多候选中按 score 选一个做单目标跟踪，最多返回 1 个 Target。
//
// 3v3（battle_mode == "3v3"）：多目标并行跟踪
//   - 每条 Track 维护独立 EKF（Target）、tentative/tracking/temp_lost 状态、
//     最近观测、detect_count/temp_lost_count、ArmorName 与优先级；
//   - 每帧先预测再用世界系位置做数据关联（ArmorType + 颜色 + 门限
//     association_radius + 速度*dt 余量），每条观测最多分配给一条轨迹；
//   - 连续 min_detect_count 帧命中后 tentative -> tracking；
//   - tracking 未关联转 temp_lost，保留 max_temp_lost_count 帧（可恢复），超时删除；
//   - dt > 0.1 s / dt < 0 等异常重置全部轨迹；EKF diverged 的轨迹删除；
//   - 选目标：步兵 > 哨兵 > 重装（ArmorName 分组由 tracker.target_priority 配置，
//     默认 步兵={two,three,four,five}、哨兵={sentry}、重装={one}；
//     其余/not_armor 未知，回退原 score 并在已知兵种之后）；
//     同优先级保持当前锁定（滞回），高优先级轨迹进入 tracking（确认）后切换；
//     当前轨迹丢失删除后重新选目标（先比优先级，同优先级 tracking 优先，再比 score）。
//
// Tracker::track() 仍返回 std::list<Target>：
//   - front() 为当前选中目标（Aimer 只取 front()）；
//   - 3v3 时其余已确认活动目标（tracking/temp_lost）排在选中目标之后；
//   - 1v1 最多返回 1 个；tentative 轨迹不会出现在返回列表里。
// state()/tracked_armor() 继续反映选中目标。
// 新增只读接口 tracks()/selected_track_id()/track_count()/multi_target() 供日志和可视化使用。
#ifndef AUTO_AIM__TRACKER_HPP
#define AUTO_AIM__TRACKER_HPP

#include <opencv2/core.hpp>

#include <array>
#include <chrono>
#include <cstddef>
#include <list>
#include <string>
#include <vector>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/target.hpp"

namespace auto_aim
{
// 单条轨迹的只读快照（日志/可视化/测试用，不参与跟踪内部状态）。
struct TrackInfo
{
  int id = -1;                              // 轨迹 id；Tracker 生命周期内单调递增
  std::string state = "tentative";          // "tentative" | "tracking" | "temp_lost"
  bool selected = false;                    // 是否为当前选中（锁定）目标
  bool updated = false;                     // 本帧是否关联到量测；false 时 Aimer 不开火
  int priority = 0;                         // 3=步兵, 2=哨兵, 1=重装, 0=未知(回退 score)
  std::string priority_group = "unknown";   // "infantry" | "sentry" | "heavy" | "unknown"
  ArmorName armor_name = not_armor;         // 最近的已知兵种/号数（未知观测不抹掉已知身份）
  std::string name = "not_armor";           // armor_name 的字符串形式
  ArmorType armor_type = small;
  int detect_count = 0;                     // 当前连续命中帧数
  int temp_lost_count = 0;                  // 当前连续丢失帧数
  int hits = 0;                             // 总命中帧数
  double score = 0.0;                       // 基础候选分（越小越优先），用于同优先级 tie-break
  Armor armor;                              // 最近一次关联到的观测（temp_lost 时保留最后一次）
  Target target;                            // EKF 快照

  double distance() const { return target.initialized() ? target.distance() : 0.0; }
};

class Tracker
{
public:
  explicit Tracker(const std::string & config_path);

  // armors 需已经过 Solver::solve。
  // 返回列表：front() 为选中目标；3v3 时其余已确认活动目标排在后面；1v1 最多 1 个。
  std::list<Target> track(
    const std::list<Armor> & armors, std::chrono::steady_clock::time_point timestamp,
    cv::Size image_size);

  std::string state() const;

  // 最近一次锁定/关联到的装甲板（含 2D 灯条/角点与 PnP 结果），仅供调试窗口高亮。
  // tracking 时为当前帧观测；temp_lost 时保留最后一次观测；lost 时返回 nullptr。
  const Armor * tracked_armor() const;

  // ---- 多目标/调试只读接口 ----
  // 所有存活轨迹快照：选中目标在前，随后是其他活动轨迹，最后是 tentative 轨迹。
  // 1v1 模式下最多 1 条（当前单目标）；无目标时为空。
  std::vector<TrackInfo> tracks() const;

  // 当前选中轨迹 id；无选中目标返回 -1。1v1 有目标时为 1。
  int selected_track_id() const;

  // 存活轨迹数（含 tentative）。1v1 有目标时为 1，否则 0。
  std::size_t track_count() const;

  // 是否启用 3v3 多目标模式（battle_mode == "3v3"）。
  bool multi_target() const { return multi_target_; }

private:
  enum class State
  {
    lost,
    tracking,
    temp_lost
  };

  enum class TrackState
  {
    tentative,
    tracking,
    temp_lost
  };

  struct Track
  {
    int id = 0;
    Target target;
    ArmorType type = small;
    ArmorName armor_name = not_armor;
    int priority = 0;
    TrackState state = TrackState::tentative;
    int detect_count = 0;
    int temp_lost_count = 0;
    int hits = 0;
    Armor last_armor;
    bool has_armor = false;
    double score = 0.0;
  };

  static const char * state_name(State state);
  static const char * track_state_name(TrackState state);
  bool is_valid_armor(const Armor & armor) const;
  double score(const Armor & armor, cv::Size image_size) const;
  const Armor * select_best(const std::list<Armor> & armors, cv::Size image_size) const;
  const Armor * associate(
    const std::list<Armor> & armors, std::chrono::steady_clock::time_point timestamp) const;
  void reset_target();

  // ---- 3v3 多目标内部实现 ----
  std::list<Target> track_multi(
    const std::list<Armor> & armors, std::chrono::steady_clock::time_point timestamp,
    cv::Size image_size);
  void reset_multi();
  int priority_of(ArmorName name) const;
  const Track * find_track(int id) const;
  void add_track(const Armor & armor, std::chrono::steady_clock::time_point timestamp,
                 cv::Size image_size);
  void apply_observation(
    Track & track, const Armor & armor, std::chrono::steady_clock::time_point timestamp,
    cv::Size image_size);
  void log_track_acquired(const Track & track) const;
  bool selection_better(const Track & a, const Track & b) const;
  void update_selection();
  std::vector<const Track *> ordered_tracks() const;
  TrackInfo make_info(const Track & track) const;

  Color enemy_color_ = blue;
  TargetParams params_;
  Target target_;

  State state_ = State::lost;
  std::string battle_mode_ = "1v1";
  bool multi_target_ = false;

  int min_detect_count_ = 3;
  int max_temp_lost_count_ = 15;
  double association_radius_ = 1.0;
  double association_max_margin_ = 1.0;  // 速度*dt 余量上限（m）

  // 1v1 单目标状态
  int detect_count_ = 0;
  int temp_lost_count_ = 0;
  bool candidate_valid_ = false;
  cv::Vec3d candidate_xyz_;

  Armor tracked_armor_;
  bool has_tracked_armor_ = false;

  // 3v3 多目标状态
  std::vector<Track> tracks_;
  int next_track_id_ = 1;
  int selected_id_ = -1;

  // 最近一次 track() 的图像尺寸（1v1 生成 TrackInfo.score 用）
  cv::Size last_image_size_{0, 0};

  // ArmorName -> 优先级（3v3 选目标用；1v1 不使用），由 load_priority_map 填充。
  std::array<int, static_cast<std::size_t>(not_armor) + 1> armor_priority_{};

  std::chrono::steady_clock::time_point last_timestamp_;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__TRACKER_HPP
