// tasks/auto_aim/aimer.hpp — 决策器：提前量、弹道、开火判定
//
// 预测目标未来位置 -> 解空气阻力弹道 -> 期望 yaw/pitch -> 绝对/相对角命令。
// 开火要求：目标本帧有效(updated)、auto_fire、弹道可解、命令角误差在
// 近/远距离容差内。无目标/不可解时 control=false，下位机回手动。
#ifndef AUTO_AIM__AIMER_HPP
#define AUTO_AIM__AIMER_HPP

#include <chrono>
#include <list>
#include <string>

#include "io/command.hpp"
#include "tasks/auto_aim/aim_debug.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_aim/transform.hpp"

namespace auto_aim
{
class Aimer
{
public:
  explicit Aimer(const std::string & config_path);

  // 无目标/弹道无解时返回 control=false，下位机切手动。
  // debug 非空时填充 AimDebug（不改变控制行为）；now 可注入以便测试/离线回放。
  io::Command aim(
    const std::list<Target> & targets, const io::GimbalState & state,
    const Transform & transform, AimDebug * debug = nullptr,
    std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now()) const;

  bool auto_fire() const { return auto_fire_; }
  bool temp_lost_lead() const { return temp_lost_lead_; }
  double max_lead_m() const { return max_lead_m_; }

  // 运行期 pitch 偏置（deg，下正；负值=上抬）。用于现场弹着标定，不重启即可生效；
  // 当前预览通过 --pitch-trim-file 实时写入。范围限幅 ±5°；0=回到配置 pitch_offset。
  void set_pitch_offset_deg(double deg);
  double pitch_offset_deg() const;
  // 运行期 yaw 偏置（deg，左正右负；负值=向右修）。世界系/云台 yaw 左正。
  void set_yaw_offset_deg(double deg);
  double yaw_offset_deg() const;

private:
  double yaw_offset_ = 0.0;   // rad
  double pitch_offset_ = 0.0; // rad
  double aim_delay_ = 0.02;   // s
  bool temp_lost_lead_ = false; // temp_lost 时是否仍做弹道提前量（默认否，防止陈旧速度外推）
  double max_lead_m_ = 0.8;     // 预测点相对当前瞄准点的最大提前量；<=0 不限制

  bool auto_fire_ = true;
  double first_tolerance_ = 0.0;   // rad
  double second_tolerance_ = 0.0;  // rad
  double judge_distance_ = 2.0;    // m

  // 线性空气阻力系数，单位 1/s；0=真空。
  // air_resistance_k_ref_ 是参考环境（默认 20 degC, 101.325 kPa）下标定的值；
  // air_resistance_k_ 是按当前温度/气压密度修正后的实际使用值。
  double air_resistance_k_ref_ = 0.0;
  double air_resistance_k_ = 0.0;

  // 弹速标定覆盖：>0 时忽略下位机 0x0002 的 bullet_speed（当前下位机固定发 30），
  // 用于实弹弹道标定/临时验证；0=使用下位机上报值。有效范围 10~40 m/s。
  double bullet_speed_override_ = 0.0;

  bool relative_angles_ = false;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__AIMER_HPP
