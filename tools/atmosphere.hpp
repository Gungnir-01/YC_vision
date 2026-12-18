// tools/atmosphere.hpp — 赛场空气密度与线性阻力系数修正
#ifndef TOOLS__ATMOSPHERE_HPP
#define TOOLS__ATMOSPHERE_HPP

namespace tools
{
// 标准参考环境：20 degC, 101.325 kPa（干空气）
constexpr double STANDARD_TEMPERATURE_C = 20.0;
constexpr double STANDARD_PRESSURE_KPA = 101.325;

// 干空气气体常数 J/(kg*K)
constexpr double DRY_AIR_GAS_CONSTANT = 287.058;

// 干空气密度：
//   rho = p / (R * T)
// p 单位 Pa，T 单位 K。返回 kg/m^3；参数非法时返回 NaN。
double air_density(double temperature_c, double pressure_kpa);

// 温度/气压变化时，线性阻力系数按密度比例修正：
//   k(T,p) = k_ref * rho(T,p) / rho(T_ref,p_ref)
// k_ref 必须是在参考环境（默认 20 degC, 101.325 kPa）下标定的值。
double correct_air_resistance_k(
  double k_ref, double temperature_c, double pressure_kpa,
  double reference_temperature_c = STANDARD_TEMPERATURE_C,
  double reference_pressure_kpa = STANDARD_PRESSURE_KPA);
}  // namespace tools

#endif  // TOOLS__ATMOSPHERE_HPP
