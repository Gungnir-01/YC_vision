#include "tools/atmosphere.hpp"

#include <cmath>
#include <limits>

namespace tools
{
double air_density(double temperature_c, double pressure_kpa)
{
  if (!std::isfinite(temperature_c) || !std::isfinite(pressure_kpa)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  // 摄氏温度下限；压力必须为正。
  if (temperature_c <= -273.15 || pressure_kpa <= 0.0) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double temperature_k = temperature_c + 273.15;
  const double pressure_pa = pressure_kpa * 1000.0;
  return pressure_pa / (DRY_AIR_GAS_CONSTANT * temperature_k);
}

double correct_air_resistance_k(
  double k_ref, double temperature_c, double pressure_kpa,
  double reference_temperature_c, double reference_pressure_kpa)
{
  if (!std::isfinite(k_ref) || k_ref <= 0.0) return 0.0;

  const double rho = air_density(temperature_c, pressure_kpa);
  const double rho_ref = air_density(reference_temperature_c, reference_pressure_kpa);
  if (!std::isfinite(rho) || !std::isfinite(rho_ref) || rho <= 0.0 || rho_ref <= 0.0) {
    // 环境数据非法时退回参考值，由调用方负责告警。
    return k_ref;
  }
  return k_ref * rho / rho_ref;
}
}  // namespace tools
