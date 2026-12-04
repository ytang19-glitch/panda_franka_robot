#pragma once
#include <vector>
namespace panda_moveit {
struct SpeedCost {
  double normalized_mse;
  double rmse_m_s;
  double mean_m_s;
  double in_band_fraction;
  double duration_s;
};
// Samples represent the midpoint of each integration interval. Mask selects
// a pre-defined geometric process region, not samples chosen by their speed.
SpeedCost tcpSpeedCost(const std::vector<double>& speeds,
  const std::vector<double>& dt, const std::vector<bool>& mask,
  double target_m_s, double relative_band = 0.05);
}
