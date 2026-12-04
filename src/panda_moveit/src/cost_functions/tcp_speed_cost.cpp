#include "panda_moveit/tcp_speed_cost.hpp"
#include <cmath>
#include <stdexcept>
namespace panda_moveit {
SpeedCost tcpSpeedCost(const std::vector<double>& v,
  const std::vector<double>& dt, const std::vector<bool>& mask,
  double target, double band) {
  if (v.size()!=dt.size() || v.size()!=mask.size() || v.empty() ||
      !std::isfinite(target) || target<=0 || !std::isfinite(band) || band<0)
    throw std::invalid_argument("Invalid TCP speed cost inputs");
  double t=0, e2=0, sum=0, good=0;
  for (size_t i=0;i<v.size();++i) {
    if (!std::isfinite(v[i]) || v[i]<0 || !std::isfinite(dt[i]) || dt[i]<=0)
      throw std::invalid_argument("Invalid speed sample or duration");
    if (!mask[i]) continue;
    const double e=(v[i]-target)/target;
    t+=dt[i]; e2+=dt[i]*e*e; sum+=dt[i]*v[i];
    if (std::abs(e)<=band) good+=dt[i];
  }
  if (!(t>0) || !std::isfinite(t+e2+sum)) throw std::runtime_error("No valid process samples");
  return {e2/t, target*std::sqrt(e2/t), sum/t, good/t, t};
}
}
