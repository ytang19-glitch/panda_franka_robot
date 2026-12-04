#pragma once
#include <vector>
namespace panda_moveit {
struct TimingPoint {
  double t;
  std::vector<double> q, dq, ddq;
};
// Evaluate the same quintic boundary conditions used in the existing validator.
TimingPoint sampleTiming(const TimingPoint& a,const TimingPoint& b,double u);
// Apply a candidate time warp. Joint knots unchanged. Derivatives transformed
// using a local estimate of dt_new/dt_old and its derivative at each knot.
// Uniform dilation preserves the entire original quintic joint path exactly
// in exact arithmetic; nonuniform warps need full geometric revalidation.
std::vector<TimingPoint> warpTiming(const std::vector<TimingPoint>& base,
  const std::vector<double>& ratios);
}
