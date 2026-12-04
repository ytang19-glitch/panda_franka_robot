#pragma once

// Standalone timing math; no ROS dependency. This is a sampled experimental
// retimer, not a continuous feasibility or collision proof.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

namespace panda_moveit::tcp_speed_detail
{
using Vector = std::vector<double>;
using Position = std::array<double, 3>;

struct Knot
{
  Vector q;
  Position p;
  bool stop = false;
};

struct Profile
{
  std::vector<Knot> knots;
  Vector time;
  Vector path_speed;
  std::vector<Vector> velocity;
  std::vector<Vector> acceleration;
};

struct Sample { Vector q, velocity, acceleration; };
struct Bounds { double qmin, qmax, vmin, vmax, amin, amax; };
struct Kinematics { Position position; double speed; };
struct Report
{
  double peak_speed = 0.0;
  double max_cruise_relative_error = 0.0;
  double cruise_duration = 0.0;
  std::size_t samples = 0;
};

inline double distance(const Position& a, const Position& b)
{
  double d = 0.0;
  for (std::size_t j = 0; j < 3; ++j) d += (a[j] - b[j]) * (a[j] - b[j]);
  return std::sqrt(d);
}

inline double segmentDistance(const Position& p, const Position& a, const Position& b)
{
  double dot = 0.0, length2 = 0.0;
  for (std::size_t j = 0; j < 3; ++j) {
    dot += (p[j] - a[j]) * (b[j] - a[j]);
    length2 += (b[j] - a[j]) * (b[j] - a[j]);
  }
  const double u = length2 > 0.0 ? std::clamp(dot / length2, 0.0, 1.0) : 0.0;
  Position projection{};
  for (std::size_t j = 0; j < 3; ++j) projection[j] = a[j] + u * (b[j] - a[j]);
  return distance(p, projection);
}

inline Profile buildProfile(std::vector<Knot> knots, double target, double path_accel)
{
  if (knots.size() < 3 || !std::isfinite(target) || target <= 0.0 ||
      !std::isfinite(path_accel) || path_accel <= 0.0)
    throw std::invalid_argument("TCP profile requires >=3 knots and positive speed/acceleration");
  const std::size_t n = knots.size(), joints = knots.front().q.size();
  if (joints == 0) throw std::invalid_argument("Empty joint vector");
  Vector arc(n, 0.0);
  for (std::size_t i = 0; i < n; ++i) {
    if (knots[i].q.size() != joints) throw std::invalid_argument("Joint dimension mismatch");
    for (const double x : knots[i].q)
      if (!std::isfinite(x)) throw std::invalid_argument("Nonfinite joint position");
    for (const double x : knots[i].p)
      if (!std::isfinite(x)) throw std::invalid_argument("Nonfinite TCP position");
    if (i != 0) {
      const double ds = distance(knots[i - 1].p, knots[i].p);
      if (!std::isfinite(ds) || ds <= 1e-10)
        throw std::invalid_argument("Zero translational segment requires separate handling");
      arc[i] = arc[i - 1] + ds;
    }
  }
  knots.front().stop = knots.back().stop = true;
  Profile out{std::move(knots), Vector(n, 0.0), Vector(n, 0.0),
              std::vector<Vector>(n, Vector(joints, 0.0)),
              std::vector<Vector>(n, Vector(joints, 0.0))};

  // Independent rest-to-rest passes, with bounded tangential acceleration.
  std::size_t begin = 0;
  while (begin + 1 < n) {
    std::size_t end = begin + 1;
    while (!out.knots[end].stop) ++end;
    if (end <= begin + 1)
      throw std::runtime_error("A stop-to-stop span needs an interior knot; densify first");
    for (std::size_t i = begin; i <= end; ++i) {
      out.path_speed[i] = std::min({target,
        std::sqrt(2.0 * path_accel * (arc[i] - arc[begin])),
        std::sqrt(2.0 * path_accel * (arc[end] - arc[i]))});
    }
    begin = end;
  }
  for (std::size_t i = 1; i < n; ++i) {
    const double sum = out.path_speed[i - 1] + out.path_speed[i];
    const double dt = 2.0 * (arc[i] - arc[i - 1]) / sum;
    if (!std::isfinite(dt) || dt <= 1e-8 || dt > 60.0)
      throw std::runtime_error("Invalid TCP timing interval");
    out.time[i] = out.time[i - 1] + dt;
  }
  for (std::size_t i = 1; i + 1 < n; ++i) {
    if (out.knots[i].stop) continue;  // zero velocity AND acceleration at a corner
    const double left = arc[i] - arc[i - 1], right = arc[i + 1] - arc[i];
    const double u = out.path_speed[i];
    const double alpha_left = (u * u - out.path_speed[i - 1] * out.path_speed[i - 1]) / (2.0 * left);
    const double alpha_right = (out.path_speed[i + 1] * out.path_speed[i + 1] - u * u) / (2.0 * right);
    // A knot on the cruise plateau has zero tangential acceleration. This also
    // prevents a ramp-side acceleration estimate from distorting the next pass.
    const double alpha = u >= target * (1.0 - 1e-10) ? 0.0 :
      (right * alpha_left + left * alpha_right) / (left + right);
    for (std::size_t j = 0; j < joints; ++j) {
      const double slope_left = (out.knots[i].q[j] - out.knots[i - 1].q[j]) / left;
      const double slope_right = (out.knots[i + 1].q[j] - out.knots[i].q[j]) / right;
      const double first = (right * slope_left + left * slope_right) / (left + right);
      const double second = 2.0 * (slope_right - slope_left) / (left + right);
      out.velocity[i][j] = first * u;
      out.acceleration[i][j] = second * u * u + first * alpha;
    }
  }
  return out;
}

// Exactly the normalized quintic implied by full q/qd/qdd JTC spline inputs.
inline Sample sampleSegment(const Profile& p, std::size_t end, double u)
{
  if (end == 0 || end >= p.knots.size() || u < 0.0 || u > 1.0)
    throw std::invalid_argument("Invalid sample request");
  const std::size_t n = p.knots.front().q.size();
  const double dt = p.time[end] - p.time[end - 1];
  Sample out{Vector(n), Vector(n), Vector(n)};
  for (std::size_t j = 0; j < n; ++j) {
    const double c0 = p.knots[end - 1].q[j];
    const double c1 = dt * p.velocity[end - 1][j];
    const double c2 = 0.5 * dt * dt * p.acceleration[end - 1][j];
    const double D = p.knots[end].q[j] - c0 - c1 - c2;
    const double V = dt * p.velocity[end][j] - c1 - 2.0 * c2;
    const double A = dt * dt * p.acceleration[end][j] - 2.0 * c2;
    const double c3 = 10.0 * D - 4.0 * V + 0.5 * A;
    const double c4 = -15.0 * D + 7.0 * V - A;
    const double c5 = 6.0 * D - 3.0 * V + 0.5 * A;
    out.q[j] = c0 + u * (c1 + u * (c2 + u * (c3 + u * (c4 + u * c5))));
    out.velocity[j] = (c1 + u * (2.0 * c2 + u * (3.0 * c3 + u * (4.0 * c4 + u * 5.0 * c5)))) / dt;
    out.acceleration[j] = (2.0 * c2 + u * (6.0 * c3 + u * (12.0 * c4 + u * 20.0 * c5))) / (dt * dt);
  }
  return out;
}

inline Report validateProfile(
  const Profile& p, const std::vector<Bounds>& bounds,
  const std::function<Kinematics(const Vector&, const Vector&)>& evaluate,
  double target, double speed_tolerance = 0.05, double path_tolerance = 0.0005)
{
  if (bounds.size() != p.knots.front().q.size() || !evaluate ||
      !std::isfinite(target) || target <= 0.0 ||
      !std::isfinite(speed_tolerance) || speed_tolerance <= 0.0 || speed_tolerance >= 1.0 ||
      !std::isfinite(path_tolerance) || path_tolerance <= 0.0)
    throw std::invalid_argument("Invalid profile validation settings");
  Report report;
  for (std::size_t i = 1; i < p.knots.size(); ++i) {
    const double dt = p.time[i] - p.time[i - 1];
    // Also use a minimum of 20 samples per interval for short segments.
    const auto steps = std::max<std::size_t>(20, static_cast<std::size_t>(std::ceil(dt / 0.005)));
    const bool cruise = std::abs(p.path_speed[i - 1] / target - 1.0) < 1e-8 &&
                        std::abs(p.path_speed[i] / target - 1.0) < 1e-8;
    if (cruise) report.cruise_duration += dt;
    double previous_progress = -1.0;
    const double segment_length = distance(p.knots[i - 1].p, p.knots[i].p);
    for (std::size_t k = 0; k <= steps; ++k) {
      const Sample x = sampleSegment(p, i, static_cast<double>(k) / steps);
      for (std::size_t j = 0; j < bounds.size(); ++j) {
        const auto& b = bounds[j];
        if (!std::isfinite(x.q[j]) || !std::isfinite(x.velocity[j]) || !std::isfinite(x.acceleration[j]) ||
            x.q[j] < b.qmin - 1e-9 || x.q[j] > b.qmax + 1e-9 ||
            x.velocity[j] < b.vmin - 1e-9 || x.velocity[j] > b.vmax + 1e-9 ||
            x.acceleration[j] < b.amin - 1e-9 || x.acceleration[j] > b.amax + 1e-9)
          throw std::runtime_error("TCP profile joint bound violation at interval " + std::to_string(i) +
                                   ", joint index " + std::to_string(j));
      }
      const auto kin = evaluate(x.q, x.velocity);
      for (const double value : kin.position)
        if (!std::isfinite(value)) throw std::runtime_error("Nonfinite FK result");
      if (!std::isfinite(kin.speed) || kin.speed < 0.0)
        throw std::runtime_error("Invalid TCP speed");
      if (segmentDistance(kin.position, p.knots[i - 1].p, p.knots[i].p) > path_tolerance)
        throw std::runtime_error("TCP profile exceeds sampled path tolerance");
      double progress = 0.0;
      for (std::size_t j = 0; j < 3; ++j)
        progress += (kin.position[j] - p.knots[i - 1].p[j]) *
                    (p.knots[i].p[j] - p.knots[i - 1].p[j]) / segment_length;
      if (progress + 1e-7 < previous_progress)
        throw std::runtime_error("TCP profile reverses within a geometric segment");
      previous_progress = std::max(previous_progress, progress);
      if (kin.speed > target * (1.0 + speed_tolerance) + 1e-9)
        throw std::runtime_error("TCP profile exceeds target speed tolerance");
      if (cruise) {
        const double error = std::abs(kin.speed / target - 1.0);
        report.max_cruise_relative_error = std::max(report.max_cruise_relative_error, error);
        if (error > speed_tolerance)
          throw std::runtime_error("TCP profile cruise speed outside tolerance; refine geometry or reduce target");
      }
      report.peak_speed = std::max(report.peak_speed, kin.speed);
      ++report.samples;
    }
  }
  return report;
}
}  // namespace panda_moveit::tcp_speed_detail
