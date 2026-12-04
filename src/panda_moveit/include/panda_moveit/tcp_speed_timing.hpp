#pragma once
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <cstddef>
#include <string>

namespace panda_moveit
{
struct TcpSpeedOptions
{
  double target_speed_m_s = 0.010;
  double path_acceleration_m_s2 = 0.010;
  double velocity_scaling = 0.1;
  double acceleration_scaling = 0.1;
  double resample_step_m = 0.001;
  double stop_corner_angle_rad = 0.3490658503988659;  // 20 degrees
  double speed_relative_tolerance = 0.05;
  double path_tolerance_m = 0.0005;
  double orientation_tolerance_rad = 0.02;
};

struct TcpSpeedReport
{
  double duration_s = 0.0;
  double requested_speed_m_s = 0.0;
  double peak_speed_m_s = 0.0;
  double cruise_duration_s = 0.0;
  double max_cruise_relative_error = 0.0;
  double used_path_acceleration_m_s2 = 0.0;
  std::size_t interior_stops = 0;
  std::size_t samples_checked = 0;
};

// Experimental FR3 fixed-orientation, rest-to-rest retimer.
// Accepts linear/arc/raster geometry, with stops at detected sharp corners.
// Validates the assumed quintic interpolation at sampled instants. Existing
// planning-scene collision/path validation must still run before execution.
// Throws on infeasibility; no silent TOTG fallback or target-speed reduction.
TcpSpeedReport timeParameterizeTcpSpeed(
  robot_trajectory::RobotTrajectory& trajectory,
  const std::string& tcp_link,
  const TcpSpeedOptions& options);
}  // namespace panda_moveit
