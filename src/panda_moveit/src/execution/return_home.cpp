#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using JointArray = std::array<double, 7>;

// Only measured feedback is accepted; no direct controller commands are sent.
struct Sample {
  JointArray q{}, dq{};
  Clock::time_point received{};
  int64_t stamp_ns = 0;
  bool valid = false;
};

template<class T>
T parameter(const rclcpp::Node::SharedPtr & node, const std::string & name, const T & fallback)
{
  return node->has_parameter(name) ? node->get_parameter(name).get_value<T>() :
         node->declare_parameter<T>(name, fallback);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = rclcpp::Node::make_shared("return_home", options);
  rclcpp::executors::MultiThreadedExecutor executor;
  std::thread spinner;
  std::mutex mutex;
  Sample latest;
  int result = 0;
  try {
    const std::vector<std::string> names = {
      "fr3_joint1", "fr3_joint2", "fr3_joint3", "fr3_joint4",
      "fr3_joint5", "fr3_joint6", "fr3_joint7"};
    const auto configured_names = parameter(node, "joint_names", names);
    const auto home = parameter(node, "home_positions", std::vector<double>{});
    const auto group = parameter(node, "planning_group", std::string("fr3_arm"));
    const auto execute = parameter(node, "execute", false);
    const auto sim_time = parameter(node, "use_sim_time", false);
    const auto velocity = parameter(node, "velocity_scaling", 0.1);
    const auto acceleration = parameter(node, "acceleration_scaling", 0.1);
    const auto tolerance = parameter(node, "goal_tolerance", 0.005);
    const auto stopped = parameter(node, "stopped_velocity_tolerance", 0.01);
    const char * domain = std::getenv("ROS_DOMAIN_ID");
    if (!sim_time || !domain || std::string(domain) != "10" || group != "fr3_arm") {
      throw std::runtime_error("Return Home is restricted to FR3 simulation, domain 10, use_sim_time=true");
    }
    if (configured_names != names || home.size() != names.size() ||
        !std::all_of(home.begin(), home.end(), [](double x) {return std::isfinite(x);}) ||
        !std::isfinite(velocity) || velocity <= 0.0 || velocity > 0.1 ||
        !std::isfinite(acceleration) || acceleration <= 0.0 || acceleration > 0.1 ||
        !std::isfinite(tolerance) || tolerance <= 0.0 || tolerance > 0.005 ||
        !std::isfinite(stopped) || stopped <= 0.0 || stopped > 0.01) {
      throw std::runtime_error("Invalid home configuration or diagnostic limits");
    }
    auto sub = node->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      [&, names](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
        Sample s;
        s.stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
        if (s.stamp_ns <= 0) {return;}
        for (size_t i = 0; i < names.size(); ++i) {
          auto it = std::find(msg->name.begin(), msg->name.end(), names[i]);
          if (it == msg->name.end()) {return;}
          const auto j = static_cast<size_t>(it - msg->name.begin());
          if (j >= msg->position.size() || j >= msg->velocity.size()) {return;}
          s.q[i] = msg->position[j];
          s.dq[i] = msg->velocity[j];
          if (!std::isfinite(s.q[i]) || !std::isfinite(s.dq[i])) {return;}
        }
        s.received = Clock::now();
        s.valid = true;
        std::lock_guard<std::mutex> lock(mutex);
        latest = s;
      });
    executor.add_node(node);
    spinner = std::thread([&]() {executor.spin();});

    auto read = [&]() {
      std::lock_guard<std::mutex> lock(mutex);
      return latest;
    };
    auto fresh = [&](const Sample & s) {
      if (!s.valid || Clock::now() - s.received > 500ms) {return false;}
      const auto age = node->now().nanoseconds() - s.stamp_ns;
      return age >= -10000000LL && age <= 500000000LL;
    };
    auto max_speed = [](const Sample & s) {
      double value = 0.0;
      for (double v : s.dq) {value = std::max(value, std::abs(v));}
      return value;
    };
    auto home_error = [&](const Sample & s) {
      double value = 0.0;
      for (size_t i = 0; i < home.size(); ++i) {
        value = std::max(value, std::abs(s.q[i] - home[i]));
      }
      return value;
    };
    // Require five distinct fresh feedback stamps spread over at least 0.2 s.
    auto wait_stable = [&](bool require_home, int64_t after_stamp) {
      const auto deadline = Clock::now() + 8s;
      int count = 0;
      int64_t last = after_stamp, first = 0;
      while (rclcpp::ok() && Clock::now() < deadline) {
        const auto s = read();
        if (fresh(s) && s.stamp_ns > last) {
          last = s.stamp_ns;
          if (max_speed(s) <= stopped && (!require_home || home_error(s) <= tolerance)) {
            if (count == 0) {first = s.stamp_ns;}
            ++count;
            if (count >= 5 && s.stamp_ns - first >= 200000000LL) {return s;}
          } else {count = 0;}
        } else if (!fresh(s)) {count = 0;}
        std::this_thread::sleep_for(40ms);
      }
      const auto s = read();
      if (s.valid) {
        RCLCPP_ERROR(node->get_logger(), "Last feedback: max_home_error=%.8f rad max_speed=%.8f rad/s",
                     home_error(s), max_speed(s));
      }
      throw std::runtime_error(require_home ? "Home feedback verification failed" : "No fresh stable joint feedback");
    };

    moveit::planning_interface::MoveGroupInterface move_group(node, group);
    if (!move_group.startStateMonitor(5.0)) {
      throw std::runtime_error("MoveIt state monitor unavailable");
    }
    const auto initial = wait_stable(false, 0);
    auto model = move_group.getRobotModel();
    const auto * jmg = model->getJointModelGroup(group);
    if (!jmg || jmg->getVariableCount() != names.size()) {
      throw std::runtime_error("Unexpected FR3 planning group");
    }
    std::map<std::string, double> target;
    for (size_t i = 0; i < names.size(); ++i) {
      const auto & vars = jmg->getVariableNames();
      if (std::find(vars.begin(), vars.end(), names[i]) == vars.end()) {
        throw std::runtime_error("Unexpected joint in planning group");
      }
      target[names[i]] = home[i];
    }
    move_group.setMaxVelocityScalingFactor(velocity);
    move_group.setMaxAccelerationScalingFactor(acceleration);
    move_group.setGoalJointTolerance(std::min(0.001, tolerance / 2.0));
    move_group.setPlanningTime(5.0);
    move_group.setNumPlanningAttempts(5);
    move_group.setStartStateToCurrentState();
    if (!move_group.setJointValueTarget(target)) {
      throw std::runtime_error("Home target is outside the model joint bounds");
    }
    if (home_error(initial) <= tolerance) {
      RCLCPP_INFO(node->get_logger(), "HOME ALREADY REACHED: max error %.8f rad; no motion sent", home_error(initial));
    } else {
      moveit::planning_interface::MoveGroupInterface::Plan plan;
      if (move_group.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
        throw std::runtime_error("Collision-aware MoveIt home planning failed");
      }
      const auto & jt = plan.trajectory.joint_trajectory;
      if (jt.points.empty() || jt.joint_names.size() != names.size()) {
        throw std::runtime_error("Invalid planned home trajectory");
      }
      // Check the planned terminal state against the configured home target.
      const auto & end = jt.points.back().positions;
      const auto & start = jt.points.front().positions;
      if (start.size() != names.size() || end.size() != names.size()) {
        throw std::runtime_error("Invalid home trajectory dimensions");
      }
      const auto before = wait_stable(false, initial.stamp_ns);
      for (size_t j = 0; j < jt.joint_names.size(); ++j) {
        const auto it = std::find(names.begin(), names.end(), jt.joint_names[j]);
        if (it == names.end()) {throw std::runtime_error("Unexpected trajectory joint");}
        const auto i = static_cast<size_t>(it - names.begin());
        if (!std::isfinite(start[j]) || !std::isfinite(end[j]) ||
            std::abs(end[j] - home[i]) > tolerance || std::abs(start[j] - before.q[i]) > 0.005) {
          throw std::runtime_error("Home plan endpoint or current start check failed; replan");
        }
      }
      RCLCPP_INFO(node->get_logger(), "HOME PLAN READY: %zu points; execute=%s", jt.points.size(), execute ? "true" : "false");
      if (execute) {
        if (move_group.execute(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
          move_group.stop();
          throw std::runtime_error("MoveIt home execution failed");
        }
        const auto cutoff = node->now().nanoseconds();
        const auto settled = wait_stable(true, cutoff);
        for (size_t i = 0; i < names.size(); ++i) {
          RCLCPP_INFO(node->get_logger(), "HOME CHECK %s: target=%.8f actual=%.8f error=%.8f",
                      names[i].c_str(), home[i], settled.q[i], std::abs(home[i]-settled.q[i]));
        }
        RCLCPP_INFO(node->get_logger(), "HOME REACHED: max error %.8f rad, max speed %.8f rad/s",
                    home_error(settled), max_speed(settled));
      } else {
        RCLCPP_INFO(node->get_logger(), "Planning-only preview; no robot motion executed");
      }
    }
    // Keep subscription alive through execution; stop the callback thread before its captures die.
    executor.cancel();
    if (spinner.joinable()) {spinner.join();}
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "Return Home failed: %s", e.what());
    result = 1;
  }
  executor.cancel();
  if (spinner.joinable()) {spinner.join();}
  rclcpp::shutdown();
  return result;
}