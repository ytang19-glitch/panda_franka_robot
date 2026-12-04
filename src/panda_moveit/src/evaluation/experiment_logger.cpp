#include "panda_moveit/motion_metrics.hpp"
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <utility>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace ev = panda_moveit::evaluation;
namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
template<class T>
T parameter(const rclcpp::Node::SharedPtr& node, const std::string& name, const T& fallback) {
  return node->has_parameter(name) ? node->get_parameter(name).get_value<T>() :
         node->declare_parameter<T>(name, fallback);
}

class Logger {
public:
  Logger(rclcpp::Node::SharedPtr node, moveit::core::RobotModelPtr model)
  : node_(std::move(node)), model_(std::move(model)), state_(model_) {
    const auto group = parameter(node_, "planning_group", std::string("fr3_arm"));
    base_name_ = parameter(node_, "base_link", std::string("fr3_link0"));
    const auto tcp_name = parameter(node_, "tcp_link", std::string("fr3_hand_tcp"));
    const auto joint_topic = parameter(node_, "joint_states_topic", std::string("/joint_states"));
    const auto path_topic = parameter(node_, "reference_topic", std::string("/fr3_reference/cartesian_path"));
    length_ = parameter(node_, "characteristic_length", 0.30);
    rate_ = parameter(node_, "sample_rate_hz", 100.0);
    max_gap_ = parameter(node_, "max_difference_gap_s", 0.10);
    max_age_ = parameter(node_, "max_state_age_s", 0.50);
    const auto output = parameter(node_, "output_csv", std::string("/tmp/fr3_measured.csv"));
    for (double v : {length_, rate_, max_gap_, max_age_}) {
      if (!std::isfinite(v) || v <= 0.0) throw std::runtime_error("Invalid evaluation scale/rate");
    }
    if (rate_ > 1000.0 || max_gap_ > 1.0 || max_age_ > 5.0)
      throw std::runtime_error("Unreasonable evaluation rate or time tolerance");
    group_ = model_->getJointModelGroup(group);
    base_ = model_->getLinkModel(base_name_);
    tcp_ = model_->getLinkModel(tcp_name);
    if (!group_ || !base_ || !tcp_ || !group_->isChain() || group_->getVariableCount() != 7)
      throw std::runtime_error("Missing FR3 group, chain or TCP/base link");
    names_ = group_->getVariableNames();
    for (std::size_t i = 0; i < names_.size(); ++i) {
      if (names_[i] != "fr3_joint" + std::to_string(i + 1))
        throw std::runtime_error("Unexpected FR3 model joint order");
    }
    lower_.resize(7); upper_.resize(7);
    for (Eigen::Index i = 0; i < 7; ++i) {
      const auto& bounds = model_->getVariableBounds(names_[static_cast<std::size_t>(i)]);
      if (!bounds.position_bounded_) throw std::runtime_error("Expected bounded FR3 joints");
      lower_[i] = bounds.min_position_;
      upper_[i] = bounds.max_position_;
    }
    state_.setToDefaultValues();
    // Do not silently overwrite a previous experiment.
    if (output.empty() || std::filesystem::exists(output))
      throw std::runtime_error("Output exists or is empty; choose a fresh output_csv");
    const auto parent = std::filesystem::path(output).parent_path();
    if (!parent.empty()) std::filesystem::create_directories(parent);
    csv_.open(output);
    if (!csv_) throw std::runtime_error("Cannot open CSV: " + output);
    csv_.imbue(std::locale::classic());
    csv_ << std::setprecision(16);
    csv_ << "stamp_ns,time_s,tcp_x_m,tcp_y_m,tcp_z_m,tcp_qx,tcp_qy,tcp_qz,tcp_qw,"
         << "tcp_speed_m_s,tcp_angular_speed_rad_s,min_sigma,max_sigma,condition_number,"
         << "manipulability,min_joint_margin_rad,path_distance_m,nominal_orientation_error_rad,"
         << "velocity_source";
    for (const auto& n : names_) csv_ << "," << n << "_rad";
    for (const auto& n : names_) csv_ << "," << n << "_rad_s";
    for (const auto& n : names_) csv_ << "," << n << "_rad_s2";
    csv_ << '\n'; csv_.flush();
    if (!csv_) throw std::runtime_error("Cannot write CSV header");
    path_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
      path_topic, rclcpp::QoS(1).reliable().transient_local(),
      [this](nav_msgs::msg::Path::ConstSharedPtr msg) { onPath(*msg); });
    joint_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      joint_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) { onJoints(*msg); });
    RCLCPP_INFO(node_->get_logger(), "READ-ONLY logger ready: %s; group=%s TCP=%s base=%s; no phase labels",
                output.c_str(), group.c_str(), tcp_name.c_str(), base_name_.c_str());
  }
  bool failed() const { return failed_; }
  ~Logger() {
    RCLCPP_INFO(node_->get_logger(), "Logger closed: %zu samples, %zu rejected samples, %zu decimated samples, %zu missing-velocity rows",
                rows_, rejected_, decimated_, missing_velocity_);
  }
private:
  void onPath(const nav_msgs::msg::Path& msg) {
    if (msg.header.frame_id != base_name_ || msg.poses.empty()) {
      RCLCPP_WARN_ONCE(node_->get_logger(), "Path must be nonempty and in configured base frame; path metrics unavailable until valid path arrives");
      return;
    }
    std::vector<Eigen::Vector3d> points;
    std::vector<Eigen::Quaterniond> rotations;
    points.reserve(msg.poses.size()); rotations.reserve(msg.poses.size());
    for (const auto& stamped : msg.poses) {
      if (!stamped.header.frame_id.empty() && stamped.header.frame_id != base_name_) return;
      const auto& p = stamped.pose.position;
      const auto& o = stamped.pose.orientation;
      Eigen::Vector3d point(p.x, p.y, p.z);
      Eigen::Quaterniond rotation(o.w, o.x, o.y, o.z);
      if (!point.allFinite() || !rotation.coeffs().allFinite() || rotation.norm() < 1e-12) return;
      points.push_back(point); rotations.push_back(rotation.normalized());
    }
    // A trial uses one immutable geometric reference. The generator republishes it.
    if (!path_.empty()) {
      bool same = points.size() == path_.size();
      for (std::size_t i = 0; same && i < points.size(); ++i) {
        same = (points[i] - path_[i]).norm() < 1e-9 &&
               ev::rotationError(rotations[i], rotations_[i]) < 1e-6;
      }
      if (!same && reference_valid_) {
        reference_valid_ = false;
        RCLCPP_ERROR(node_->get_logger(), "Reference changed during trial; path metrics disabled. Restart logger for new reference.");
      }
      return;
    }
    path_ = std::move(points); rotations_ = std::move(rotations);
    constant_orientation_ = std::all_of(rotations_.begin(), rotations_.end(),
      [this](const auto& r) { return ev::rotationError(r, rotations_.front()) < 1e-6; });
    reference_valid_ = true;
    RCLCPP_INFO(node_->get_logger(), "Frozen reference: %zu poses; nominal orientation metric=%s",
      path_.size(), constant_orientation_ ? "constant" : "disabled for varying orientation");
  }

  void onJoints(const sensor_msgs::msg::JointState& msg) {
    if (failed_) return;
    const int64_t stamp = rclcpp::Time(msg.header.stamp, RCL_ROS_TIME).nanoseconds();
    const int64_t now = node_->now().nanoseconds();
    if (stamp <= 0 || now <= 0 || (now - stamp) * 1e-9 > max_age_ || (stamp - now) * 1e-9 > 0.05) {
      ++rejected_; return;
    }
    if (last_stamp_ && stamp < last_stamp_) {
      ++rejected_;
      RCLCPP_WARN_ONCE(node_->get_logger(), "Joint timestamps moved backward; old samples rejected. Restart logger after simulation clock reset.");
      return;
    }
    const double dt = last_stamp_ ? (stamp - last_stamp_) * 1e-9 : kNaN;
    if (last_stamp_ && (dt <= 0.0 || dt + 1e-9 < 1.0 / rate_)) { ++decimated_; return; }
    Eigen::VectorXd q(7), dq = Eigen::VectorXd::Constant(7, kNaN);
    bool has_velocity = true;
    for (std::size_t i = 0; i < names_.size(); ++i) {
      const auto it = std::find(msg.name.begin(), msg.name.end(), names_[i]);
      if (it == msg.name.end() || std::count(msg.name.begin(), msg.name.end(), names_[i]) != 1) {
        ++rejected_; return;
      }
      const auto j = static_cast<std::size_t>(it - msg.name.begin());
      if (j >= msg.position.size() || !std::isfinite(msg.position[j])) { ++rejected_; return; }
      q[static_cast<Eigen::Index>(i)] = msg.position[j];
      if (j < msg.velocity.size() && std::isfinite(msg.velocity[j]))
        dq[static_cast<Eigen::Index>(i)] = msg.velocity[j];
      else has_velocity = false;
    }
    const char* velocity_source = "reported";
    if (!has_velocity) {
      if (last_stamp_ && dt <= max_gap_) {
        dq = ev::finiteDifference(q, last_q_, dt);
        velocity_source = "finite_difference";
      } else {
        dq.setConstant(kNaN); velocity_source = "missing";
      }
    }
    Eigen::VectorXd ddq = Eigen::VectorXd::Constant(7, kNaN);
    // Avoid differencing across long gaps or changing velocity-estimation methods.
    if (last_stamp_ && dt <= max_gap_ && dq.allFinite() && last_dq_.allFinite() &&
        last_velocity_source_ == velocity_source) {
      ddq = ev::finiteDifference(dq, last_dq_, dt);
    }
    try {
      state_.setVariablePositions(names_, std::vector<double>(q.data(), q.data() + q.size()));
      state_.update();
      const Eigen::Isometry3d pose = state_.getGlobalLinkTransform(base_).inverse() *
                                      state_.getGlobalLinkTransform(tcp_);
      const Eigen::Quaterniond orientation(pose.linear());
      Eigen::MatrixXd j;
      if (!state_.getJacobian(group_, tcp_, Eigen::Vector3d::Zero(), j))
        throw std::runtime_error("TCP Jacobian failed");
      const auto metrics = ev::scaledJacobianMetrics(j, length_);
      double speed = kNaN, angular_speed = kNaN;
      if (dq.allFinite()) {
        const auto twist = ev::tcpMotion(j, dq);
        // Norms do not depend on the orientation of the Jacobian expression frame.
        speed = twist.linear.norm(); angular_speed = twist.angular.norm();
      } else ++missing_velocity_;
      const double margin = ev::minimumJointMargin(q, lower_, upper_);
      const double distance = reference_valid_ ? ev::pathDistance(pose.translation(), path_) : kNaN;
      const double angle = reference_valid_ && constant_orientation_ ?
        ev::rotationError(orientation, rotations_.front()) : kNaN;
      if (!first_stamp_) first_stamp_ = stamp;
      csv_ << stamp << ',' << (stamp - first_stamp_) * 1e-9 << ','
           << pose.translation().x() << ',' << pose.translation().y() << ',' << pose.translation().z() << ','
           << orientation.x() << ',' << orientation.y() << ',' << orientation.z() << ',' << orientation.w() << ','
           << speed << ',' << angular_speed << ',' << metrics.sigma_min << ',' << metrics.sigma_max << ','
           << metrics.condition_number << ',' << metrics.manipulability << ',' << margin << ','
           << distance << ',' << angle << ',' << velocity_source;
      for (const auto* values : {&q, &dq, &ddq})
        for (Eigen::Index i = 0; i < values->size(); ++i) csv_ << ',' << (*values)[i];
      csv_ << '\n'; csv_.flush();
      if (!csv_) throw std::runtime_error("CSV write failed");
      last_stamp_ = stamp; last_q_ = q; last_dq_ = dq; last_velocity_source_ = velocity_source;
      ++rows_;
      if (rows_ == 1) RCLCPP_INFO(node_->get_logger(), "First measured sample recorded");
    } catch (const std::exception& e) {
      failed_ = true;
      RCLCPP_ERROR(node_->get_logger(), "Evaluation stopped: %s", e.what());
      rclcpp::shutdown();
    }
  }
  rclcpp::Node::SharedPtr node_;
  moveit::core::RobotModelPtr model_;
  moveit::core::RobotState state_;
  const moveit::core::JointModelGroup* group_ = nullptr;
  const moveit::core::LinkModel* base_ = nullptr;
  const moveit::core::LinkModel* tcp_ = nullptr;
  std::vector<std::string> names_;
  std::string base_name_, last_velocity_source_;
  Eigen::VectorXd lower_, upper_, last_q_, last_dq_;
  std::vector<Eigen::Vector3d> path_;
  std::vector<Eigen::Quaterniond> rotations_;
  bool reference_valid_ = false, constant_orientation_ = false, failed_ = false;
  double length_ = 0.30, rate_ = 100.0, max_gap_ = 0.10, max_age_ = 0.50;
  int64_t first_stamp_ = 0, last_stamp_ = 0;
  std::size_t rows_ = 0, rejected_ = 0, decimated_ = 0, missing_velocity_ = 0;
  std::ofstream csv_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
};
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("experiment_logger",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  int result = 0;
  try {
    const char* domain = std::getenv("ROS_DOMAIN_ID");
    if (!domain || std::string(domain) != "10" || !parameter(node, "use_sim_time", false))
      throw std::runtime_error("Evaluation V1 requires isolated FR3 Gazebo domain 10 and use_sim_time=true");
    // Model loading only: no IK plugins, planning client or controller action client.
    robot_model_loader::RobotModelLoader loader(node, "robot_description", false);
    auto model = loader.getModel();
    if (!model) throw std::runtime_error("Cannot load robot model");
    Logger logger(node, model);
    rclcpp::spin(node);  // Single-threaded: no shared-state races between subscriptions.
    if (logger.failed()) result = 1;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(node->get_logger(), "%s", e.what()); result = 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return result;
}
