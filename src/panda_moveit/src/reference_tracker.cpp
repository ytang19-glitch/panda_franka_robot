#include "panda_moveit/reference_tracker.hpp"
#include "panda_moveit/cost_functions.hpp"
#include "panda_moveit/application_cost.hpp"
#include "panda_moveit/collision_distance.hpp"
#include "panda_moveit/joint_margin_ik.hpp"
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <future>
#include <cstdint>
#include <sstream>
#include <algorithm>
#include <limits>
#include <fstream>
#include <iomanip>
#include <geometry_msgs/msg/pose.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/wait_for_message.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
// Preview by default. Explicit execution is restricted to the FR3 Gazebo profile.
template<typename T>
T param(
  const rclcpp::Node::SharedPtr & node,
  const std::string & name,
  const T & fallback)
{
  if (node->has_parameter(name)) {
    return node->get_parameter(name).get_value<T>();
  }
  return node->declare_parameter<T>(name, fallback);
}
using panda_moveit::validateTiming;
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = rclcpp::Node::make_shared(
    "reference_tracker", options);
  auto display_publisher =
    node->create_publisher<moveit_msgs::msg::DisplayTrajectory>(
      "/display_planned_path",
      rclcpp::QoS(1).reliable().transient_local());
  rclcpp::executors::MultiThreadedExecutor executor;
  std::thread spinner;
  int result = 0;
  try {
    const auto topic = param<std::string>(
      node, "path_topic", "/panda_reference/cartesian_path");
    const auto group = param<std::string>(
      node, "planning_group", "arm");
    const auto tcp_link = param<std::string>(
      node, "tcp_link", "panda_hand");
    const bool execute =
      param<bool>(node, "execute", false);
    const auto runtime_profile = param<std::string>(node, "runtime_profile", "");

    const auto repeat_count = param<int64_t>(node, "repeat_count", 1);
    const auto repeat_mode = param<std::string>(node, "repeat_mode", "ping_pong");
    const auto pause_between_cycles = param<double>(node, "pause_between_cycles", 0.5);
    
    if (repeat_count < 1 || repeat_count > 100 || repeat_mode != "ping_pong" ||
        !std::isfinite(pause_between_cycles) || pause_between_cycles < 0.0 ||
        pause_between_cycles > 10.0) {
      throw std::runtime_error("Repeat count must be 1..100, mode ping_pong, pause 0..10 seconds");
    }
    RCLCPP_INFO(node->get_logger(), "V4 repeat_count=%lld mode=%s; preview shows first traversal only",
      static_cast<long long>(repeat_count), repeat_mode.c_str());
    RCLCPP_INFO(node->get_logger(), "Reference tracker repeated execution v4: execute=%s profile=%s",
      execute ? "true" : "false", runtime_profile.c_str());
    if (execute && (runtime_profile != "fr3_gazebo" ||
                    !param<bool>(node, "use_sim_time", false))) {
      throw std::runtime_error("Execution requires the FR3 Gazebo profile and simulation time");
    }
    
    const bool move_to_start =
      param<bool>(node, "move_to_start", true);
    const bool keep_orientation =
      param<bool>(node, "keep_current_orientation", true);
    const bool avoid_collisions =
      param<bool>(node, "avoid_collisions", true);
    const double eef_step =
      param<double>(node, "eef_step", 0.005);
    const double minimum_fraction =
      param<double>(node, "minimum_fraction", 1.0);
    const double planning_time =
      param<double>(node, "planning_time", 10.0);
    const double wait_timeout =
      param<double>(node, "wait_timeout", 30.0);
    const double display_wait =
      param<double>(node, "display_wait", 10.0);

    if (!avoid_collisions || minimum_fraction != 1.0) throw std::runtime_error("New tracker requires collision checking and full completion");
    if (topic.empty() || group.empty() || tcp_link.empty()) {
      throw std::runtime_error(
        "Topic, planning group and TCP link must not be empty");
    }
    if (!std::isfinite(eef_step) || eef_step <= 0.0 ||
        !std::isfinite(minimum_fraction) ||
        minimum_fraction <= 0.0 || minimum_fraction > 1.0 ||
        !std::isfinite(planning_time) || planning_time <= 0.0 ||
        !std::isfinite(wait_timeout) || wait_timeout <= 0.0 ||
        !std::isfinite(display_wait) || display_wait < 0.0) {
      throw std::runtime_error(
        "Invalid numeric planning/display parameters");
    }
    // 1. Receive the Cartesian path.
    nav_msgs::msg::Path path;
    const auto timeout =
      std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double>(wait_timeout));
    RCLCPP_INFO(
      node->get_logger(),
      "Waiting for path on %s",
      topic.c_str());
    if (!rclcpp::wait_for_message(path, node, topic, timeout)) {
      throw std::runtime_error(
        "Timed out waiting for path; check bridge and QoS");
    }
    if (path.header.frame_id.empty() || path.poses.empty()) {
      throw std::runtime_error(
        "Path frame_id is empty or path has no waypoints");
    }
    RCLCPP_INFO(
      node->get_logger(),
      "Received %zu waypoints in %s",
      path.poses.size(),
      path.header.frame_id.c_str());
    // 2. Start ROS callback processing.
    executor.add_node(node);
    spinner = std::thread(
      [&executor]() {
        executor.spin();
      });
    // 3. Configure MoveIt.
    moveit::planning_interface::MoveGroupInterface move_group(
      node, group);
    move_group.setPlanningTime(planning_time);
    if (!move_group.getRobotModel()->hasLinkModel(tcp_link) ||
        !move_group.setEndEffectorLink(tcp_link) ||
        move_group.getEndEffectorLink() != tcp_link) {
      throw std::runtime_error("Invalid or rejected TCP link: " + tcp_link);
    }
    const double velocity_scaling = param<double>(node, "velocity_scaling", 0.1);
    const double acceleration_scaling = param<double>(node, "acceleration_scaling", 0.1);
    if (!std::isfinite(velocity_scaling) || velocity_scaling <= 0 || velocity_scaling > 1 ||
        !std::isfinite(acceleration_scaling) || acceleration_scaling <= 0 || acceleration_scaling > 1) {
      throw std::runtime_error("Scaling factors must be in (0, 1]");
    }
    move_group.setMaxVelocityScalingFactor(velocity_scaling);
    move_group.setMaxAccelerationScalingFactor(acceleration_scaling);
    // No TF2 conversion is performed here.
    // Coordinates must already be valid in this reference frame.
    move_group.setPoseReferenceFrame(path.header.frame_id);
    // Start the state monitor before requesting the first state.
    if (!move_group.startStateMonitor(5.0)) {
      throw std::runtime_error("Unable to start MoveIt current state monitor");
    }
    const auto current_state = move_group.getCurrentState(10.0);
    if (!current_state) {
      throw std::runtime_error(
        "MoveIt did not provide a current robot state");
    }
    const auto current_pose = move_group.getCurrentPose(tcp_link);
    if (keep_orientation &&
        current_pose.header.frame_id != path.header.frame_id) {
      throw std::runtime_error(
        "Current TCP pose frame differs from path frame; TF2 required");
    }
    // 4. Validate and prepare Cartesian waypoints.
    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.reserve(path.poses.size());
    for (const auto & stamped : path.poses) {
      if (!stamped.header.frame_id.empty() &&
          stamped.header.frame_id != path.header.frame_id) {
        throw std::runtime_error(
          "Waypoint frame differs from path frame");
      }
      auto pose = stamped.pose;
      if (!std::isfinite(pose.position.x) ||
          !std::isfinite(pose.position.y) ||
          !std::isfinite(pose.position.z)) {
        throw std::runtime_error(
          "Waypoint has a non-finite position");
      }
      const double qnorm = std::sqrt(
        pose.orientation.x * pose.orientation.x +
        pose.orientation.y * pose.orientation.y +
        pose.orientation.z * pose.orientation.z +
        pose.orientation.w * pose.orientation.w);
      if (!std::isfinite(qnorm) || qnorm < 1e-6) {
        throw std::runtime_error(
          "Waypoint has an invalid quaternion");
      }
      if (keep_orientation) {
        pose.orientation = current_pose.pose.orientation;
      } else {
        pose.orientation.x /= qnorm;
        pose.orientation.y /= qnorm;
        pose.orientation.z /= qnorm;
        pose.orientation.w /= qnorm;
      }
      waypoints.push_back(pose);
    }
    // 5. Set the initial state for RViz playback.
    moveit_msgs::msg::DisplayTrajectory display_msg;
    display_msg.model_id =
      move_group.getRobotModel()->getName();
    moveit::core::robotStateToRobotStateMsg(
      *current_state, display_msg.trajectory_start);
    // 6. Optionally plan the approach to the first waypoint.
    // Ask the planning server to use its own current state, not an older
    // client snapshot. The initial Cartesian preview starts at the planned approach end.
    if (move_to_start) {
      move_group.setStartStateToCurrentState();
      RCLCPP_INFO(node->get_logger(), "Approach: using MoveIt server current state");
      move_group.setPoseTarget(waypoints.front(), tcp_link);
      moveit::planning_interface::MoveGroupInterface::Plan approach;
      const auto status = move_group.plan(approach);
      move_group.clearPoseTargets();
      if (status != moveit::core::MoveItErrorCode::SUCCESS) {
        throw std::runtime_error(
          "Failed to plan approach to first waypoint");
      }
      const auto & joint_traj =
        approach.trajectory.joint_trajectory;
      if (joint_traj.points.empty() ||
          joint_traj.joint_names.empty() ||
          joint_traj.points.back().positions.size() !=
          joint_traj.joint_names.size()) {
        throw std::runtime_error(
          "Invalid approach trajectory endpoint");
      }
      validateTiming(approach.trajectory, "Approach trajectory");
      RCLCPP_INFO(
        node->get_logger(),
        "Approach trajectory timing validation passed");
      // Use the actual start state returned with the server's approach plan.
      display_msg.trajectory_start = approach.start_state;
      moveit::core::robotStateMsgToRobotState(approach.start_state, *current_state);
      current_state->update();
      moveit::core::RobotState preview(*current_state);
      preview.setVariablePositions(
        joint_traj.joint_names,
        joint_traj.points.back().positions);
      preview.update();
      // The Cartesian preview starts at the approach endpoint.
      move_group.setStartState(preview);
      display_msg.trajectory.push_back(approach.trajectory);
      RCLCPP_INFO(
        node->get_logger(),
        "Approach planned; Cartesian preview starts at its endpoint");
    } else {
      move_group.setStartState(*current_state);
    }
    const auto model=move_group.getRobotModel();
    auto client=node->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
    if(!client->wait_for_service(std::chrono::seconds(10))) throw std::runtime_error("No /get_planning_scene service");
    auto request=std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    using C=moveit_msgs::msg::PlanningSceneComponents;
    request->components.components=C::SCENE_SETTINGS|C::ROBOT_STATE|C::ROBOT_STATE_ATTACHED_OBJECTS|
      C::WORLD_OBJECT_NAMES|C::WORLD_OBJECT_GEOMETRY|C::OCTOMAP|C::TRANSFORMS|C::ALLOWED_COLLISION_MATRIX|C::LINK_PADDING_AND_SCALING;
    auto future=client->async_send_request(request);
    if(future.wait_for(std::chrono::seconds(10))!=std::future_status::ready)
      throw std::runtime_error("Planning scene request timed out");
    planning_scene::PlanningScene scene(model);
    const auto snapshot=future.get()->scene;
    if(snapshot.is_diff) throw std::runtime_error("Expected a full planning scene");
    scene.setPlanningSceneMsg(snapshot);
    const bool optimize_joint_margin = param<bool>(node, "optimize_joint_margin", false);
    panda_moveit::JointMarginIKOptions margin_options;
    margin_options.objective.desired_margin = param<double>(node, "desired_joint_margin", 0.20);
    margin_options.objective.minimum_margin = param<double>(node, "tcp_minimum_joint_margin_rad", 0.0);
    if (!std::isfinite(margin_options.objective.minimum_margin) ||
        margin_options.objective.minimum_margin < 0.0)
      throw std::runtime_error("Invalid minimum joint-margin floor");
    margin_options.objective.margin_weight = param<double>(node, "joint_limit_cost_weight", 0.0);
    margin_options.objective.movement_weight = param<double>(node, "joint_cost_weight", 1.0);
    margin_options.objective.joint_step_scale = param<double>(node, "joint_step_scale", 0.10);
    margin_options.objective.max_joint_step = param<double>(node, "joint_margin_max_joint_step_rad", 0.15);
    const auto margin_attempts = param<int64_t>(node, "joint_margin_ik_attempts", 24);
    const auto margin_candidates = param<int64_t>(node, "joint_margin_max_candidates", 8);
    const auto margin_seed = param<int64_t>(node, "joint_margin_random_seed", 42);
    if (margin_attempts < 1 || margin_attempts > 100 || margin_candidates < 2 ||
        margin_candidates > 16 || margin_seed < 0 || margin_seed > 4294967295LL)
      throw std::runtime_error("Invalid joint-margin IK sampling parameters");
    margin_options.attempts = static_cast<std::size_t>(margin_attempts);
    margin_options.max_candidates = static_cast<std::size_t>(margin_candidates);
    margin_options.seed = static_cast<std::uint32_t>(margin_seed);
    margin_options.ik_timeout_s = param<double>(node, "joint_margin_ik_timeout_s", 0.01);
    margin_options.seed_span_rad = param<double>(node, "joint_margin_seed_span_rad", 0.30);
    margin_options.budget_s = param<double>(node, "joint_margin_time_budget_s", 15.0);
    const auto margin_joint_weights = param<std::vector<double>>(
      node, "joint_weights", {1, 1, 10, 10, 1, 1, 1});
    const Eigen::VectorXd margin_weights = Eigen::Map<const Eigen::VectorXd>(
      margin_joint_weights.data(), margin_joint_weights.size());
    const auto planProcess = [&](const moveit::core::RobotState& cartesian_start) {
    move_group.setStartState(cartesian_start);
    RCLCPP_INFO(node->get_logger(), "========== Cartesian Planning Diagnostics ==========");
    RCLCPP_INFO(node->get_logger(), "Planning group: %s", group.c_str());
    RCLCPP_INFO(node->get_logger(), "Requested TCP: %s", tcp_link.c_str());
    RCLCPP_INFO(node->get_logger(), "Actual end effector: %s", move_group.getEndEffectorLink().c_str());
    RCLCPP_INFO(node->get_logger(), "Planning frame: %s", move_group.getPlanningFrame().c_str());
    RCLCPP_INFO(node->get_logger(), "Pose reference frame: %s", move_group.getPoseReferenceFrame().c_str());
    RCLCPP_INFO(node->get_logger(), "Waypoints: %zu; eef_step: %.6f m; collision checking: %s",
      waypoints.size(), eef_step, avoid_collisions ? "enabled" : "disabled");
    const auto& first_waypoint = waypoints.front();
    const auto& last_waypoint = waypoints.back();
    RCLCPP_INFO(node->get_logger(), "First waypoint: [%.6f, %.6f, %.6f]",
      first_waypoint.position.x, first_waypoint.position.y, first_waypoint.position.z);
    RCLCPP_INFO(node->get_logger(), "Last waypoint: [%.6f, %.6f, %.6f]",
      last_waypoint.position.x, last_waypoint.position.y, last_waypoint.position.z);
    moveit_msgs::msg::RobotTrajectory cartesian_trajectory;
    moveit_msgs::msg::MoveItErrorCodes error_code;
    const double fraction = move_group.computeCartesianPath(
      waypoints,
      eef_step,
      cartesian_trajectory,
      avoid_collisions,
      &error_code);
    RCLCPP_INFO(node->get_logger(), "Cartesian planning error code: %d", error_code.val);
    RCLCPP_INFO(node->get_logger(), "Generated trajectory points: %zu",
      cartesian_trajectory.joint_trajectory.points.size());
    RCLCPP_INFO(node->get_logger(), "Cartesian path completion: %.2f%%", fraction * 100.0);
    if (error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      throw std::runtime_error("MoveIt Cartesian planning error: " + std::to_string(error_code.val));
    }
    if (!std::isfinite(fraction) || fraction < minimum_fraction ||
        cartesian_trajectory.joint_trajectory.points.empty()) {
      throw std::runtime_error("Cartesian planning failed or path incomplete");
    }
    robot_trajectory::RobotTrajectory timed(move_group.getRobotModel(), group);
    timed.setRobotTrajectoryMsg(cartesian_start, cartesian_trajectory);
    if (optimize_joint_margin) {
      const auto improvement = panda_moveit::improveJointMarginIK(
        timed, scene, tcp_link, margin_weights, margin_options);
      RCLCPP_INFO(node->get_logger(),
        "JOINT-MARGIN IK ACTIVE: changed=%s; objective %.8f -> %.8f; "
        "margin penalty %.8f -> %.8f; min %.6f -> %.6f rad; mean %.6f -> %.6f rad; %s",
        improvement.changed ? "true" : "false", improvement.cost_before, improvement.cost_after,
        improvement.penalty_before, improvement.penalty_after,
        improvement.minimum_before, improvement.minimum_after,
        improvement.mean_before, improvement.mean_after, improvement.reason.c_str());
    }
    // Retiming can alter the sampled path; execution requires subsequent preflight checks.
    panda_moveit::timeParameterize(timed, velocity_scaling, acceleration_scaling);
    timed.getRobotTrajectoryMsg(cartesian_trajectory);
    validateTiming(cartesian_trajectory, "Cartesian trajectory");
    if (optimize_joint_margin || margin_options.objective.minimum_margin > 0.0) {
      // Validate the retimed controller interpolation, not just the IK knots.
      panda_moveit::validateExecutionSamples(scene, cartesian_trajectory, group, tcp_link,
        path.header.frame_id, waypoints, 0.001, 0.005, margin_options.objective.minimum_margin);
    }
    RCLCPP_INFO(
      node->get_logger(),
      "Cartesian trajectory timing validation passed");
    const auto & points =
      cartesian_trajectory.joint_trajectory.points;
    const auto & last = points.back().time_from_start;
    RCLCPP_INFO(
      node->get_logger(),
      "Cartesian trajectory points: %zu; final time: %d.%09u s",
      points.size(),
      last.sec,
      last.nanosec);
    return cartesian_trajectory;
    };
    moveit::core::RobotState planned_process_start(*current_state);
    if (move_to_start) {
      const auto& approach_jt = display_msg.trajectory.front().joint_trajectory;
      planned_process_start.setVariablePositions(approach_jt.joint_names, approach_jt.points.back().positions);
      planned_process_start.update();
    }
    auto cartesian_trajectory = planProcess(planned_process_start);
    const auto scoreProcess = [&](const moveit_msgs::msg::RobotTrajectory& cartesian_trajectory, bool write_csv, int64_t traversal = 1) {
    // Evaluate the retimed process segment only, using a frozen scene snapshot.
    // This is a diagnostic, NOT a modification to MoveIt's optimization objective.
    const auto application=param<std::string>(node,"application_name","baseline");
    const auto weights=param<std::vector<double>>(node,"joint_weights",{1,1,10,10,1,1,1});
    const panda_moveit::CostTerms coefficients{
      param<double>(node,"joint_cost_weight",1.0),
      param<double>(node,"singularity_cost_weight",0.0),
      param<double>(node,"collision_cost_weight",0.0),
      param<double>(node,"smoothness_cost_weight",0.0),
      param<double>(node,"joint_limit_cost_weight",0.0),
      param<double>(node,"orientation_cost_weight",0.0),
      param<double>(node,"wrist_cost_weight",0.0)};
    const double safe=param<double>(node,"desired_clearance",0.10);
    const double length=param<double>(node,"characteristic_length",0.30);
    const double sigma_scale=param<double>(node,"singularity_scale",0.10);
    const double step_scale=param<double>(node,"joint_step_scale",0.10);
    auto csv=param<std::string>(node,"cost_csv_path","");
    if (execute && repeat_count > 1 && !csv.empty()) {
      std::ostringstream suffix;
      suffix << "_cycle_" << std::setw(3) << std::setfill('0') << traversal;
      const auto slash=csv.find_last_of('/');
      const auto dot=csv.find_last_of('.');
      if (dot!=std::string::npos && (slash==std::string::npos || dot>slash))
        csv.insert(dot,suffix.str());
      else csv+=suffix.str()+".csv";
    }
    const double joint_margin=param<double>(node,"desired_joint_margin",0.20);
    const double orientation_scale=param<double>(node,"orientation_scale",0.0872664626);
    const bool margin_mode=param<bool>(node,"singularity_margin_mode",false);
    const double desired_sigma=param<double>(node,"desired_sigma",0.10);
    const auto wrist_name=param<std::string>(node,"wrist_joint_name","");
    const double wrist_desired=param<double>(node,"wrist_desired_angle",0.3490658504);
    const bool wrist_positive=param<bool>(node,"wrist_positive_branch",true);
    for(double s:{joint_margin,orientation_scale,desired_sigma,wrist_desired})
      if(!std::isfinite(s)||s<=0) throw std::runtime_error("Invalid surfacing scale");
    for(double scale:{safe,length,sigma_scale,step_scale})
      if(!std::isfinite(scale)||scale<=0) throw std::runtime_error("Cost scales must be positive");
    const auto& jt=cartesian_trajectory.joint_trajectory;
    const auto* jmg=model->getJointModelGroup(group);
    const auto* link=model->getLinkModel(tcp_link);
    if(!jmg||!link||jmg->getVariableNames()!=jt.joint_names||weights.size()!=jt.joint_names.size())
      throw std::runtime_error("Expected trajectory joint order to match group and cost weights");
    Eigen::VectorXd w=Eigen::Map<const Eigen::VectorXd>(weights.data(),weights.size());
    Eigen::MatrixXd path_matrix(jt.points.size(),weights.size());
    for(size_t k=0;k<jt.points.size();++k)
      path_matrix.row(k)=Eigen::Map<const Eigen::VectorXd>(jt.points[k].positions.data(),weights.size()).transpose();
    double movement=0;
    for(Eigen::Index k=1;k<path_matrix.rows();++k)
      movement+=panda_moveit::jointCost(path_matrix.row(k).transpose(),path_matrix.row(k-1).transpose(),w);

    moveit::core::RobotState state(scene.getCurrentState());
    double singularity=0, clearance=0, joint_limit=0, orientation=0, wrist=0;
    double min_sigma=std::numeric_limits<double>::infinity();
    double min_margin=std::numeric_limits<double>::infinity();
    double min_manip=std::numeric_limits<double>::infinity(), max_condition=0, max_orientation=0;
    // For constant nominal orientation only; varying-orientation paths require
    // an explicit reference correspondence after retiming.
    const auto& nominal=waypoints.front().orientation;
    const Eigen::Quaterniond desired(nominal.w,nominal.x,nominal.y,nominal.z);
    if(coefficients[5]>0) {
      if(!scene.knowsFrameTransform(path.header.frame_id))
        throw std::runtime_error("Unknown orientation reference frame");
      for(const auto& p:waypoints) {
        const Eigen::Quaterniond r(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z);
        if(panda_moveit::orientationError(r,desired)>1e-6)
          throw std::runtime_error("Orientation scoring currently requires constant nominal orientation");
      }
    }
    if(coefficients[6]>0 && (wrist_name.empty() ||
       std::find(jt.joint_names.begin(),jt.joint_names.end(),wrist_name)==jt.joint_names.end() ||
       model->getName().find("panda")!=std::string::npos || model->getName().find("fr3")!=std::string::npos))
      throw std::runtime_error("Wrist policy requires verified non-Panda/FR3 robot and joint name");
    Eigen::Quaterniond desired_global=desired;
    if(coefficients[5]>0)
      desired_global=Eigen::Quaterniond(scene.getFrameTransform(path.header.frame_id).linear())*desired;
    std::vector<std::string> bounded;
    for(const auto& name:jt.joint_names)
      if(model->getVariableBounds(name).position_bounded_) bounded.push_back(name);
    Eigen::VectorXd lo(bounded.size()), hi(bounded.size()), values(bounded.size());
    for(size_t i=0;i<bounded.size();++i) {
      const auto& bounds=model->getVariableBounds(bounded[i]);
      lo[i]=bounds.min_position_; hi[i]=bounds.max_position_;
    }
    double min_distance=std::numeric_limits<double>::infinity();
    size_t invalid_samples=0;
    for(const auto& point:jt.points) {
      state.setVariablePositions(jt.joint_names,point.positions);
      state.update();
      Eigen::MatrixXd jac;
      if(!state.getJacobian(jmg,link,Eigen::Vector3d::Zero(),jac))
        throw std::runtime_error("Cannot compute TCP Jacobian");
      // Convert angular rows to a comparable translational scale.
      jac.bottomRows(3)*=length;
      const auto metrics=panda_moveit::jacobianMetrics(jac);
      min_sigma=std::min(min_sigma,metrics.sigma_min);
      min_manip=std::min(min_manip,metrics.manipulability);
      max_condition=std::max(max_condition,metrics.condition_number);
      singularity+=margin_mode?panda_moveit::singularityMarginCost(metrics.sigma_min,desired_sigma):
        sigma_scale*sigma_scale/(metrics.sigma_min*metrics.sigma_min+1e-6);
      for(size_t i=0;i<bounded.size();++i){
        values[i]=state.getVariablePosition(bounded[i]);
        min_margin=std::min(min_margin,std::min(values[i]-lo[i],hi[i]-values[i]));
      }
      if(!bounded.empty()) joint_limit+=panda_moveit::jointLimitCost(values,lo,hi,joint_margin)/bounded.size();
      if(coefficients[5]>0){
        const Eigen::Quaterniond actual(state.getGlobalLinkTransform(link).linear());
        const double error=panda_moveit::orientationError(actual,desired_global);
        max_orientation=std::max(max_orientation,error);
        orientation+=error*error/(orientation_scale*orientation_scale);
      }
      if(coefficients[6]>0)
        wrist+=panda_moveit::wristSingularityCost(state.getVariablePosition(wrist_name),wrist_desired,wrist_positive);
      const auto measured=panda_moveit::measureClearance(scene,state);
      if(measured.colliding||!state.satisfiesBounds()) ++invalid_samples;
      min_distance=std::min(min_distance,measured.distance);
      clearance+=panda_moveit::collisionCost(measured.distance,safe)/(safe*safe);
    }
    const double n=static_cast<double>(jt.points.size());
    const panda_moveit::CostTerms terms{
      movement/((n-1)*step_scale*step_scale),
      singularity/n,
      clearance/n,
      panda_moveit::smoothnessCost(path_matrix)/(std::max(1.0,n-2)*step_scale*step_scale),
      joint_limit/n,orientation/n,wrist/n};
    const double total=panda_moveit::combinedCost(terms,coefficients);
    RCLCPP_INFO(node->get_logger(),"Application %s (diagnostic scoring; joint-margin IK %s)",
      application.c_str(), optimize_joint_margin ? "enabled" : "disabled");
    RCLCPP_INFO(node->get_logger(),"Normalized terms: joint=%.8f singularity=%.8f clearance=%.8f smoothness=%.8f",terms[0],terms[1],terms[2],terms[3]);
    RCLCPP_INFO(node->get_logger(),"Weights: %.3f %.3f %.3f %.3f; total=%.8f; min_world_clearance=%.6g m; invalid_samples=%zu",coefficients[0],coefficients[1],coefficients[2],coefficients[3],total,min_distance,invalid_samples);
    RCLCPP_INFO(node->get_logger(),"Surfacing terms: joint_margin=%.8f orientation=%.8f wrist=%.8f",terms[4],terms[5],terms[6]);
    RCLCPP_INFO(node->get_logger(),"Metrics: min_sigma=%.8g min_manipulability=%.8g max_condition=%.8g min_joint_margin=%.8g rad",min_sigma,min_manip,max_condition,min_margin);
    if(coefficients[5]>0) RCLCPP_INFO(node->get_logger(),"Max nominal orientation error: %.8g rad",max_orientation);
    if(write_csv && !csv.empty()) {
      std::ofstream out(csv);
      if(!out) throw std::runtime_error("Cannot open cost CSV");
      out<<std::setprecision(16)<<"application,joint,singularity,clearance,smoothness,total,min_world_clearance_m,invalid_samples,joint_margin,orientation,wrist,min_sigma,min_manipulability,max_condition,min_joint_margin_rad,max_orientation_error_rad\n"
         <<application<<","<<terms[0]<<","<<terms[1]<<","<<terms[2]<<","<<terms[3]<<","<<total<<","<<min_distance<<","<<invalid_samples<<","<<terms[4]<<","<<terms[5]<<","<<terms[6]<<","<<min_sigma<<","<<min_manip<<","<<max_condition<<","<<min_margin<<",";
      if(coefficients[5]>0) out<<max_orientation;
      out<<"\n";
      out.flush();
      if(!out) throw std::runtime_error("Cannot write cost CSV");
    }
    if(invalid_samples) throw std::runtime_error("Retimed process path contains invalid sampled states; preview rejected");
    };
    scoreProcess(cartesian_trajectory, !execute);
    // Sample checks are not continuous collision or Cartesian accuracy validation.
    // 9. Publish both segments for RViz preview.
    display_msg.trajectory.push_back(cartesian_trajectory);
    display_publisher->publish(display_msg);
    RCLCPP_INFO(
      node->get_logger(),
      "Published %zu trajectory segment(s) to /display_planned_path",
      display_msg.trajectory.size());
    if (!execute) {
      RCLCPP_INFO(node->get_logger(), "Planning-only preview; no robot motion executed");
    } else {
      // Simulation-only guard; ROS domains and sim time are not hardware interlocks.
      if (velocity_scaling > 0.1 || acceleration_scaling > 0.1)
        throw std::runtime_error("Initial simulation execution requires scaling <= 0.1");
      if (!move_to_start)
        throw std::runtime_error("Execution requires an explicitly planned approach");
      const double position_tol = param<double>(node, "execution_position_tolerance", 0.005);
      const double orientation_tol = param<double>(node, "execution_orientation_tolerance", 0.02);
      if (!std::isfinite(position_tol) || position_tol <= 0 || position_tol > 0.005 ||
          !std::isfinite(orientation_tol) || orientation_tol <= 0 || orientation_tol > 0.02)
        throw std::runtime_error("Invalid initial simulation TCP tolerance");
      // Preserve the raw server joint state for comparison; constructing a
      // RobotState can otherwise hide certain differences from the message.
      decltype(snapshot.robot_state.joint_state) server_joint_state;
      const auto refreshScene = [&]() {
        auto pending = client->async_send_request(request);
        if (pending.wait_for(std::chrono::seconds(10)) != std::future_status::ready)
          throw std::runtime_error("Fresh planning scene request timed out");
        const auto msg = pending.get()->scene;
        if (msg.is_diff) throw std::runtime_error("Expected full planning scene");
        scene.setPlanningSceneMsg(msg);
        server_joint_state = msg.robot_state.joint_state;
        if (server_joint_state.name.size() != server_joint_state.position.size())
          throw std::runtime_error("Malformed planning scene joint state");
      };
      const auto checkStart = [&](const auto& segment) {
        const auto actual = move_group.getCurrentState(10.0);
        if (!actual) throw std::runtime_error("No live robot state");
        // Fetch server state again after validation and the fresh client read,
        // so the comparison takes place immediately before dispatch.
        refreshScene();
        const auto& joints = segment.joint_trajectory;
        const auto& server_state = scene.getCurrentState();
        bool mismatch = false;
        for (size_t j=0; j<joints.joint_names.size(); ++j) {
          const auto& name = joints.joint_names[j];
          const double measured = actual->getVariablePosition(name);
          const auto it = std::find(server_joint_state.name.begin(), server_joint_state.name.end(), name);
          if (it == server_joint_state.name.end())
            throw std::runtime_error("Planning scene missing joint: " + name);
          const auto index = static_cast<size_t>(it - server_joint_state.name.begin());
          const double server = server_joint_state.position[index];
          const double scene_position = server_state.getVariablePosition(name);
          const double planned = joints.points.front().positions[j];
          RCLCPP_INFO(node->get_logger(),
            "START CHECK %s: planned=%.8f client=%.8f server_raw=%.8f server_scene=%.8f client_error=%.8f server_error=%.8f",
            name.c_str(), planned, measured, server, scene_position,
            std::abs(measured-planned), std::abs(server-planned));
          if (!std::isfinite(measured) || !std::isfinite(server) || !std::isfinite(planned) ||
              std::abs(measured-planned)>0.005 || std::abs(server-planned)>0.005 ||
              !std::isfinite(scene_position) || std::abs(scene_position-planned)>0.005 ||
              std::abs(measured-server)>0.005) {
            mismatch = true;
          }
        }
        if (mismatch) {
          throw std::runtime_error("Execution start mismatch: see START CHECK; stabilize robot and replan, do not bypass validation");
        }
      };
      // Preflight both segments before moving either; recheck each against a fresh scene.
      const std::vector<geometry_msgs::msg::Pose> no_reference;
      const auto validateSegment = [&](size_t i) {
        const auto& segment = display_msg.trajectory[i];
        const bool process = i+1 == display_msg.trajectory.size();
        panda_moveit::validateExecutionSamples(scene, segment, group, tcp_link,
          path.header.frame_id, process ? waypoints : no_reference, position_tol, orientation_tol,
          process ? margin_options.objective.minimum_margin : 0.0);
      };
      refreshScene();
      for (size_t i=0;i<display_msg.trajectory.size();++i) validateSegment(i);
      const auto executeSegment = [&](size_t i) {
        refreshScene();
        validateSegment(i);
        checkStart(display_msg.trajectory[i]);
        if (!rclcpp::ok()) throw std::runtime_error("ROS shutdown before execution");
        RCLCPP_WARN(node->get_logger(), "Gazebo execution: segment %zu/%zu", i+1, display_msg.trajectory.size());
        const auto status = move_group.execute(display_msg.trajectory[i]);
        if (status != moveit::core::MoveItErrorCode::SUCCESS) {
          move_group.stop();
          throw std::runtime_error("MoveIt execution failed at segment " + std::to_string(i+1) +
            "; error code=" + std::to_string(status.val));
        }
        RCLCPP_INFO(node->get_logger(), "Segment %zu completed", i+1);
      };
      if (display_msg.trajectory.size() != 2)
        throw std::runtime_error("Expected approach and process segments");
      const auto approach_end = display_msg.trajectory.front().joint_trajectory.points.back();
      const auto approach_names = display_msg.trajectory.front().joint_trajectory.joint_names;
      const auto& preview_jt = display_msg.trajectory.back().joint_trajectory;
      for (size_t j=0; j<approach_names.size(); ++j) {
        const auto it = std::find(preview_jt.joint_names.begin(), preview_jt.joint_names.end(), approach_names[j]);
        if (it == preview_jt.joint_names.end()) throw std::runtime_error("Preview joint missing");
        const size_t idx=static_cast<size_t>(it-preview_jt.joint_names.begin());
        RCLCPP_INFO(node->get_logger(), "PREVIEW JOIN %s: approach_end=%.8f process_start=%.8f delta=%.8f",
          approach_names[j].c_str(), approach_end.positions[j], preview_jt.points.front().positions[idx],
          std::abs(approach_end.positions[j]-preview_jt.points.front().positions[idx]));
      }
      executeSegment(0);
      const auto settleRobot = [&]() {
      // Require several fresh, advancing simulation-state samples to agree
      // before planning the process. This is a sampled settling check.
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(6);
      decltype(move_group.getCurrentState(1.0)) settled;
      std::vector<double> previous;
      unsigned stable=0;
      auto previous_stamp = node->now();
      while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        const auto now = node->now();
        if (now <= previous_stamp) continue;
        const auto measured = move_group.getCurrentState(1.0);
        if (!measured) { stable=0; previous.clear(); continue; }
        refreshScene();
        std::vector<double> q;
        bool agrees=true;
        for (const auto& name : approach_names) {
          const double value=measured->getVariablePosition(name);
          const auto it=std::find(server_joint_state.name.begin(),server_joint_state.name.end(),name);
          if(it==server_joint_state.name.end()) throw std::runtime_error("Server state missing joint: "+name);
          const double server=server_joint_state.position[static_cast<size_t>(it-server_joint_state.name.begin())];
          if(!std::isfinite(value)||!std::isfinite(server)||std::abs(value-server)>0.001) agrees=false;
          q.push_back(value);
        }
        const double elapsed=(now-previous_stamp).seconds();
        bool quiet=agrees && previous.size()==q.size() && elapsed>0;
        if(quiet) for(size_t j=0;j<q.size();++j)
          if(std::abs(q[j]-previous[j])>0.0005 || std::abs(q[j]-previous[j])/elapsed>0.01) quiet=false;
        stable=quiet?stable+1:0;
        previous=q;
        previous_stamp=now;
        if(stable>=4) { settled=measured; break; }
      }
      if(!settled) throw std::runtime_error("Robot did not settle with consistent fresh feedback after execution");
      settled->update();
      return settled;
      };

      auto settled=settleRobot();
      for(size_t j=0;j<approach_names.size();++j) {
        const double actual=settled->getVariablePosition(approach_names[j]);
        RCLCPP_INFO(node->get_logger(),"APPROACH END %s: commanded=%.8f actual=%.8f error=%.8f",
          approach_names[j].c_str(),approach_end.positions[j],actual,std::abs(actual-approach_end.positions[j]));
      }
      const auto checkTcp = [&](const moveit::core::RobotState& measured,
                                const geometry_msgs::msg::Pose& target,
                                const char* label) {
        if(!scene.knowsFrameTransform(path.header.frame_id))
          throw std::runtime_error("Unknown process reference frame");
        const auto frame_tf=scene.getFrameTransform(path.header.frame_id);
        const Eigen::Vector3d desired_position=frame_tf*Eigen::Vector3d(target.position.x,target.position.y,target.position.z);
        const Eigen::Quaterniond desired_orientation=(Eigen::Quaterniond(frame_tf.linear())*
          Eigen::Quaterniond(target.orientation.w,target.orientation.x,target.orientation.y,target.orientation.z)).normalized();
        const auto actual_tcp=measured.getGlobalLinkTransform(tcp_link);
        const double position_error=(actual_tcp.translation()-desired_position).norm();
        const double orientation_error=panda_moveit::orientationError(Eigen::Quaterniond(actual_tcp.linear()),desired_orientation);
        RCLCPP_INFO(node->get_logger(), "%s TCP error: position=%.8f m orientation=%.8f rad",label,position_error,orientation_error);
        if(!std::isfinite(position_error)||!std::isfinite(orientation_error)||position_error>position_tol||orientation_error>orientation_tol)
          throw std::runtime_error(std::string(label)+" did not reach reference TCP; stopping repetition");
      };
      checkTcp(*settled,waypoints.front(),"APPROACH");
      for (int64_t traversal=1; traversal<=repeat_count; ++traversal) {
        if (!rclcpp::ok()) throw std::runtime_error("ROS shutdown before next traversal");
        if (traversal>1) {
          // Reverse the geometric reference, not an already timed joint trajectory.
          std::reverse(waypoints.begin(),waypoints.end());
          const auto pause_deadline=std::chrono::steady_clock::now()+
            std::chrono::duration<double>(pause_between_cycles);
          while (rclcpp::ok() && std::chrono::steady_clock::now()<pause_deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
          if (!rclcpp::ok()) throw std::runtime_error("ROS shutdown during pause");
          settled=settleRobot();
        }
        RCLCPP_INFO(node->get_logger(),"TRAVERSAL %lld/%lld direction=%s",
          static_cast<long long>(traversal),static_cast<long long>(repeat_count),
          traversal%2==1?"forward":"reverse");
        refreshScene();
        checkTcp(*settled,waypoints.front(),"PROCESS START");
        RCLCPP_INFO(node->get_logger(),"Replanning Cartesian process from measured endpoint");
        cartesian_trajectory=planProcess(*settled);
        display_msg.trajectory.back()=cartesian_trajectory;
        refreshScene();
        validateSegment(1);
        scoreProcess(cartesian_trajectory,true,traversal);
        moveit_msgs::msg::DisplayTrajectory process_display;
        process_display.model_id=display_msg.model_id;
        moveit::core::robotStateToRobotStateMsg(*settled,process_display.trajectory_start);
        process_display.trajectory.push_back(cartesian_trajectory);
        display_publisher->publish(process_display);
        executeSegment(1);
        settled=settleRobot();
        refreshScene();
        const auto& process_jt=cartesian_trajectory.joint_trajectory;
        for (size_t j=0;j<process_jt.joint_names.size();++j) {
          const auto& name=process_jt.joint_names[j];
          const double actual=settled->getVariablePosition(name);
          const double commanded=process_jt.points.back().positions[j];
          const double error=std::abs(actual-commanded);
          RCLCPP_INFO(node->get_logger(),"PROCESS END %s: commanded=%.8f actual=%.8f error=%.8f",name.c_str(),commanded,actual,error);
          if (!std::isfinite(error)||error>0.005)
            throw std::runtime_error("Process endpoint joint mismatch: "+name);
        }
        checkTcp(*settled,waypoints.back(),"PROCESS END");
        RCLCPP_INFO(node->get_logger(),"TRAVERSAL %lld/%lld completed and endpoint verified",
          static_cast<long long>(traversal),static_cast<long long>(repeat_count));
      }
      RCLCPP_INFO(node->get_logger(), "All trajectory segments executed; CSV contains planned costs only");
    }
    std::this_thread::sleep_for(
      std::chrono::duration<double>(display_wait));
  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      node->get_logger(),
      "Executor failed: %s",
      e.what());
    result = 1;
  }

  executor.cancel();

  if (spinner.joinable()) {
    spinner.join();
  }
  
  rclcpp::shutdown();
  return result;
}

