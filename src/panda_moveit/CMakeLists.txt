cmake_minimum_required(VERSION 3.8)
project(panda_moveit)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)


install(
  DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)

add_executable(reference_tracker
  src/reference_tracker.cpp
  src/cost_functions/joint_cost.cpp
  src/cost_functions/application_cost.cpp
  src/planning_scene/collision_distance.cpp
  src/cost_functions/singularity_cost.cpp
  src/cost_functions/manipulability_cost.cpp
  src/cost_functions/joint_limit_cost.cpp
  src/cost_functions/orientation_cost.cpp
  src/cost_functions/wrist_singularity_cost.cpp
  src/cost_functions/collision_cost.cpp
  src/cost_functions/smoothness_cost.cpp
  src/optimization/weighted_ik.cpp
  src/optimization/trajectory_optimizer.cpp
  src/trajectory/trajectory_validator.cpp
  src/trajectory/time_parameterization.cpp
  src/trajectory/constant_tcp_speed.cpp
  src/trajectory/tcp_timing_core.cpp
  src/cost_functions/tcp_speed_cost.cpp)
target_compile_features(reference_tracker PUBLIC cxx_std_17)
target_include_directories(reference_tracker PRIVATE include)
target_link_libraries(reference_tracker Eigen3::Eigen Threads::Threads)
ament_target_dependencies(reference_tracker rclcpp geometry_msgs nav_msgs trajectory_msgs moveit_msgs moveit_core moveit_ros_planning_interface)
install(TARGETS reference_tracker DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

find_package(shape_msgs REQUIRED)
add_executable(collision_cost_test
  test/integration/test_moveit_collision_cost.cpp
  src/planning_scene/collision_distance.cpp
  src/cost_functions/collision_cost.cpp)
target_compile_features(collision_cost_test PUBLIC cxx_std_17)
target_include_directories(collision_cost_test PRIVATE include)
target_link_libraries(collision_cost_test Eigen3::Eigen Threads::Threads)
ament_target_dependencies(collision_cost_test rclcpp moveit_core moveit_msgs geometry_msgs shape_msgs moveit_ros_planning_interface)
install(TARGETS collision_cost_test DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  add_executable(test_collision_cost test/unit/test_collision_cost.cpp src/cost_functions/collision_cost.cpp)
  target_compile_features(test_collision_cost PUBLIC cxx_std_17)
  target_include_directories(test_collision_cost PRIVATE include)
  target_link_libraries(test_collision_cost Eigen3::Eigen)
  add_test(NAME collision_cost_unit COMMAND test_collision_cost)
  install(TARGETS test_collision_cost DESTINATION lib/${PROJECT_NAME})
endif()

if(BUILD_TESTING)
  add_executable(test_application_cost test/unit/test_application_cost.cpp
    src/cost_functions/application_cost.cpp src/cost_functions/joint_cost.cpp
    src/optimization/trajectory_optimizer.cpp)
  target_compile_features(test_application_cost PUBLIC cxx_std_17)
  target_include_directories(test_application_cost PRIVATE include)
  target_link_libraries(test_application_cost Eigen3::Eigen)
  add_test(NAME application_cost_unit COMMAND test_application_cost)
  install(TARGETS test_application_cost DESTINATION lib/${PROJECT_NAME})
endif()

if(BUILD_TESTING)
  add_executable(test_surfacing_cost test/unit/test_surfacing_cost.cpp
    src/cost_functions/singularity_cost.cpp
    src/cost_functions/manipulability_cost.cpp
    src/cost_functions/joint_limit_cost.cpp
    src/cost_functions/orientation_cost.cpp
    src/cost_functions/wrist_singularity_cost.cpp)
  target_compile_features(test_surfacing_cost PUBLIC cxx_std_17)
  target_include_directories(test_surfacing_cost PRIVATE include)
  target_link_libraries(test_surfacing_cost Eigen3::Eigen)
  add_test(NAME surfacing_cost_unit COMMAND test_surfacing_cost)
  install(TARGETS test_surfacing_cost DESTINATION lib/${PROJECT_NAME})
endif()

# FR3 simulation-only experiment reset
find_package(sensor_msgs REQUIRED)

add_executable(return_home
  src/execution/return_home.cpp
)

target_compile_features(return_home PUBLIC cxx_std_17)

target_link_libraries(return_home Threads::Threads)

ament_target_dependencies(return_home
  rclcpp
  sensor_msgs
  moveit_core
  moveit_msgs
  moveit_ros_planning_interface
)

install(TARGETS return_home
  DESTINATION lib/${PROJECT_NAME}
)

# ============================================================
# Experimental Evaluation Module
# ============================================================

find_package(moveit_ros_planning REQUIRED)

# ------------------------------------------------------------
# 1. Motion Metrics Library
# ------------------------------------------------------------

add_library(fr3_motion_metrics STATIC
  src/evaluation/tcp_metrics.cpp
  src/evaluation/joint_metrics.cpp
  src/evaluation/singularity_metrics.cpp
  src/cost_functions/manipulability_cost.cpp
)

target_compile_features(fr3_motion_metrics PUBLIC cxx_std_17)

target_include_directories(fr3_motion_metrics PUBLIC include)

target_link_libraries(fr3_motion_metrics PUBLIC Eigen3::Eigen)


# ------------------------------------------------------------
# 2. Experiment Logger Node
# ------------------------------------------------------------

add_executable(experiment_logger
  src/evaluation/experiment_logger.cpp
)

target_link_libraries(experiment_logger
  fr3_motion_metrics
)

ament_target_dependencies(experiment_logger
  rclcpp
  sensor_msgs
  nav_msgs
  moveit_core
  moveit_ros_planning
)

install(TARGETS experiment_logger
  DESTINATION lib/${PROJECT_NAME}
)


# ------------------------------------------------------------
# 3. Python Plotting Script
# ------------------------------------------------------------

install(PROGRAMS
  scripts/plot_experiment.py
  DESTINATION lib/${PROJECT_NAME}
)


# ------------------------------------------------------------
# 4. Motion Metrics Unit Test
# ------------------------------------------------------------

if(BUILD_TESTING)

  add_executable(test_motion_metrics
    test/unit/test_motion_metrics.cpp
  )

  target_link_libraries(test_motion_metrics
    fr3_motion_metrics
  )

  add_test(
    NAME motion_metrics_unit
    COMMAND test_motion_metrics
  )

  install(TARGETS test_motion_metrics
    DESTINATION lib/${PROJECT_NAME}
  )

endif()



# TCP speed timing V1: independent mathematical unit tests
if(BUILD_TESTING)
  add_executable(test_tcp_speed test/unit/test_tcp_speed.cpp
    src/trajectory/tcp_timing_core.cpp src/cost_functions/tcp_speed_cost.cpp)
  target_compile_features(test_tcp_speed PUBLIC cxx_std_17)
  target_include_directories(test_tcp_speed PRIVATE include)
  add_test(NAME tcp_speed_unit COMMAND test_tcp_speed)
  install(TARGETS test_tcp_speed DESTINATION lib/${PROJECT_NAME})
endif()
ament_package()
