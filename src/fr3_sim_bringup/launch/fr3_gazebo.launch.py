"""Simulation-only FR3 Gazebo with optional RViz and automatic arm controller.

Starts the joint state broadcaster, then the position trajectory controller.
Does not send a motion goal. No real robot connection.
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _robot_description_nodes(context):
    franka_share = get_package_share_directory("franka_gazebo_bringup")
    xacro_path = os.path.join(franka_share, "urdf", "franka_arm.gazebo.xacro")
    robot_type = context.perform_substitution(LaunchConfiguration("robot_type"))
    if robot_type != "fr3":
        raise RuntimeError("This bringup is restricted to the seven-joint fr3")
    doc = xacro.process_file(
        xacro_path,
        mappings={
            "robot_type": "fr3",
            "hand": "true",
            "ee_id": "franka_hand",
            "gazebo_effort": "true",
        },
    )
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": doc.toxml(), "use_sim_time": True}],
        )
    ]


def generate_launch_description():
    frank_desc = get_package_share_directory("franka_description")
    gz_launch = os.path.join(
        get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
    )
    rviz_config = os.path.join(frank_desc, "rviz", "visualize_franka.rviz")
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={"gz_args": LaunchConfiguration("gz_args")}.items(),
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-topic", "/robot_description"],
        output="screen",
    )
    broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "60",
        ],
        output="screen",
    )
    arm_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "fr3_arm_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "60",
            "--param-file", LaunchConfiguration("controller_config"),
        ],
        condition=IfCondition(LaunchConfiguration("auto_start_arm_controller")),
        output="screen",
    )

    def start_broadcaster(event, context):
        if event.returncode == 0:
            return [broadcaster]
        return [LogInfo(msg="ERROR: FR3 spawn failed; controller startup skipped.")]

    def start_arm_controller(event, context):
        if event.returncode == 0:
            return [arm_controller]
        return [LogInfo(msg="ERROR: Joint state broadcaster failed; arm startup skipped.")]

    return LaunchDescription([
        DeclareLaunchArgument(
            "robot_type", default_value="fr3",
            description="Only fr3 is supported in this simulation",
        ),
        DeclareLaunchArgument(
            "rviz", default_value="true",
            description="Launch RViz alongside Gazebo",
        ),
        DeclareLaunchArgument(
            "gz_args", default_value="-r empty.sdf",
            description="Arguments forwarded to Gazebo Sim",
        ),
        DeclareLaunchArgument(
            "auto_start_arm_controller", default_value="true",
            description="Automatically load, configure and activate the simulated arm controller",
        ),
        DeclareLaunchArgument(
            "controller_config",
            default_value=os.path.expanduser(
                "~/panda_franka_robot/src/panda_moveit/"
                "config/execution/fr3_gazebo_controllers.yaml"
            ),
            description="Absolute path to the simulation controller parameter YAML",
        ),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.dirname(frank_desc)),
        gazebo,
        OpaqueFunction(function=_robot_description_nodes),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["--display-config", rviz_config, "-f", "world"],
            condition=IfCondition(LaunchConfiguration("rviz")),
            output="screen",
            parameters=[{"use_sim_time": True}],
        ),
        # Register both handlers before starting the spawn process.
        RegisterEventHandler(
            OnProcessExit(target_action=broadcaster, on_exit=start_arm_controller)
        ),
        RegisterEventHandler(
            OnProcessExit(target_action=spawn, on_exit=start_broadcaster)
        ),
        spawn,
    ])