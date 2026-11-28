"""Simulation-only return to the standard FR3 experimental home pose."""
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    if os.environ.get('ROS_DOMAIN_ID') != '10':
        raise RuntimeError('Return Home requires ROS_DOMAIN_ID=10 (isolated Gazebo)')
    execute = LaunchConfiguration('execute').perform(context).lower()
    if execute not in ('true', 'false'):
        raise RuntimeError('execute must be true or false')
    share = Path(get_package_share_directory('panda_moveit'))
    franka = Path(get_package_share_directory('franka_fr3_moveit_config'))
    urdf = share / 'config/fr3_sim/fr3_gazebo.urdf'
    srdf = share / 'config/fr3_sim/fr3_gazebo.srdf'
    if not urdf.is_file() or not srdf.is_file():
        raise RuntimeError('Missing matching local FR3 Gazebo URDF/SRDF; do not substitute a real robot model')
    with (franka / 'config/kinematics.yaml').open(encoding='utf-8') as f:
        kinematics = yaml.safe_load(f)
    with (franka / 'config/fr3_joint_limits.yaml').open(encoding='utf-8') as f:
        limits = yaml.safe_load(f)
    return [Node(
        package='panda_moveit', executable='return_home', name='return_home',
        output='screen', parameters=[
            str(share / 'config/home_positions.yaml'),
            {'robot_description': ParameterValue(urdf.read_text(), value_type=str),
             'robot_description_semantic': ParameterValue(srdf.read_text(), value_type=str),
             'robot_description_kinematics': kinematics,
             'robot_description_planning': limits,
             'use_sim_time': True, 'execute': execute == 'true'}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('execute', default_value='false'),
        OpaqueFunction(function=setup),
    ])