"""Read-only FR3 Gazebo feedback logger; no motion commands."""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory('panda_moveit')) / 'config'
    # Match the model used by fr3_moveit_gazebo and reference_tracking.
    urdf = (config / 'fr3_sim' / 'fr3_gazebo.urdf').read_text(encoding='utf-8')
    srdf = (config / 'fr3_sim' / 'fr3_gazebo.srdf').read_text(encoding='utf-8')
    franka_config = Path(get_package_share_directory('franka_fr3_moveit_config')) / 'config'
    limits = yaml.safe_load((franka_config / 'fr3_joint_limits.yaml').read_text(encoding='utf-8'))
    return LaunchDescription([
        DeclareLaunchArgument('output_csv', default_value='/tmp/fr3_measured.csv'),
        Node(
            package='panda_moveit', executable='experiment_logger',
            name='experiment_logger', output='screen',
            parameters=[str(config / 'evaluation.yaml'), {
                'robot_description': ParameterValue(urdf, value_type=str),
                'robot_description_semantic': ParameterValue(srdf, value_type=str),
                'robot_description_planning': limits,
                'output_csv': ParameterValue(LaunchConfiguration('output_csv'), value_type=str),
            }],
        ),
    ])
