"""Start the reference client against an already running MoveIt server."""
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def load_yaml(package, path):
    with open(os.path.join(get_package_share_directory(package), path), encoding='utf-8') as f:
        return yaml.safe_load(f)


def setup(context):
    profile = LaunchConfiguration('profile').perform(context)
    application = LaunchConfiguration('application').perform(context)
    execute = LaunchConfiguration('execute').perform(context).lower()
    repeat_count = int(LaunchConfiguration('repeat_count').perform(context))
    repeat_mode = LaunchConfiguration('repeat_mode').perform(context)
    pause = float(LaunchConfiguration('pause_between_cycles').perform(context))
    optimize_margin = LaunchConfiguration('optimize_joint_margin').perform(context).lower()
    if optimize_margin not in ('auto', 'true', 'false'):
        raise RuntimeError('optimize_joint_margin must be auto, true or false')
    if not 1 <= repeat_count <= 100 or repeat_mode != 'ping_pong' or not 0 <= pause <= 10:
        raise RuntimeError('repeat_count 1..100, repeat_mode ping_pong, pause 0..10 seconds')
    if repeat_count > 1 and profile != 'fr3_gazebo':
        raise RuntimeError('Repetition is restricted to FR3 Gazebo')
    if profile not in ('panda_gazebo', 'fr3_gazebo', 'fr3_real'):
        raise RuntimeError('Unknown robot profile')
    if application not in ('baseline', 'welding', 'deburring', 'polishing',
                           'clamp_avoidance', 'pick_and_place', 'surfacing'):
        raise RuntimeError('Unknown application')
    if execute not in ('true', 'false') or (execute == 'true' and profile != 'fr3_gazebo'):
        raise RuntimeError('Execution is opt-in and only available with fr3_gazebo')
    share = get_package_share_directory('panda_moveit')
    package = 'franka_fr3_moveit_config' if profile.startswith('fr3_') else 'panda_moveit'
    kinematics = load_yaml(package, 'config/kinematics.yaml')
    limits = load_yaml(package, 'config/fr3_joint_limits.yaml' if profile.startswith('fr3_') else 'config/joint_limits.yaml')
    params = [os.path.join(share, 'config', 'profiles', profile + '.yaml'),
              os.path.join(share, 'config', 'cost_weights.yaml'),
              os.path.join(share, 'config', 'applications', application + '.yaml'),
              {'robot_description_kinematics': kinematics,
               'robot_description_planning': limits}]
    # Reuse the matching simulation descriptions exported in the earlier fix, if present.
    # Keep them synchronized with the running Gazebo and MoveIt instances.
    if profile == 'fr3_gazebo':
        folder = os.path.join(share, 'config', 'fr3_sim')
        urdf, srdf = (os.path.join(folder, name) for name in ('fr3_gazebo.urdf', 'fr3_gazebo.srdf'))
        if os.path.isfile(urdf) and os.path.isfile(srdf):
            with open(urdf, encoding='utf-8') as u, open(srdf, encoding='utf-8') as s:
                params.append({'robot_description': ParameterValue(u.read(), value_type=str),
                               'robot_description_semantic': ParameterValue(s.read(), value_type=str)})
    params.append({'runtime_profile': profile, 'execute': execute == 'true',
                   'repeat_count': repeat_count, 'repeat_mode': repeat_mode,
                   'pause_between_cycles': pause,
                   'cost_csv_path': ParameterValue(LaunchConfiguration('cost_csv_path'), value_type=str)})
    if optimize_margin != 'auto':
        params.append({'optimize_joint_margin': optimize_margin == 'true'})
    return [Node(package='panda_moveit', executable='reference_tracker', output='screen', parameters=params)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='panda_gazebo'),
        DeclareLaunchArgument('application', default_value='baseline'),
        DeclareLaunchArgument('execute', default_value='false'),
        DeclareLaunchArgument('optimize_joint_margin', default_value='auto'),
        DeclareLaunchArgument('cost_csv_path', default_value=''),
        DeclareLaunchArgument('repeat_count', default_value='1'),
        DeclareLaunchArgument('repeat_mode', default_value='ping_pong'),
        DeclareLaunchArgument('pause_between_cycles', default_value='0.5'),
        OpaqueFunction(function=setup)])
