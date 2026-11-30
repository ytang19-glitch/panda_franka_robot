from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    arguments = {
        "path_type": "linear",
        "frame_id": "fr3_link0",
        "path_topic": "/fr3_reference/cartesian_path",

        "start_x": "0.207",
        "start_y": "0.150",
        "start_z": "0.200",

        "goal_x": "0.207",
        "goal_y": "0.200",
        "goal_z": "0.200",

        "orientation_x": "1.0",
        "orientation_y": "0.0",
        "orientation_z": "0.0",
        "orientation_w": "0.0",

        "step_size": "0.005",

        # Arc parameters
        "radius": "0.05",
        "start_angle": "0.0",
        "end_angle": "1.5707963267948966",

        # Raster parameters
        "width": "0.10",
        "height": "0.04",
        "line_spacing": "0.01",
    }

    declarations = [
        DeclareLaunchArgument(name, default_value=value)
        for name, value in arguments.items()
    ]

    string_parameters = {
        "path_type", "frame_id", "path_topic"
    }

    parameters = {
        name: ParameterValue(
            LaunchConfiguration(name),
            value_type=str if name in string_parameters else float
        )
        for name in arguments
    }

    generator = Node(
        package="panda_reference_trajectories",
        executable="reference_generator",
        name="reference_generator",
        output="screen",
        parameters=[parameters]
    )

    return LaunchDescription(
        declarations + [generator]
    )
