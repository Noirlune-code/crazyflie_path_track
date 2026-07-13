import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('cf_control'),
        'config',
        'network_params.yaml'
    )

    network_params_arg = DeclareLaunchArgument(
        'network_params_file',
        default_value=default_config,
        description='Full path to the network parameters YAML file'
    )

    takeoff_height_arg = DeclareLaunchArgument(
        'takeoff_height',
        default_value='0.5',
        description='Height for the drone to take off to'
    )

    mocap_node = Node(
        package='cf_control',
        executable='mocap_receiver',
        name='mocap_receiver_node',
        output='screen',
        parameters=[LaunchConfiguration('network_params_file')]
    )

    drone_driver_node = Node(
        package='cf_control',
        executable='drone_driver',
        name='drone_driver_node',
        output='screen',
        parameters=[
            LaunchConfiguration('network_params_file'),
            {'takeoff_height': LaunchConfiguration('takeoff_height')}
        ]
    )

    return LaunchDescription([
        network_params_arg,
        takeoff_height_arg,
        mocap_node,
        drone_driver_node
    ])
