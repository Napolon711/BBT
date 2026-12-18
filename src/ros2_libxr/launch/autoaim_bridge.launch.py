from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def _make_autoaim_bridge_node(context):
    params = [LaunchConfiguration('config').perform(context)]
    overrides = {}
    for key in ('bind_port', 'peer_port'):
        val = LaunchConfiguration(key).perform(context).strip()
        if val:
            overrides[key] = int(val)
    if overrides:
        params.append(overrides)
    return [
        Node(
            package='ros2_libxr',
            executable='autoaim_bridge_node',
            name='autoaim_bridge',
            output='screen',
            parameters=params,
        )
    ]


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('ros2_libxr'), 'config', 'autoaim_bridge.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config),
        DeclareLaunchArgument('bind_port', default_value=''),
        DeclareLaunchArgument('peer_port', default_value=''),
        OpaqueFunction(function=_make_autoaim_bridge_node),
    ])
