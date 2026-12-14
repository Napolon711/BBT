from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def _make_bridge_node(context):
    params = [LaunchConfiguration('config').perform(context)]
    port_override = LaunchConfiguration('port').perform(context).strip()
    if port_override:
        params.append({'port': port_override})
    return [
        Node(
            package='ros2_libxr',
            executable='ros2_libxr_node',
            name='ros2_libxr_bridge',
            output='screen',
            parameters=params,
        )
    ]


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('ros2_libxr'), 'config', 'bridge.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'port',
            default_value='',
            description='可选：覆盖配置文件中的串口设备；留空时使用 config 文件中的 port',
        ),
        DeclareLaunchArgument('config', default_value=default_config),
        OpaqueFunction(function=_make_bridge_node),
    ])
