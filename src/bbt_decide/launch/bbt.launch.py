import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    map_type = LaunchConfiguration("map_type")
    enable_tunnel = LaunchConfiguration("enable_tunnel")
    own_team = LaunchConfiguration("own_team")
    maps_file = LaunchConfiguration("maps_file")
    params_file = LaunchConfiguration("params_file")
    nav_to_pose_action = LaunchConfiguration("nav_to_pose_action")
    nav_through_poses_action = LaunchConfiguration("nav_through_poses_action")

    map_parameters = [
        {"map_type": map_type},
        {"enable_tunnel": ParameterValue(enable_tunnel, value_type=bool)},
        {"maps_file": maps_file},
    ]

    def shutdown_on_exit(node):
        def stop_stack(event, context):
            return [Shutdown(reason=f"{node.node_executable} exited with code {event.returncode}")]

        return RegisterEventHandler(OnProcessExit(target_action=node, on_exit=stop_stack))

    def launch_referee(context):
        selected_map = map_type.perform(context)
        maps_path = maps_file.perform(context)
        if not maps_path:
            maps_path = os.path.join(get_package_share_directory("bbt_decide"), "config", "maps.yaml")
        with open(maps_path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        maps = data.get("maps")
        if not isinstance(maps, dict) or selected_map not in maps:
            raise RuntimeError(f"maps.yaml 中找不到地图 {selected_map!r}")
        cal = maps[selected_map].get("calibration")
        if not isinstance(cal, dict) or "enable_red_blue_calibration" not in cal:
            raise RuntimeError(f"地图 {selected_map!r} 缺少 calibration.enable_red_blue_calibration")
        rb_cal = cal["enable_red_blue_calibration"]
        if not isinstance(rb_cal, bool):
            raise RuntimeError(f"地图 {selected_map!r} 的 enable_red_blue_calibration 必须是布尔值")

        referee = Node(
            package="bbt_decide",
            executable="referee_executor_node",
            name="referee_executor",
            output="screen",
            parameters=[
                {"own_team": own_team},
                {"enable_red_blue_calibration": rb_cal},
            ],
        )
        return [referee, shutdown_on_exit(referee)]

    aim = Node(
        package="bbt_decide",
        executable="aim_executor_node",
        name="aim_executor",
        output="screen",
    )
    autoaim_bridge_config = os.path.join(
        get_package_share_directory("ros2_libxr"), "config", "autoaim_bridge.yaml")
    autoaim_bridge = Node(
        package="ros2_libxr",
        executable="autoaim_bridge_node",
        name="autoaim_bridge",
        output="screen",
        parameters=[autoaim_bridge_config],
    )
    navigation = Node(
        package="bbt_decide",
        executable="navigation_executor_node",
        name="navigation_executor",
        output="screen",
        parameters=map_parameters
        + [
            {"nav_to_pose_action": nav_to_pose_action},
            {"nav_through_poses_action": nav_through_poses_action},
        ],
    )
    decision = Node(
        package="bbt_decide",
        executable="bbt_decide_node",
        name="bbt_decide",
        output="screen",
        parameters=map_parameters + [{"params_file": params_file}],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("map_type", description="UC | UL | unofficial_mystery (required)"),
            DeclareLaunchArgument("enable_tunnel", description="true | false (required)"),
            DeclareLaunchArgument("own_team", description="red or blue (required)"),
            DeclareLaunchArgument("maps_file", default_value="", description="optional maps.yaml override"),
            DeclareLaunchArgument("params_file", default_value="", description="optional decision_params.yaml override"),
            DeclareLaunchArgument("nav_to_pose_action", default_value="/navigate_to_pose",
                                  description="Nav2 NavigateToPose action name"),
            DeclareLaunchArgument("nav_through_poses_action", default_value="/navigate_through_poses",
                                  description="Nav2 NavigateThroughPoses action name"),
            OpaqueFunction(function=launch_referee),
            aim,
            autoaim_bridge,
            navigation,
            decision,
            shutdown_on_exit(aim),
            shutdown_on_exit(autoaim_bridge),
            shutdown_on_exit(navigation),
            shutdown_on_exit(decision),
        ]
    )
