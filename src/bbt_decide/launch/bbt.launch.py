from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config_file = LaunchConfiguration("config_file")
    own_team = LaunchConfiguration("own_team")
    data_source = LaunchConfiguration("data_source")
    tree_file = LaunchConfiguration("tree_file")
    referee_protocol = LaunchConfiguration("referee_protocol")
    nav_through_poses_action = LaunchConfiguration("nav_through_poses_action")
    attack_cmd_hz = LaunchConfiguration("attack_cmd_hz")
    require_match = LaunchConfiguration("require_match")
    summary_stale_ms = LaunchConfiguration("summary_stale_ms")
    common_parameters = [
        {"config_file": config_file},
        {"own_team": own_team},
        {"data_source": data_source},
        {"referee_protocol": referee_protocol},
    ]
    referee = Node(
        package="bbt_decide", executable="referee_executor_node",
        name="bbt_referee_executor", output="screen",
        parameters=[{"own_team": own_team}, {"data_source": data_source}],
    )
    aim = Node(
        package="bbt_decide", executable="aim_executor_node",
        name="bbt_aim_executor", output="screen",
        parameters=[
            {"data_source": data_source},
            {"attack_cmd_hz": ParameterValue(attack_cmd_hz, value_type=float)},
            {"require_match": ParameterValue(require_match, value_type=bool)},
            {"summary_stale_ms": ParameterValue(summary_stale_ms, value_type=float)},
        ],
    )
    navigation = Node(
        package="bbt_decide", executable="navigation_executor_node",
        name="bbt_navigation_executor", output="screen",
        parameters=common_parameters + [{"nav_through_poses_action": nav_through_poses_action}],
    )
    decision = Node(
        package="bbt_decide", executable="bbt_decide_node",
        name="bbt_decide", output="screen",
        parameters=common_parameters + [{"tree_file": tree_file}],
    )
    def shutdown_on_exit(node):
        def stop_stack(event, context):
            return [Shutdown(reason=f"{node.node_executable} exited with code {event.returncode}")]
        return RegisterEventHandler(OnProcessExit(target_action=node, on_exit=stop_stack))
    return LaunchDescription([
        DeclareLaunchArgument("config_file", description="decision.yaml path (required)"),
        DeclareLaunchArgument("own_team", description="red or blue (required)"),
        DeclareLaunchArgument("data_source", default_value="real", description="real or sim"),
        DeclareLaunchArgument("tree_file", default_value="", description="optional decision tree override"),
        DeclareLaunchArgument("referee_protocol", default_value="2027", description="2027 or legacy"),
        DeclareLaunchArgument("nav_through_poses_action", default_value="/navigate_through_poses",
                              description="Nav2 NavigateThroughPoses action name"),
        DeclareLaunchArgument("attack_cmd_hz", default_value="20.0",
                              description="C autonomous /sentry/attack_cmd rate in Hz"),
        DeclareLaunchArgument("require_match", default_value="true",
                              description="C fires only while referee game_progress is 4"),
        DeclareLaunchArgument("summary_stale_ms", default_value="2000.0",
                              description="C stops fire when referee summary is older than this"),
        referee, aim, navigation, decision,
        shutdown_on_exit(referee), shutdown_on_exit(aim),
        shutdown_on_exit(navigation), shutdown_on_exit(decision),
    ])
