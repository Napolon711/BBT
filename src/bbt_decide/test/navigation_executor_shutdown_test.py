#!/usr/bin/env python3
"""SIGTERM must terminate an accepted NavigationTarget goal before ROS shutdown."""
import os
os.environ["ROS_DOMAIN_ID"] = "193"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import resource
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rm2027_interfaces.action import NavigationTarget

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / "src/bbt_decide/config/decision.yaml"


def spin_until(executor, predicate, timeout, description):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and not predicate():
        executor.spin_once(timeout_sec=0.05)
    assert predicate(), "timeout waiting for " + description


def main():
    rclpy.init()
    node = rclpy.create_node("navigation_executor_shutdown_test")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    client = ActionClient(node, NavigationTarget, "/navigation_executor/navigate")
    process = None

    try:
        with tempfile.TemporaryDirectory(prefix="bbt-action-shutdown-") as temp:
            log_path = Path(temp) / "navigation_executor.log"
            with log_path.open("w+") as log:
                process = subprocess.Popen([
                    sys.argv[1], "--ros-args",
                    "-p", f"config_file:={CONFIG}",
                    "-p", "own_team:=red",
                    "-p", "data_source:=sim",
                ], stdout=log, stderr=subprocess.STDOUT, env=os.environ.copy())

                spin_until(executor, lambda: client.wait_for_server(timeout_sec=0.0),
                           5.0, "navigation action server")
                request = NavigationTarget.Goal(target_point_id=30, route_point_ids=[])
                response_future = client.send_goal_async(request)
                spin_until(executor, response_future.done, 3.0, "accepted goal response")
                goal_handle = response_future.result()
                assert goal_handle is not None and goal_handle.accepted, "goal was not accepted"
                result_future = goal_handle.get_result_async()

                process.send_signal(signal.SIGTERM)
                spin_until(executor,
                           lambda: process.poll() is not None and result_future.done(),
                           5.0, "goal abort and clean process exit")
                process.wait(timeout=1.0)
                result = result_future.result()
                assert result.status == GoalStatus.STATUS_ABORTED, result.status
                assert process.returncode == 0, process.returncode

            log_text = log_path.read_text(errors="replace")
            assert "Asked to publish result for goal that does not exist" not in log_text
            assert "terminate called after throwing" not in log_text
    finally:
        client.destroy()
        executor.shutdown()
        node.destroy_node()
        if process is not None and process.poll() is None:
            process.kill()
            process.wait()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
    print("PASS: SIGTERM aborts active navigation goal before ROS shutdown")
