#!/usr/bin/env python3
"""Start, readiness-check and stop the four-process BBT production stack."""
from __future__ import annotations

import os
from pathlib import Path
import re
import signal
import subprocess
import time
from typing import Mapping

ROOT = Path(__file__).resolve().parents[1]
NODE_NAMES = ("referee_executor_node", "aim_executor_node",
              "navigation_executor_node", "bbt_decide_node")
ROS_NODE_NAMES = {
    "referee_executor_node": "/bbt_referee_executor",
    "aim_executor_node": "/bbt_aim_executor",
    "navigation_executor_node": "/bbt_navigation_executor",
    "bbt_decide_node": "/bbt_decide",
}
READY_TOPICS = (
    ("/referee/intent", 1, 1),
    ("/referee/result", 1, 1),
    ("/aim_executor/intent", 1, 1),
    ("/aim_executor/result", 1, 1),
    ("/navigation_executor/status", 1, 1),
)


def node_path(name: str, install_root: Path | None = None) -> Path:
    if name not in NODE_NAMES:
        raise ValueError(f"unknown BBT executable: {name}")
    return (install_root or ROOT / "install") / "bbt_decide" / "lib" / "bbt_decide" / name


def node_commands(config_file: Path, own_team: str, data_source: str,
                  tree_file: Path | None = None,
                  install_root: Path | None = None,
                  executables: Mapping[str, Path] | None = None) -> dict[str, list[str]]:
    """Return A, C, B, D argv lists in dependency-start order."""
    if own_team not in ("red", "blue"):
        raise ValueError("own_team must be red or blue")
    if data_source not in ("real", "sim"):
        raise ValueError("data_source must be real or sim")
    common = [
        "-p", f"config_file:={config_file}", "-p", f"own_team:={own_team}",
        "-p", f"data_source:={data_source}", "-p", "referee_protocol:='2027'",
    ]
    executable = lambda name: Path(executables[name]) if executables is not None else node_path(name, install_root)
    command = [str(executable("bbt_decide_node")), "--ros-args", *common]
    if tree_file is not None:
        command.extend(["-p", f"tree_file:={tree_file}"])
    return {
        "referee_executor_node": [
            str(executable("referee_executor_node")), "--ros-args",
            "-p", f"own_team:={own_team}", "-p", f"data_source:={data_source}",
        ],
        "aim_executor_node": [
            str(executable("aim_executor_node")), "--ros-args",
            "-p", f"data_source:={data_source}",
        ],
        "navigation_executor_node": [
            str(executable("navigation_executor_node")), "--ros-args", *common,
        ],
        "bbt_decide_node": command,
    }


class BBTProcesses(dict[str, subprocess.Popen]):
    def __init__(self, log_dir: Path):
        super().__init__()
        self.log_dir = log_dir
        self.streams = {}


def _ros_command(args: list[str], env: Mapping[str, str], timeout: float) -> str:
    result = subprocess.run(args, env=dict(env), stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, timeout=timeout, check=False)
    return result.stdout


def wait_for_node(processes: BBTProcesses, executable: str, seconds: float,
                  env: Mapping[str, str] | None = None) -> None:
    expected = ROS_NODE_NAMES[executable]
    deadline = time.monotonic() + seconds
    last_output = ""
    while time.monotonic() < deadline:
        failed = failed_process(processes)
        if failed is not None:
            raise RuntimeError(f"BBT {failed[0]} exited with {failed[1]} during startup\n"
                               + read_process_logs(processes))
        try:
            last_output = _ros_command(["ros2", "node", "list"], env or os.environ, 1.0)
        except subprocess.TimeoutExpired as error:
            last_output = str(error)
        if expected in last_output.splitlines():
            return
        time.sleep(0.1)
    raise TimeoutError(f"ROS node {expected} was not ready in {seconds:.1f}s\n{last_output}")


def _topic_counts(topic: str, env: Mapping[str, str]) -> tuple[int, int]:
    output = _ros_command(["ros2", "topic", "info", topic], env, 1.0)
    published = re.search(r"Publisher count:\s*(\d+)", output)
    subscribed = re.search(r"Subscription count:\s*(\d+)", output)
    return (int(published.group(1)) if published else 0,
            int(subscribed.group(1)) if subscribed else 0)


def wait_for_endpoints(processes: BBTProcesses, seconds: float,
                       env: Mapping[str, str] | None = None) -> None:
    shared_env = env or os.environ
    deadline = time.monotonic() + seconds
    pending = set(READY_TOPICS)
    while time.monotonic() < deadline:
        failed = failed_process(processes)
        if failed is not None:
            raise RuntimeError(f"BBT {failed[0]} exited with {failed[1]} during discovery\n"
                               + read_process_logs(processes))
        for requirement in tuple(pending):
            topic, publishers, subscribers = requirement
            try:
                found = _topic_counts(topic, shared_env)
            except subprocess.TimeoutExpired:
                continue
            if found[0] >= publishers and found[1] >= subscribers:
                pending.remove(requirement)
        if not pending:
            return
        time.sleep(0.1)
    details = ", ".join(topic for topic, _, _ in pending)
    raise TimeoutError(f"BBT topic endpoints were not ready in {seconds:.1f}s: {details}")


def start_bbt(config_file: Path, own_team: str, data_source: str, log_dir: Path,
              tree_file: Path | None = None, install_root: Path | None = None,
              env: Mapping[str, str] | None = None,
              executables: Mapping[str, Path] | None = None,
              startup_timeout: float = 8.0) -> BBTProcesses:
    commands = node_commands(config_file, own_team, data_source, tree_file, install_root, executables)
    log_dir.mkdir(parents=True, exist_ok=True)
    processes = BBTProcesses(log_dir)
    child_env = dict(os.environ if env is None else env)
    try:
        for name in NODE_NAMES:
            stream = (log_dir / f"{name}.log").open("w+")
            processes.streams[name] = stream
            processes[name] = subprocess.Popen(
                commands[name], stdout=stream, stderr=stream, env=child_env,
                start_new_session=True,
            )
            wait_for_node(processes, name, startup_timeout, child_env)
        wait_for_endpoints(processes, startup_timeout, child_env)
    except Exception:
        stop_bbt(processes)
        raise
    return processes


def failed_process(processes: Mapping[str, subprocess.Popen]) -> tuple[str, int] | None:
    for name, process in processes.items():
        code = process.poll()
        if code is not None:
            return name, code
    return None


def read_process_logs(processes: Mapping[str, subprocess.Popen]) -> str:
    streams = getattr(processes, "streams", {})
    chunks = []
    for name, process in processes.items():
        stream = streams.get(name)
        if stream is None:
            continue
        try:
            stream.flush()
            position = stream.tell()
            stream.seek(0)
            chunks.append(f"--- {name}.log ---\n{stream.read()}")
            stream.seek(position)
        except (OSError, ValueError):
            continue
    return "\n".join(chunks)


def stop_bbt(processes: Mapping[str, subprocess.Popen], timeout: float = 4.0) -> None:
    # Every child starts in its own session. Signal the group too, so executor
    # wrappers cannot leave descendants holding ROS or a serial device.
    for process in reversed(list(processes.values())):
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    for process in reversed(list(processes.values())):
        if process.poll() is not None:
            continue
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            pass
    for process in reversed(list(processes.values())):
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        if process.poll() is None:
            process.wait()
    for stream in getattr(processes, "streams", {}).values():
        stream.close()
