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
    ("/referee/state", 1, 2),
    ("/referee/intent", 1, 1),
    ("/referee/result", 1, 1),
    ("/aim_executor/intent", 1, 1),
    ("/navigation_executor/phase", 1, 1),
)


def _read_red_blue_calibration(maps_path: Path, map_type: str) -> bool | None:
    if not maps_path.is_file():
        return None
    text = maps_path.read_text(encoding="utf-8")
    try:
        import yaml  # type: ignore

        data = yaml.safe_load(text) or {}
        maps = data.get("maps")
        if isinstance(maps, dict) and isinstance(maps.get(map_type), dict):
            cal = maps[map_type].get("calibration")
            if isinstance(cal, dict) and isinstance(cal.get("enable_red_blue_calibration"), bool):
                return cal["enable_red_blue_calibration"]
        return None
    except ModuleNotFoundError:
        pass

    # 无 PyYAML 环境下的轻量回退解析：按缩进定位 maps.<map_type>.calibration.enable_red_blue_calibration
    maps_indent = map_indent = cal_indent = None
    for raw in text.splitlines():
        stripped = raw.split("#", 1)[0].rstrip()
        if not stripped.strip():
            continue
        indent = len(raw) - len(raw.lstrip(" "))
        content = stripped.strip()
        if maps_indent is None:
            if content == "maps:":
                maps_indent = indent
            continue
        if indent <= maps_indent:
            break
        if map_indent is None:
            if content == f"{map_type}:":
                map_indent = indent
            continue
        if indent <= map_indent:
            if content == f"{map_type}:":
                map_indent = indent
                cal_indent = None
            else:
                map_indent = None
                cal_indent = None
            continue
        if cal_indent is None:
            if content == "calibration:":
                cal_indent = indent
            continue
        if indent <= cal_indent:
            cal_indent = indent if content == "calibration:" else None
            continue
        if content.startswith("enable_red_blue_calibration:"):
            val = content.split(":", 1)[1].strip().lower()
            if val == "true":
                return True
            if val == "false":
                return False
            return None
    return None


def node_path(name: str, install_root: Path | None = None) -> Path:
    if name not in NODE_NAMES:
        raise ValueError(f"unknown BBT executable: {name}")
    return (install_root or ROOT / "install") / "bbt_decide" / "lib" / "bbt_decide" / name


def node_commands(map_type: str = "UC", enable_tunnel: bool = True,
                  own_team: str = "red",
                  enable_red_blue_calibration: bool | None = None,
                  maps_file: Path | None = None,
                  params_file: Path | None = None,
                  tree_file: Path | None = None,
                  install_root: Path | None = None,
                  executables: Mapping[str, Path] | None = None) -> dict[str, list[str]]:
    """Return A, C, B, D argv lists in dependency-start order."""
    if map_type not in ("UC", "UL", "unofficial_mystery"):
        raise ValueError("map_type must be UC, UL or unofficial_mystery")
    if own_team not in ("red", "blue"):
        raise ValueError("own_team must be red or blue")
    if enable_red_blue_calibration is None:
        resolved_maps = maps_file if maps_file is not None else (ROOT / "src/bbt_decide/config/maps.yaml")
        parsed = _read_red_blue_calibration(resolved_maps, map_type)
        enable_red_blue_calibration = parsed if parsed is not None else (map_type != "unofficial_mystery")

    common_map = [
        "-p", f"map_type:={map_type}",
        "-p", f"enable_tunnel:={'true' if enable_tunnel else 'false'}",
    ]
    if maps_file is not None:
        common_map.extend(["-p", f"maps_file:={maps_file}"])

    executable = lambda name: Path(executables[name]) if executables is not None else node_path(name, install_root)
    d_cmd = [str(executable("bbt_decide_node")), "--ros-args", *common_map]
    if params_file is not None:
        d_cmd.extend(["-p", f"params_file:={params_file}"])
    if tree_file is not None:
        d_cmd.extend(["-p", f"tree_file:={tree_file}"])

    return {
        "referee_executor_node": [
            str(executable("referee_executor_node")), "--ros-args",
            "-p", f"own_team:={own_team}",
            "-p", f"enable_red_blue_calibration:={'true' if enable_red_blue_calibration else 'false'}",
        ],
        "aim_executor_node": [
            str(executable("aim_executor_node")),
        ],
        "navigation_executor_node": [
            str(executable("navigation_executor_node")), "--ros-args", *common_map,
        ],
        "bbt_decide_node": d_cmd,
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


def start_bbt(map_type: str = "UC", enable_tunnel: bool = True,
              own_team: str = "red",
              enable_red_blue_calibration: bool | None = None,
              log_dir: Path | None = None,
              maps_file: Path | None = None,
              params_file: Path | None = None,
              tree_file: Path | None = None,
              install_root: Path | None = None,
              env: Mapping[str, str] | None = None,
              executables: Mapping[str, Path] | None = None,
              startup_timeout: float = 8.0) -> BBTProcesses:
    commands = node_commands(map_type, enable_tunnel, own_team,
                             enable_red_blue_calibration,
                             maps_file, params_file, tree_file, install_root, executables)
    if log_dir is None:
        log_dir = ROOT / "runs" / "bbt_logs"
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
