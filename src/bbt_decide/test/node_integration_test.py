#!/usr/bin/env python3
"""Whole BBT node, isolated DDS; no physical serial port or robot."""
import json
import os
os.environ['ROS_DOMAIN_ID'] = '196'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
import resource
import subprocess
import sys
import tempfile
import time
from pathlib import Path
import yaml
import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray, Int32, Int32MultiArray, String
from rm2027_interfaces.msg import AimCommand, RefereeIntent, RobotStatus, SentryCommand, SentryInfo

repo = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(repo / "tools"))
from bbt_processes import failed_process, read_process_logs, start_bbt, stop_bbt

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
rclpy.init()
node = rclpy.create_node('bbt_node_test')
goals, traces = [], []
referee_intents, purchase_commands = [], []
aim_intents, attack_commands = [], []
node.create_subscription(PoseStamped, '/goal_pose', goals.append, 10)
node.create_subscription(String, '/sentry/decision_trace', lambda m: traces.append(json.loads(m.data)), 10)
node.create_subscription(RefereeIntent, '/referee/intent', referee_intents.append, 20)
node.create_subscription(SentryCommand, '/referee/sentry_command', purchase_commands.append, 20)
node.create_subscription(AimCommand, '/aim_executor/intent', aim_intents.append, 20)
node.create_subscription(Int32MultiArray, '/sentry/attack_cmd',
                         lambda msg: attack_commands.append(list(msg.data)), 20)
refpub = node.create_publisher(Float64MultiArray, '/referee/summary', 10)
infopub = node.create_publisher(SentryInfo, '/referee/sentry_info', 10)
navstatuspub = node.create_publisher(Int32, '/nav_status', 10)
intentpub = node.create_publisher(RefereeIntent, '/referee/intent', 10)
idpub = node.create_publisher(RobotStatus, '/referee/robot_status', 10)
odompub = node.create_publisher(Odometry, '/odom', 10)
foldpub = node.create_publisher(Int32, '/gimbal_fold_state', 10)
sourcepub = node.create_publisher(String, '/sentry/data_source', 10)
parameter_client = AsyncParameterClient(node, '/bbt_decide')
root = Path(__file__).resolve().parents[1]
ref = Float64MultiArray(data=[4., 400., 400., 20., 1000., 1000., 0., 1., 300., 100., 10000., 0., 0., 1000.])
info = SentryInfo()
info.exchanged_projectile_allowance = 100
info.remote_allowance_exchange_times = 3
info.remote_hp_exchange_times = 2
info.out_of_combat = True
info.team_allowance_exchangeable = 500
info.posture = 1
odom = Odometry()
odom.pose.pose.orientation.w = 1.
reported_id = None


# Ordinary navigation deliberately has no planner/controller Action substitute.

def pump(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        refpub.publish(ref)
        infopub.publish(info)
        if reported_id is not None:
            idpub.publish(RobotStatus(robot_id=reported_id))
        odompub.publish(odom)
        foldpub.publish(Int32(data=4))
        if goals:
            navstatuspub.publish(Int32(data=2))
        rclpy.spin_once(node, timeout_sec=.03)


def stop(proc):
    proc.terminate()
    try:
        proc.wait(timeout=3)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()


processes = {}
with tempfile.TemporaryDirectory(prefix='bbt-node-test-') as tmp:
    config = Path(tmp) / 'decision.yaml'
    source = yaml.safe_load((root / 'config/decision.yaml').read_text())
    source['geometry_reference'] = 'red'
    source['field_to_map'] = dict(enabled=True, dx=0., dy=0., dyaw_deg=0.)
    config.write_text(yaml.safe_dump(source))
    base_args = [sys.argv[1], '--ros-args', '-p', f'config_file:={config}',
                 '-p', f'tree_file:={root}/trees/main.xml']
    for invalid in ('', 'auto', 'green'):
        args = base_args + (['-p', 'own_team:=' + invalid] if invalid else [])
        result = subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                timeout=3, text=True)
        assert result.returncode != 0 and 'own_team' in result.stdout, result.stdout
    home = next(p for p in source['points'] if p['zone'] == 'home')
    for own_team in ('red', 'blue'):
        expected = (home['x'], home['y']) if own_team == 'red' else (28. - home['x'], 15. - home['y'])
        odom.pose.pose.position.x, odom.pose.pose.position.y = expected[0] + .7, expected[1]
        reported_id = None
        goals.clear()
        traces.clear()
        referee_intents.clear()
        purchase_commands.clear()
        aim_intents.clear()
        attack_commands.clear()
        with open(Path(tmp) / f'{own_team}.log', 'w+') as log:
            def start():
                global processes
                executables = dict(zip(
                    ("referee_executor_node", "aim_executor_node",
                     "navigation_executor_node", "bbt_decide_node"),
                    (sys.argv[3], sys.argv[4], sys.argv[2], sys.argv[1])))
                processes = start_bbt(
                    config, own_team, "real", Path(tmp) / f"{own_team}_process_logs",
                    tree_file=root / "trees/main.xml", executables=executables)
                log_dir = Path(tmp) / f"{own_team}_process_logs"
                assert {path.name for path in log_dir.glob("*.log")} == {
                    f"{name}.log" for name in processes}
                return processes["bbt_decide_node"]
            try:
                source['field_to_map']['enabled'] = False
                source['require_map_alignment'] = True
                config.write_text(yaml.safe_dump(source))
                proc = start()
                pump(.7)
                failed = failed_process(processes)
                if failed is not None:
                    log.seek(0)
                    raise AssertionError(f'node failed during calibration: {failed}\n' + read_process_logs(processes))
                if goals:
                    log.seek(0)
                    raise AssertionError(f'uncalibrated real configuration emitted goals: '
                                         f'{[(g.pose.position.x, g.pose.position.y) for g in goals]}\n' + read_process_logs(processes))
                stop_bbt(processes); processes = {}; proc = None
                source['field_to_map']['enabled'] = True
                config.write_text(yaml.safe_dump(source))
                proc = start()
                for _ in range(30):
                    pump(.1)
                    ready = goals and traces and traces[-1].get('own_team') == own_team and traces[-1].get('match_running')
                    if ready or failed_process(processes) is not None:
                        break
                if failed_process(processes) is not None:
                    log.seek(0)
                    raise AssertionError(read_process_logs(processes))
                if not goals:
                    log.seek(0)
                    raise AssertionError('manually configured team must navigate without referee identity\n' + read_process_logs(processes))
                assert abs(goals[-1].pose.position.x - expected[0]) < 1e-6
                assert abs(goals[-1].pose.position.y - expected[1]) < 1e-6
                assert traces and traces[-1]['source'] == 'fallback' and traces[-1]['own_team'] == own_team
                assert traces[-1]['match_running']
                for _ in range(30):
                    if referee_intents and aim_intents and attack_commands:
                        break
                    pump(.1)
                assert referee_intents, 'decision did not emit purchase intent'
                if not purchase_commands:
                    # The first D intent may race A's first referee-summary update.
                    # Inject one valid post-ready intent to test A routing/ownership
                    # without turning startup ordering into purchase semantics.
                    intentpub.publish(RefereeIntent(
                        request_id=9000 if own_team == 'red' else 9001,
                        operation=RefereeIntent.AMMO, amount=100))
                    for _ in range(20):
                        if purchase_commands:
                            break
                        pump(.1)
                assert purchase_commands, 'A did not emit SentryCommand'
                assert aim_intents, 'B did not emit attack intent'
                assert attack_commands, 'C did not emit legacy attack command'
                assert [0, 0, 1, 1] in attack_commands
                def wait_publishers(topic, expected):
                    owners = set()
                    for _ in range(20):
                        owners = {item.node_name for item in node.get_publishers_info_by_topic(topic)}
                        if owners == expected:
                            return
                        pump(.1)
                    raise AssertionError(f'{topic} publishers {owners}, expected {expected}')

                wait_publishers('/referee/sentry_command', {'bbt_referee_executor'})
                wait_publishers('/sentry/attack_cmd', {'bbt_aim_executor'})
                assert parameter_client.wait_for_services(timeout_sec=1.)
                change = parameter_client.set_parameters([
                    Parameter('own_team', value='blue' if own_team == 'red' else 'red')])
                pump(.1)
                assert change.done() and not change.result().results[0].successful, 'own_team is fixed until restart'
                count = len(goals)
                for reported_id in ((107 if own_team == 'red' else 7), 0, (7 if own_team == 'red' else 107)):
                    pump(.2)
                    assert len(goals) == count, 'referee ID must not override or veto the manual team'
                reported_id = None
                pump(.2)
                assert len(goals) == count
                sourcepub.publish(String(data='sim'))
                pump(.2)
                count = len(goals)
                pump(.3)
                assert len(goals) == count, 'later summaries must not clear the source guard'
            finally:
                stop_bbt(processes)
                processes = {}
                proc = None
node.destroy_node()
rclpy.shutdown()
print('PASS: four-process stack, immutable red/blue, A/C output ownership, calibration gate and source guard')
