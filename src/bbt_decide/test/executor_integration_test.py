#!/usr/bin/env python3
"""Integration test for independent A RefereeExecutor and C AimExecutor."""
import os
os.environ["ROS_DOMAIN_ID"] = "195"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import resource
import subprocess
import sys
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rm2027_interfaces.msg import (
    AimCommand,
    AimReceipt,
    RefereeIntent,
    RefereeResult,
    SentryCommand,
    SentryInfo,
)
from std_msgs.msg import Float64MultiArray, Int32MultiArray, String

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
rclpy.init()
node = rclpy.create_node("bbt_executor_integration_test")
executor = SingleThreadedExecutor()
executor.add_node(node)

results, commands, receipts, attack_commands = [], [], [], []
node.create_subscription(RefereeResult, "/referee/result", results.append, 20)
node.create_subscription(SentryCommand, "/referee/sentry_command", commands.append, 20)
node.create_subscription(AimReceipt, "/aim_executor/result", receipts.append, 20)
node.create_subscription(
    Int32MultiArray, "/sentry/attack_cmd", lambda msg: attack_commands.append(list(msg.data)), 20
)
summary_pub = node.create_publisher(Float64MultiArray, "/referee/summary", 10)
info_pub = node.create_publisher(SentryInfo, "/referee/sentry_info", 10)
intent_pub = node.create_publisher(RefereeIntent, "/referee/intent", 10)
aim_pub = node.create_publisher(AimCommand, "/aim_executor/intent", 10)
source_pub = node.create_publisher(String, "/sentry/data_source", 10)

summary = Float64MultiArray(data=[
    3.0, 400.0, 400.0, 200.0, 1000.0, 1000.0, 0.0, 1.0,
    100.0, 10000.0, 5000.0, 300.0, 0.0, 600.0,
])
info = SentryInfo()
info.exchanged_projectile_allowance = 100
info.remote_allowance_exchange_times = 3
info.remote_hp_exchange_times = 2
info.can_free_respawn = False
info.can_buy_respawn = False
info.respawn_cost_coin = 0
info.out_of_combat = True
info.team_allowance_exchangeable = 500
info.posture = 1


def pump(seconds, publish_states=True):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if publish_states:
            summary_pub.publish(summary)
            info_pub.publish(info)
        executor.spin_once(timeout_sec=0.02)


def wait_until(predicate, seconds, label):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        pump(0.05)
        if predicate():
            return
    raise AssertionError("timeout waiting for " + label)


def stop(proc):
    if proc is None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=3)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()


referee_proc = aim_proc = None
try:
    referee_proc = subprocess.Popen([
        sys.argv[1], "--ros-args", "-p", "own_team:=red", "-p", "data_source:=real"
    ])
    aim_proc = subprocess.Popen([
        sys.argv[2], "--ros-args", "-p", "data_source:=real",
        "-p", "attack_cmd_hz:=20.0", "-p", "require_match:=true",
        "-p", "summary_stale_ms:=200.0"
    ])
    wait_until(
        lambda: summary_pub.get_subscription_count() >= 1
        and info_pub.get_subscription_count() >= 1
        and intent_pub.get_subscription_count() >= 1
        and aim_pub.get_subscription_count() >= 1,
        5.0,
        "executor subscriptions",
    )

    # C does not fire before game_progress=4. Once active, it publishes an
    # autonomous-fire frame every timer period without waiting for B.
    assert not attack_commands, "C fired before the match gate opened"
    summary.data[0] = 4.0
    wait_until(lambda: [0, 0, 1, 1] in attack_commands, 1.0, "autonomous fire start")
    periodic_start = len(attack_commands)
    pump(0.4)
    assert len(attack_commands) >= periodic_start + 5, "C did not fire continuously at 20 Hz"
    assert all(data == [0, 0, 1, 1] for data in attack_commands)
    publishers = node.get_publishers_info_by_topic("/sentry/attack_cmd")
    assert {item.node_name for item in publishers} == {"bbt_aim_executor"}

    # A stale referee summary withdraws autonomous firing; refreshing game=4
    # starts it again on the next timer periods.
    pump(0.45, publish_states=False)
    assert attack_commands[-1] == [0, 0, 0, 0]
    stopped = len(attack_commands)
    pump(0.2, publish_states=False)
    assert len(attack_commands) == stopped
    pump(0.3)
    assert attack_commands[-1] == [0, 0, 1, 1]

    # Invalid rule intent is rejected inside A; the decision process never builds
    # SentryCommand or owns purchase retry/validation.
    invalid = RefereeIntent(request_id=11, operation=RefereeIntent.AMMO, amount=90)
    intent_pub.publish(invalid)
    wait_until(lambda: any(r.request_id == 11 for r in results), 1.0, "invalid rejection")
    assert next(r for r in results if r.request_id == 11).status == RefereeResult.REJECTED
    assert not [c for c in commands if c.remote_allowance_times > 3]

    accepted = RefereeIntent(request_id=12, operation=RefereeIntent.AMMO, amount=100)
    intent_pub.publish(accepted)
    wait_until(lambda: any(r.request_id == 12 for r in results), 1.0, "accept result")
    wait_until(
        lambda: any(c.remote_allowance_times == 4 and c.remote_hp_times == 2 for c in commands),
        1.0,
        "purchase command",
    )
    before_retry = len(commands)
    wait_until(lambda: len(commands) >= before_retry + 2, 1.2, "purchase retransmits")
    assert all(c.remote_allowance_times == 4 for c in commands[-3:])

    # Duplicate delivery is idempotent: accepted is replayed, but no second request
    # enters A and command counters do not jump.
    for _ in range(3):
        intent_pub.publish(accepted)
        pump(0.05)
    assert all(r.status == RefereeResult.ACCEPTED
               for r in results if r.request_id == 12)
    assert all(c.remote_allowance_times == 4 for c in commands)

    info.remote_allowance_exchange_times = 4
    info_pub.publish(info)
    summary_pub.publish(summary)
    wait_until(
        lambda: any(r.request_id == 12 and r.status == RefereeResult.COMPLETED for r in results),
        1.0,
        "purchase completion",
    )

    # B intents remain acknowledged for compatibility, but never gate the
    # autonomous-fire timer or alter its payload.
    fire_start = len(attack_commands)
    aim = AimCommand(request_id=21, target_type=2, target_id=1, fire=True, free_fire=False)
    aim_pub.publish(aim)
    wait_until(lambda: any(r.request_id == 21 for r in receipts), 1.0, "aim receipt")
    pump(0.25)
    assert len(attack_commands) >= fire_start + 4
    assert all(data == [0, 0, 1, 1] for data in attack_commands[fire_start:])
    receipt_count = sum(r.request_id == 21 for r in receipts)
    aim.target_id = 9
    aim_pub.publish(aim)
    pump(0.2)
    assert sum(r.request_id == 21 for r in receipts) == receipt_count

    # Even an explicit stop intent cannot disable C's autonomous-fire policy
    # while match/source safety remains valid.
    stop_command = AimCommand(request_id=22, target_type=0, target_id=0,
                              fire=False, free_fire=False)
    stop_start = len(attack_commands)
    aim_pub.publish(stop_command)
    pump(0.3)
    assert len(attack_commands) >= stop_start + 5
    assert all(data == [0, 0, 1, 1] for data in attack_commands[stop_start:])

    # A real deployment that sees a simulated source withdraws purchases and C's
    # retained attack authority. No purchase intent is accepted after the guard.
    revive_summary = Float64MultiArray(data=list(summary.data))
    revive_summary.data[1] = 0.0
    revive_summary.data[4] = 0.0
    summary = revive_summary
    info.can_free_respawn = True
    info.can_buy_respawn = False
    pump(0.2)
    revive = RefereeIntent(request_id=31, operation=RefereeIntent.REVIVE, amount=1)
    intent_pub.publish(revive)
    wait_until(lambda: any(r.request_id == 31 for r in results), 1.0, "revive result")
    revive_result = next(r for r in results if r.request_id == 31)
    assert revive_result.status == RefereeResult.ACCEPTED, revive_result
    wait_until(
        lambda: any(c.confirm_respawn for c in commands),
        1.0,
        "revive confirmation command",
    )

    wait_until(lambda: source_pub.get_subscription_count() >= 2, 2.0, "source guard subscribers")
    source_pub.publish(String(data="sim"))
    pump(0.3)
    assert any(r.request_id == 31 and r.status == RefereeResult.FAILED for r in results)
    assert not commands[-1].confirm_respawn and not commands[-1].confirm_buy_respawn
    result_count = len(results)
    intent_pub.publish(RefereeIntent(request_id=32, operation=RefereeIntent.REVIVE, amount=1))
    pump(0.3)
    assert any(r.request_id == 32 and r.status == RefereeResult.REJECTED
               for r in results[result_count:])
    attack_count = len(attack_commands)
    aim_pub.publish(AimCommand(request_id=33, target_type=2, target_id=1,
                               fire=True, free_fire=False))
    pump(0.3)
    assert attack_commands[-1] == [0, 0, 0, 0]
    stopped_count = len(attack_commands)
    pump(0.3)
    assert len(attack_commands) == stopped_count, "source guard must stop periodic fire"

    assert referee_proc.poll() is None and aim_proc.poll() is None
finally:
    executor.shutdown()
    node.destroy_node()
    stop(aim_proc)
    stop(referee_proc)
    rclpy.shutdown()

print("PASS: A purchase ownership; C continuous autonomous fire, match/source gates, and sole publisher")
