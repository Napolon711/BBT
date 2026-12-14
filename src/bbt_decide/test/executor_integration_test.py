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
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rm2027_interfaces.msg import (
    AimCommand,
    AimReceipt,
    RefereeIntent,
    RefereeResult,
    RefereeState,
    RefereeSummary,
    SentryCommand,
)

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
rclpy.init()
node = rclpy.create_node("bbt_executor_integration_test")
executor = SingleThreadedExecutor()
executor.add_node(node)

aim_qos = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)

states, results, commands = [], [], []
aim_commands, aim_results = [], []

node.create_subscription(RefereeState, "/referee/state", states.append, 10)
node.create_subscription(RefereeResult, "/referee/result", results.append, 20)
node.create_subscription(SentryCommand, "/ref_tx", commands.append, 20)
node.create_subscription(AimCommand, "/aim_executor/command", aim_commands.append, aim_qos)
node.create_subscription(AimReceipt, "/aim_executor/result", aim_results.append, aim_qos)

summary_pub = node.create_publisher(RefereeSummary, "/referee/summary", 1)
intent_pub = node.create_publisher(RefereeIntent, "/referee/intent", 10)
aim_intent_pub = node.create_publisher(AimCommand, "/aim_executor/intent", aim_qos)
aim_receipt_pub = node.create_publisher(AimReceipt, "/aim_executor/receipt", aim_qos)


def make_summary():
    s = RefereeSummary()
    s.referee_alive = True
    s.game_progress = 4
    s.remain_hp = 400
    s.max_hp = 400
    s.exchanged_bullet_num = 100
    s.exchanged_bullet_times = 1
    s.exchanged_blood_times = 2
    s.current_state = 3
    s.posture_strengthened = False
    s.out_of_combat = True
    s.team_allowance_left = 500
    s.bullet_17_remain = 200
    s.remaining_gold_coin = 500
    s.outpost_r_hp = 1500
    s.outpost_b_hp = 1400
    s.outpost_r_control = 0
    s.outpost_b_control = 2
    return s


def spin(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.02)


def wait_until(predicate, seconds, label):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.02)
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
    # A 参数校验：缺失 own_team 必须拒绝启动
    bad = subprocess.run([sys.argv[1]], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=3)
    assert bad.returncode != 0, "A must fail without own_team"

    referee_proc = subprocess.Popen([
        sys.argv[1], "--ros-args", "-p", "own_team:=blue", "-p", "enable_red_blue_calibration:=true"
    ])
    aim_proc = subprocess.Popen([sys.argv[2]])

    wait_until(
        lambda: summary_pub.get_subscription_count() >= 1
        and intent_pub.get_subscription_count() >= 1
        and aim_intent_pub.get_subscription_count() >= 1
        and aim_receipt_pub.get_subscription_count() >= 1,
        5.0,
        "executor subscriptions",
    )

    # 1. A 投影 /referee/state：蓝方换边 + 原始 (0,0) 无操作手目标判定
    summary = make_summary()
    summary.map_target_x = 0.0
    summary.map_target_y = 0.0
    summary.heavy_x = 4.0
    summary.heavy_y = 5.0
    summary_pub.publish(summary)
    wait_until(lambda: len(states) >= 1, 2.0, "blue state projection")
    st = states[-1]
    assert not st.has_operator_target
    assert st.outpost_own_hp == 1400 and st.outpost_enemy_hp == 1500
    assert st.outpost_own_control == 2 and st.outpost_enemy_control == 0
    assert abs(st.heavy_x - 24.0) < 1e-4 and abs(st.heavy_y - 10.0) < 1e-4

    # 有效操作手目标在蓝方转换为 (28-x, 15-y)
    summary.map_target_x = 28.0
    summary.map_target_y = 15.0
    summary_pub.publish(summary)
    wait_until(lambda: len(states) >= 2, 2.0, "blue operator target projection")
    assert states[-1].has_operator_target
    assert abs(states[-1].operator_target_x - 0.0) < 1e-4
    assert abs(states[-1].operator_target_y - 0.0) < 1e-4

    # 2. A 三槽与 LOCAL_AMMO / REMOTE_AMMO / POSTURE
    req_local = RefereeIntent(request_id=101, operation=RefereeIntent.LOCAL_AMMO, ammo_amount=50)
    intent_pub.publish(req_local)
    wait_until(lambda: any(c.buy_bullet_num == 150 for c in commands), 2.0, "LOCAL_AMMO /ref_tx")
    summary.exchanged_bullet_num = 150
    summary_pub.publish(summary)
    wait_until(
        lambda: any(r.request_id == 101 and r.status == RefereeResult.SUCCEEDED for r in results),
        2.0,
        "LOCAL_AMMO SUCCEEDED",
    )

    # POSTURE 与 REMOTE_AMMO，同时验证 1.1s 超时 FAILED
    req_posture = RefereeIntent(
        request_id=102, operation=RefereeIntent.POSTURE,
        posture=RefereeIntent.DEFENCE, strengthened=True,
    )
    req_remote = RefereeIntent(request_id=103, operation=RefereeIntent.REMOTE_AMMO)
    intent_pub.publish(req_posture)
    intent_pub.publish(req_remote)
    wait_until(
        lambda: any(c.state == 5 and c.remote_buy_bullet_times == 2 for c in commands),
        2.0,
        "POSTURE + REMOTE_AMMO /ref_tx",
    )
    summary.current_state = 2
    summary.posture_strengthened = True
    summary_pub.publish(summary)
    wait_until(
        lambda: any(r.request_id == 102 and r.status == RefereeResult.SUCCEEDED for r in results),
        2.0,
        "POSTURE SUCCEEDED",
    )
    # 超过 1.1s 窗口后 REMOTE_AMMO 判 FAILED
    wait_until(
        lambda: any(r.request_id == 103 and r.status == RefereeResult.FAILED for r in results),
        2.5,
        "REMOTE_AMMO timeout FAILED",
    )

    # 非比赛阶段清零停发 /ref_tx，但仍转发 /referee/state
    req_timeout_check = RefereeIntent(request_id=104, operation=RefereeIntent.REMOTE_HP)
    intent_pub.publish(req_timeout_check)
    summary.game_progress = 5
    summary_pub.publish(summary)
    wait_until(
        lambda: any(r.request_id == 104 and r.status == RefereeResult.FAILED for r in results),
        2.0,
        "non-match FAILED cleanup",
    )
    count_before = len(commands)
    spin(0.15)
    assert len(commands) == count_before, "A must stop publishing /ref_tx outside match"

    # 3. C 20ms 重传 AimCommand，收到匹配 receipt 后停止并发布 result
    cmd = AimCommand(request_id=777, target_type=2, target_id=1, fire=True, free_fire=False)
    aim_intent_pub.publish(cmd)
    wait_until(lambda: len([c for c in aim_commands if c.request_id == 777]) >= 2, 1.0, "C 20ms retry")
    aim_receipt_pub.publish(AimReceipt(request_id=777))
    wait_until(lambda: any(r.request_id == 777 for r in aim_results), 1.0, "C result publish")
    sent_after_receipt = len([c for c in aim_commands if c.request_id == 777])
    spin(0.12)
    assert len([c for c in aim_commands if c.request_id == 777]) == sent_after_receipt
finally:
    stop(aim_proc)
    stop(referee_proc)
    node.destroy_node()
    rclpy.shutdown()

print("PASS: A and C integration contracts verified")
