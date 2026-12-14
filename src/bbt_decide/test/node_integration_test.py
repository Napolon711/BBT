#!/usr/bin/env python3
"""BBT 4 节点（D、B、A、C）ROS 2 集成测试：验证参数校验、不过洞与过洞联动、Nav2 Action、自瞄与裁判意图。"""
import os
os.environ["ROS_DOMAIN_ID"] = "196"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import resource
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import rclpy
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rm2027_interfaces.msg import (
    AimCommand,
    AimReceipt,
    RefereeIntent,
    RefereeSummary,
    SentryCommand,
)
from std_msgs.msg import UInt8

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))


def spin_until(predicate, timeout, step_fn=None, description="condition"):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if step_fn is not None:
            step_fn()
        if predicate():
            return
        time.sleep(0.02)
    raise AssertionError("timeout waiting for " + description)


def stop_proc(proc):
    if proc is None or proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=3.0)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()


def make_summary():
    s = RefereeSummary()
    s.referee_alive = True
    s.game_progress = 4
    s.remain_hp = 400
    s.max_hp = 400
    s.exchanged_bullet_num = 100
    s.exchanged_bullet_times = 1
    s.exchanged_blood_times = 0
    s.current_state = 3
    s.posture_strengthened = False
    s.out_of_combat = True
    s.can_remote_ammo = True
    s.team_allowance_left = 500
    s.bullet_17_remain = 200
    s.remaining_gold_coin = 300
    s.outpost_r_hp = 1500
    s.outpost_b_hp = 1500
    s.outpost_r_control = 0
    s.outpost_b_control = 0
    s.injury_total_damage = 0
    return s


def main():
    d_bin, b_bin, a_bin, c_bin = sys.argv[1:5]

    # 1. 启动参数校验：缺 map_type / 缺 enable_tunnel / 非法 own_team 必须拒绝启动
    for bin_path, bad_args in (
        (d_bin, ["-p", "enable_tunnel:=true"]),
        (d_bin, ["-p", "map_type:=UC"]),
        (d_bin, ["-p", "map_type:=INVALID", "-p", "enable_tunnel:=true"]),
        (b_bin, ["-p", "map_type:=UC"]),
        (a_bin, ["-p", "own_team:=green"]),
    ):
        res = subprocess.run([bin_path, "--ros-args"] + bad_args,
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=3, text=True)
        assert res.returncode != 0, f"expected failure for {bin_path} {bad_args}, got 0"

    rclpy.init()
    node = rclpy.create_node("bbt_node_integration_test")
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    cbg = ReentrantCallbackGroup()

    aim_qos = QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )

    to_pose_goals = []
    through_poses_goals = []
    aim_commands = []
    ref_intents = []
    ref_txs = []
    phases = []
    sentry_poses = []
    chassis_mode_cmds = []
    fold_cmds = []

    node.create_subscription(AimCommand, "/aim_executor/command", aim_commands.append, aim_qos)
    node.create_subscription(RefereeIntent, "/referee/intent", ref_intents.append, 20)
    node.create_subscription(SentryCommand, "/ref_tx", ref_txs.append, 20)
    node.create_subscription(UInt8, "/navigation_executor/phase", lambda m: phases.append(m.data), 20)
    node.create_subscription(Odometry, "/sentry_pose", sentry_poses.append, 20)
    node.create_subscription(UInt8, "/chassis_mode_cmd", lambda m: chassis_mode_cmds.append(m.data), 20)
    node.create_subscription(UInt8, "/fold_cmd", lambda m: fold_cmds.append(m.data), 20)

    to_pose_lock = threading.Lock()
    gate_first_goal = threading.Event()
    gate_first_goal.set()  # 默认不阻塞
    block_next_to_pose = False

    def exec_to_pose(goal_handle):
        nonlocal block_next_to_pose
        p = goal_handle.request.pose.pose.position
        wait_event = None
        with to_pose_lock:
            to_pose_goals.append((p.x, p.y))
            if block_next_to_pose:
                block_next_to_pose = False
                wait_event = gate_first_goal
        if wait_event is not None:
            while not wait_event.is_set() and not goal_handle.is_cancel_requested:
                time.sleep(0.02)
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return NavigateToPose.Result()
        goal_handle.succeed()
        return NavigateToPose.Result()

    def exec_through_poses(goal_handle):
        through_poses_goals.append([(ps.pose.position.x, ps.pose.position.y)
                                    for ps in goal_handle.request.poses])
        goal_handle.succeed()
        return NavigateThroughPoses.Result()

    ActionServer(
        node,
        NavigateToPose,
        "/navigate_to_pose",
        exec_to_pose,
        cancel_callback=lambda _: CancelResponse.ACCEPT,
        callback_group=cbg,
    )
    ActionServer(
        node,
        NavigateThroughPoses,
        "/navigate_through_poses",
        exec_through_poses,
        callback_group=cbg,
    )

    summary_pub = node.create_publisher(RefereeSummary, "/referee/summary", 1)
    odom_pub = node.create_publisher(Odometry, "/odom", 10)
    chassis_mode_pub = node.create_publisher(UInt8, "/chassis_mode", 10)
    fold_state_pub = node.create_publisher(UInt8, "/fold_state", 10)
    aim_receipt_pub = node.create_publisher(AimReceipt, "/aim_executor/receipt", aim_qos)

    def make_odom(x, y):
        odom = Odometry()
        odom.header.frame_id = "map"
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.w = 1.0
        return odom

    # ---- 测试 1：UC 不过洞表全链路（远程买弹 + 回家本地补弹 + 前哨争夺 + 120 伤转自由开火） ----
    procs = []
    try:
        with tempfile.TemporaryDirectory(prefix="bbt-integ-") as tmp:
            common = ["--ros-args", "-p", "map_type:=UC", "-p", "enable_tunnel:=false"]
            procs.append(subprocess.Popen([a_bin, "--ros-args", "-p", "own_team:=red"],
                                          stdout=open(Path(tmp) / "a.log", "w"), stderr=subprocess.STDOUT))
            procs.append(subprocess.Popen([c_bin],
                                          stdout=open(Path(tmp) / "c.log", "w"), stderr=subprocess.STDOUT))
            procs.append(subprocess.Popen([b_bin] + common,
                                          stdout=open(Path(tmp) / "b.log", "w"), stderr=subprocess.STDOUT))
            procs.append(subprocess.Popen([d_bin] + common,
                                          stdout=open(Path(tmp) / "d.log", "w"), stderr=subprocess.STDOUT))

            # 等待节点与测试端完成 DDS 发现，避免首条单次发布的 /referee/intent 漏收
            phases.clear()
            spin_until(
                lambda: (
                    summary_pub.get_subscription_count() >= 1
                    and odom_pub.get_subscription_count() >= 1
                    and node.count_publishers("/referee/intent") >= 1
                    and node.count_publishers("/ref_tx") >= 1
                    and node.count_publishers("/aim_executor/command") >= 1
                    and len(phases) >= 1
                ),
                timeout=5.0,
                description="test1 DDS discovery",
            )

            # 弹量 20 (<30 触发远程买弹 + 回家 100)
            summary = make_summary()
            summary.bullet_17_remain = 20
            odom = make_odom(7.0, 4.0)

            def pump_low_ammo():
                summary_pub.publish(summary)
                odom_pub.publish(odom)
                fold_state_pub.publish(UInt8(data=4))
                chassis_mode_pub.publish(UInt8(data=2))

            spin_until(
                lambda: (
                    any(abs(x - 2.61) < 1e-2 and abs(y - 1.52) < 1e-2 for x, y in list(to_pose_goals))
                    and any(i.operation == RefereeIntent.REMOTE_AMMO for i in list(ref_intents))
                    and any(tx.remote_buy_bullet_times == 2 for tx in list(ref_txs))
                    and any(c.fire and c.free_fire for c in list(aim_commands))
                    and len(sentry_poses) >= 1
                    and sentry_poses[-1].header.frame_id == "decision"
                    and len(phases) >= 1
                ),
                timeout=8.0,
                step_fn=pump_low_ammo,
                description="remote ammo + home nav + free fire",
            )
            assert not through_poses_goals, "enable_tunnel=false must never call NavigateThroughPoses"

            # 到 home 后仍在补给点且弹量 20 < 150 -> 触发 LOCAL_AMMO 补足 130 发
            summary.exchanged_bullet_times = 2
            spin_until(
                lambda: any(
                    i.operation == RefereeIntent.LOCAL_AMMO and i.ammo_amount == 130
                    for i in list(ref_intents)
                ),
                timeout=4.0,
                step_fn=pump_low_ammo,
                description="LOCAL_AMMO at home",
            )

            # 恢复血弹解除锁存，对方前哨变为未控制 (ctrl=2) -> 去 outpost(308: 10.12, 11.76) -> 到点后打对方前哨 (2,1,true,false)
            summary.bullet_17_remain = 200
            summary.outpost_b_control = 2
            to_pose_goals.clear()
            spin_until(
                lambda: any(
                    c.target_type == 2 and c.target_id == 1 and c.fire and not c.free_fire
                    for c in list(aim_commands)
                ),
                timeout=6.0,
                step_fn=pump_low_ammo,
                description="outpost arrival targeted aim command",
            )
            assert any(abs(x - 10.12) < 1e-2 and abs(y - 11.76) < 1e-2 for x, y in list(to_pose_goals))

            # 累计受伤增加 120 -> 切换为自由开火 (0,0,true,true)
            summary.injury_total_damage = 120
            aim_commands.clear()
            spin_until(
                lambda: any(
                    c.target_type == 0 and c.target_id == 0 and c.fire and c.free_fire
                    for c in list(aim_commands)
                ),
                timeout=3.0,
                step_fn=pump_low_ammo,
                description="retaliation free fire after +120 damage",
            )
            # 验证 C receipt
            last_req_id = aim_commands[-1].request_id
            aim_receipt_pub.publish(AimReceipt(request_id=last_req_id))
    finally:
        for p in procs:
            stop_proc(p)

    # ---- 测试 2：UC 过洞表真实电控反馈联动（phase=2 期间抑制开火） ----
    to_pose_goals.clear()
    through_poses_goals.clear()
    aim_commands.clear()
    chassis_mode_cmds.clear()
    fold_cmds.clear()

    procs = []
    try:
        with tempfile.TemporaryDirectory(prefix="bbt-integ-tunnel-") as tmp:
            common = ["--ros-args", "-p", "map_type:=UC", "-p", "enable_tunnel:=true"]
            procs.append(subprocess.Popen([a_bin, "--ros-args", "-p", "own_team:=red"],
                                          stdout=open(Path(tmp) / "a.log", "w"), stderr=subprocess.STDOUT))
            procs.append(subprocess.Popen([c_bin],
                                          stdout=open(Path(tmp) / "c.log", "w"), stderr=subprocess.STDOUT))
            procs.append(subprocess.Popen([b_bin] + common,
                                          stdout=open(Path(tmp) / "b.log", "w"), stderr=subprocess.STDOUT))
            procs.append(subprocess.Popen([d_bin] + common,
                                          stdout=open(Path(tmp) / "d.log", "w"), stderr=subprocess.STDOUT))

            # 车在 own_low (3.0, 3.0)，对方前哨需要争夺 -> 目标 114 (mid)，必须经 own_road_tunnel 过洞
            summary = make_summary()
            summary.outpost_b_control = 2
            odom = make_odom(3.0, 3.0)
            cur_mode = 2
            cur_fold = 4

            def pump_tunnel():
                summary_pub.publish(summary)
                odom_pub.publish(odom)
                chassis_mode_pub.publish(UInt8(data=cur_mode))
                fold_state_pub.publish(UInt8(data=cur_fold))

            # 等待 B 发 FOLLOW(3) 请求
            spin_until(lambda: 3 in list(chassis_mode_cmds), 6.0, pump_tunnel, "tunnel FOLLOW cmd")
            cur_mode = 3

            # 等待 B 发折叠(1) 请求，且期间 phase==2 导致 D 抑制开火 (0,0,false,false)
            spin_until(
                lambda: 1 in list(fold_cmds) and any((not c.fire) and (not c.free_fire) for c in list(aim_commands)),
                4.0,
                pump_tunnel,
                "tunnel FOLD cmd and hold fire",
            )
            cur_fold = 2

            # 等待 NavigateThroughPoses 调用
            spin_until(lambda: len(through_poses_goals) >= 1, 4.0, pump_tunnel, "NavigateThroughPoses")
            assert len(through_poses_goals[0]) == 2

            # 等待展开(2) 与恢复 ROTOR(2)
            spin_until(lambda: 2 in list(fold_cmds), 4.0, pump_tunnel, "tunnel UNFOLD cmd")
            cur_fold = 4
            spin_until(lambda: len(chassis_mode_cmds) >= 2 and chassis_mode_cmds[-1] == 2,
                       4.0, pump_tunnel, "tunnel ROTOR restore cmd")
            cur_mode = 2
            # 此时已在 mid，下一步会导航到 114 (13.65, 11.15) 并切为打对方前哨
            odom = make_odom(9.32, 1.0)
            spin_until(
                lambda: any(abs(x - 13.65) < 1e-2 and abs(y - 11.15) < 1e-2 for x, y in list(to_pose_goals))
                and any(c.target_type == 2 and c.target_id == 1 and c.fire and not c.free_fire for c in list(aim_commands)),
                6.0,
                pump_tunnel,
                "post-tunnel navigation to outpost 114",
            )
    finally:
        for p in procs:
            stop_proc(p)

    # ---- 测试 3：非瞬时 Nav2 执行中换目标，旧 Goal Canceled 不能误杀新 Goal Succeeded ----
    to_pose_goals.clear()
    aim_commands.clear()
    gate_first_goal.clear()
    with to_pose_lock:
        block_next_to_pose = True

    procs = []
    try:
        with tempfile.TemporaryDirectory(prefix="bbt-integ-replace-") as tmp:
            common = ["--ros-args", "-p", "map_type:=UC", "-p", "enable_tunnel:=false"]
            procs.append(subprocess.Popen([a_bin, "--ros-args", "-p", "own_team:=red"],
                                          stdout=open(Path(tmp) / "a.log", "w"), stderr=subprocess.STDOUT))
            procs.append(subprocess.Popen([c_bin],
                                          stdout=open(Path(tmp) / "c.log", "w"), stderr=subprocess.STDOUT))
            procs.append(subprocess.Popen([b_bin] + common,
                                          stdout=open(Path(tmp) / "b.log", "w"), stderr=subprocess.STDOUT))
            procs.append(subprocess.Popen([d_bin] + common,
                                          stdout=open(Path(tmp) / "d.log", "w"), stderr=subprocess.STDOUT))

            summary = make_summary()
            odom = make_odom(9.5, 10.8)  # 靠近巡逻点 301

            def pump_replace():
                summary_pub.publish(summary)
                odom_pub.publish(odom)
                fold_state_pub.publish(UInt8(data=4))
                chassis_mode_pub.publish(UInt8(data=2))

            # 等 B 把巡逻点 301 发给阻塞中的 Nav2
            spin_until(
                lambda: any(abs(x - 9.51) < 1e-2 and abs(y - 10.81) < 1e-2 for x, y in list(to_pose_goals)),
                10.0,
                pump_replace,
                "initial blocked patrol goal 301",
            )

            # 保持 301 仍未到达，等待满足 2s 最短保持后再切到 outpost(308: 10.12, 11.76)
            t_wait = time.monotonic() + 2.2
            while time.monotonic() < t_wait:
                pump_replace()
                time.sleep(0.05)

            summary.outpost_b_control = 2
            aim_commands.clear()
            spin_until(
                lambda: any(
                    c.target_type == 2 and c.target_id == 1 and c.fire and not c.free_fire
                    for c in list(aim_commands)
                ),
                10.0,
                pump_replace,
                "new goal 308 SUCCEEDED after replacing active goal 301",
            )
            assert any(abs(x - 10.12) < 1e-2 and abs(y - 11.76) < 1e-2 for x, y in list(to_pose_goals))
    finally:
        gate_first_goal.set()
        for p in procs:
            stop_proc(p)

    # ---- 测试 4：蓝方 own_team:=blue 端到端联动（己方基准、红蓝同 map 目标） ----
    to_pose_goals.clear()
    sentry_poses.clear()
    phases.clear()

    procs = []
    try:
        with tempfile.TemporaryDirectory(prefix="bbt-integ-blue-") as tmp:
            common = ["--ros-args", "-p", "map_type:=UC", "-p", "enable_tunnel:=false"]
            procs.append(subprocess.Popen([a_bin, "--ros-args", "-p", "own_team:=blue"],
                                          stdout=open(Path(tmp) / "a.log", "w"), stderr=subprocess.STDOUT))
            procs.append(subprocess.Popen([c_bin],
                                          stdout=open(Path(tmp) / "c.log", "w"), stderr=subprocess.STDOUT))
            procs.append(subprocess.Popen([b_bin] + common,
                                          stdout=open(Path(tmp) / "b.log", "w"), stderr=subprocess.STDOUT))
            procs.append(subprocess.Popen([d_bin] + common,
                                          stdout=open(Path(tmp) / "d.log", "w"), stderr=subprocess.STDOUT))

            spin_until(
                lambda: (
                    summary_pub.get_subscription_count() >= 1
                    and odom_pub.get_subscription_count() >= 1
                    and len(phases) >= 1
                ),
                timeout=5.0,
                description="test4 blue DDS discovery",
            )

            # 己方基准 map 约定（对齐 27BT_UC）：蓝方车在己方补给区 map (2.61, 1.52)，低弹量触发 home，
            # B 与红方同样输出 map (2.61, 1.52)
            summary = make_summary()
            summary.bullet_17_remain = 20
            odom = make_odom(2.61, 1.52)

            def pump_blue():
                summary_pub.publish(summary)
                odom_pub.publish(odom)
                fold_state_pub.publish(UInt8(data=4))
                chassis_mode_pub.publish(UInt8(data=2))

            spin_until(
                lambda: (
                    any(
                        sp.header.frame_id == "decision"
                        and abs(sp.pose.pose.position.x - 2.61) < 1e-2
                        and abs(sp.pose.pose.position.y - 1.52) < 1e-2
                        for sp in list(sentry_poses)
                    )
                    and any(
                        abs(x - 2.61) < 1e-2 and abs(y - 1.52) < 1e-2
                        for x, y in list(to_pose_goals)
                    )
                ),
                timeout=8.0,
                step_fn=pump_blue,
                description="blue own-side /sentry_pose and home nav target",
            )

            # 蓝方操作手官方坐标 (28-3.2, 15-2.2) 经 A 转为己方 (3.2, 2.2) 后由 B 直接下发 map (3.2, 2.2)
            to_pose_goals.clear()
            summary.map_target_x = 28.0 - 3.2
            summary.map_target_y = 15.0 - 2.2
            spin_until(
                lambda: any(
                    abs(x - 3.2) < 1e-2 and abs(y - 2.2) < 1e-2
                    for x, y in list(to_pose_goals)
                ),
                timeout=6.0,
                step_fn=pump_blue,
                description="blue operator target via A to B map goal",
            )
    finally:
        for p in procs:
            stop_proc(p)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()

    print("PASS: full 4-node integration test (non-tunnel, tunnel, mid-flight replacement, and blue own-side frame)")


if __name__ == "__main__":
    main()
