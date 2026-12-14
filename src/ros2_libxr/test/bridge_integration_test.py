#!/usr/bin/env python3
"""新架构桥集成测试：伪终端上模拟下位机。

验证：
  sentry_ref → /referee/summary 全字段搬运（全部为具名业务字段，含 NaN 坐标透传）
  fold_state → /fold_state（含非法值 >4 拦截）
  /ref_tx  → 4 条串口哨兵指令话题（一字段一帧，含越界 sentry_state 拦截）
  /fold_cmd → fold_cmd；非法值（>2）不下发
  chassis_mode ↔ /chassis_mode, /chassis_mode_cmd（双向 0..3 及非法值拦截）
"""
import os
os.environ.setdefault('ROS_DOMAIN_ID', '191')
os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')

import math
import pty
import struct
import subprocess
import sys
import tty
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt8
from rm2027_interfaces.msg import RefereeSummary, SentryCommand

# ---------------------------------------------------------------- SharedTopic 线格式
CRC8_TAB = []
for i in range(256):
    c = i
    for _ in range(8):
        c = (c >> 1) ^ 0x8C if c & 1 else c >> 1
    CRC8_TAB.append(c)

CRC32_TAB = []
for i in range(256):
    c = i
    for _ in range(8):
        c = (c >> 1) ^ 0xEDB88320 if c & 1 else c >> 1
    CRC32_TAB.append(c)


def crc8(data):
    c = 0xFF
    for b in data:
        c = CRC8_TAB[(c ^ b) & 0xFF]
    return c


def crc32(data):
    c = 0xFFFFFFFF
    for b in data:
        c = CRC32_TAB[(c ^ b) & 0xFF] ^ (c >> 8)
    return c & 0xFFFFFFFF


def topic_crc(name):
    return crc32(name.encode())


def encode(topic, payload, ts_us=1000):
    head = bytearray(16)
    head[0] = 0x5A
    n = len(payload)
    head[1:4] = n.to_bytes(3, 'little')
    head[4:8] = topic_crc(topic).to_bytes(4, 'little')
    head[8:14] = ts_us.to_bytes(6, 'little')
    head[14] = 0x01
    head[15] = crc8(head[:15])
    body = bytes(head) + payload
    return body + bytes([crc8(body)])


class Parser:
    def __init__(self):
        self.buf = b''
        self.frames = []

    def feed(self, data):
        self.buf += data
        while True:
            i = self.buf.find(b'\x5a')
            if i < 0:
                self.buf = b''
                return
            if len(self.buf) - i < 17:
                self.buf = self.buf[i:]
                return
            head = self.buf[i:i + 16]
            n = int.from_bytes(head[1:4], 'little')
            if len(self.buf) - i < 17 + n:
                self.buf = self.buf[i:]
                return
            frame = self.buf[i:i + 17 + n]
            if head[14] == 0x01 and crc8(frame[:-1]) == frame[-1] and crc8(head[:15]) == head[15]:
                self.frames.append((int.from_bytes(head[4:8], 'little'),
                                    frame[16:16 + n]))
            self.buf = self.buf[i + 17 + n:]


# ---------------------------------------------------------------- sentry_ref 载荷
# Explicit wire fixture: one entry per field, in the agreed 310-byte order.
# Kept independent of the C++ header so a wire layout change cannot silently update the sender.
WIRE_FIELDS = (
    ('referee_alive', 'B', False),
    ('game_progress', 'B', 4),
    ('stage_remain_time', 'H', 502),
    ('robot_level', 'B', 4),
    ('remain_hp', 'H', 250),
    ('max_hp', 'H', 505),
    ('exchanged_bullet_num', 'H', 3000),
    ('exchanged_bullet_times', 'H', 300),
    ('exchanged_blood_times', 'H', 513),
    ('current_state', 'B', 2),
    ('own_mech_state', 'B', False),
    ('out_of_combat', 'B', True),
    ('team_allowance_left', 'H', 512),
    ('posture_strengthened', 'B', True),
    ('attack_pose_remain_s', 'B', 15),
    ('defence_pose_remain_s', 'B', 16),
    ('move_pose_remain_s', 'B', 17),
    ('strengthened_attack_remain_s', 'B', 18),
    ('strengthened_defence_remain_s', 'B', 19),
    ('strengthened_move_remain_s', 'B', 20),
    ('bullet_17_remain', 'H', 520),
    ('ally_base_hp', 'H', 521),
    ('ally_1_hp', 'H', 522),
    ('ally_3_hp', 'H', 523),
    ('ally_4_hp', 'H', 524),
    ('ally_7_hp', 'H', 249),
    ('enemy_base_hp', 'H', 526),
    ('outpost_r_hp', 'H', 527),
    ('outpost_b_hp', 'H', 528),
    ('damage_difference', 'h', -1234),
    ('remaining_gold_coin', 'H', 530),
    ('ally_control_degree', 'H', 531),
    ('enemy_control_degree', 'H', 532),
    ('supply_zone_active', 'B', 1),
    ('small_energy_state', 'B', 2),
    ('big_energy_state', 'B', 1),
    ('fortress_r_state', 'B', 4),
    ('fortress_b_state', 'B', 3),
    ('base_gain_r_state', 'B', 2),
    ('base_gain_b_state', 'B', 1),
    ('own_highland_gain', 'B', False),
    ('central_highland_r_state', 'B', 3),
    ('central_highland_b_state', 'B', 2),
    ('outpost_gain_r_state', 'B', 1),
    ('outpost_gain_b_state', 'B', 2),
    ('outpost_r_control', 'B', 0),
    ('outpost_b_control', 'B', 1),
    ('base_r_control', 'B', 2),
    ('base_b_control', 'B', 0),
    ('heavy_x', 'f', 12.25),
    ('heavy_y', 'f', 12.5),
    ('standard_3_x', 'f', 12.75),
    ('standard_3_y', 'f', 13.0),
    ('standard_4_x', 'f', 13.25),
    ('standard_4_y', 'f', 13.5),
    ('map_target_x', 'f', 13.75),
    ('map_target_y', 'f', 14.0),
    ('enemy_x', '4f', (0.0, 2.5, 15.25, 27.0)),
    ('enemy_y', '4f', (1.0, 0.0, 8.5, 14.0)),
    ('enemy_hp', '4H', (400, 65535, 0, 700)),
    ('enemy_bullet_17_remain', '4H', (65535, 123, 0, 400)),
    ('enemy_healing_buff', '4B', (71, 72, 73, 74)),
    ('enemy_cooling_buff', '4H', (72, 73, 74, 75)),
    ('enemy_defence_buff', '4B', (73, 74, 75, 76)),
    ('enemy_neg_defence', '4B', (74, 75, 76, 77)),
    ('enemy_attack_buff', '4H', (75, 76, 77, 78)),
    ('enemy_major_status', '4B', (0, 1, 3, 255)),
    ('enemy_sentry_posture', 'B', 255),
    ('enemy_coins_remaining', 'H', 568),
    ('enemy_coins_cumulative', 'H', 569),
    ('total_damage_ally', 'I', 70070),
    ('total_damage_enemy', 'I', 70071),
    ('ally_1_bullet_remaining', 'i', -70072),
    ('ally_3_bullet_remaining', 'i', -70073),
    ('ally_4_bullet_remaining', 'i', -70074),
    ('ally_base_status', 'B', 2),
    ('ally_base_shield', 'B', 1),
    ('enemy_base_status', 'B', 1),
    ('enemy_base_shield', 'B', 2),
    ('ally_fortress_mechanism_active', 'B', True),
    ('ally_fortress_mechanism_time', 'i', -70080),
    ('enemy_fortress_mechanism_active', 'B', True),
    ('enemy_fortress_mechanism_time', 'i', -70082),
    ('outpost_r_mechanism_active', 'B', True),
    ('outpost_r_mechanism_time', 'i', -70084),
    ('outpost_b_mechanism_active', 'B', True),
    ('outpost_b_mechanism_time', 'i', -70086),
    ('r_mechanism_active', 'B', False),
    ('r_mechanism_time', 'i', -60),
    ('b_mechanism_active', 'B', True),
    ('b_mechanism_time', 'i', 0),
    ('injury_total_damage', 'I', 70091),
    ('injury_killer_robot_id', 'H', 103),
    ('out_of_combat_countdown', 'I', 70093),
    ('can_remote_heal', 'B', False),
    ('can_remote_ammo', 'B', True),
    ('buff_robot_id', 'H', 107),
    ('buff_type', 'B', 2),
    ('buff_level', 'i', -70098),
    ('buff_max_time', 'I', 70099),
    ('buff_left_time', 'I', 70100),
    ('tech_core_max_difficulty', 'I', 4),
    ('tech_core_basic_state', 'I', 3),
    ('tech_core_putin_state', 'I', 1),
    ('tech_core_move_state', 'I', 0),
    ('tech_core_rotate_state', 'I', 1),
    ('enemy_tech_core_status', 'I', 2),
    ('tech_core_remain_time_all', 'I', 70107),
    ('tech_core_remain_time_step', 'I', 70108),
    ('latest_event_id', 'B', 7),
    ('latest_event_param_1', 'B', 2),
    ('latest_event_param_2', 'B', 0),
    ('self_17mm_barrel_heat', 'H', 0),
    ('self_shooter_barrel_heat_limit', 'H', 320),
    ('self_shooter_barrel_cooling_value', 'H', 50),
    ('self_cooling_buff', 'H', 120),
)
PACK_FMT = '<' + ''.join(fmt for _, fmt, _ in WIRE_FIELDS)
assert struct.calcsize(PACK_FMT) == 310


def build_pack(overrides=None):
    expected = {name: value for name, _, value in WIRE_FIELDS}
    expected.update(overrides or {})
    values = []
    for name, _, _ in WIRE_FIELDS:
        value = expected[name]
        values.extend(value if isinstance(value, tuple) else (value,))
    return struct.pack(PACK_FMT, *values), expected


def assert_summary(message, expected):
    # Constants do not appear among serialized ROS fields.
    assert set(message.get_fields_and_field_types()) == set(expected)
    for name, value in expected.items():
        actual = getattr(message, name)
        if isinstance(value, tuple):
            assert len(actual) == len(value), (name, actual, value)
            for a, v in zip(actual, value):
                if isinstance(v, float) and math.isnan(v):
                    assert math.isnan(a), (name, actual, value)
                elif isinstance(v, float):
                    assert math.isclose(a, v, abs_tol=1e-6), (name, actual, value)
                else:
                    assert a == v, (name, actual, value)
        elif isinstance(value, float):
            if math.isnan(value):
                assert math.isnan(actual), (name, actual, value)
            else:
                assert math.isclose(actual, value, abs_tol=1e-6), (name, actual, value)
        else:
            assert actual == value, (name, actual, value)


def main():
    exe = sys.argv[1]
    rclpy.init()
    node = Node('bridge_integration_test')
    summaries, folds, modes = [], [], []
    node.create_subscription(RefereeSummary, '/referee/summary', summaries.append, 10)
    node.create_subscription(UInt8, '/fold_state', folds.append, 10)
    node.create_subscription(UInt8, '/chassis_mode', modes.append, 10)
    mode_pub = node.create_publisher(UInt8, '/chassis_mode_cmd', 10)
    ref_tx_pub = node.create_publisher(SentryCommand, '/ref_tx', 10)
    fold_cmd_pub = node.create_publisher(UInt8, '/fold_cmd', 10)

    master, slave = pty.openpty()
    tty.setraw(master)
    tty.setraw(slave)
    os.set_blocking(master, False)
    parser = Parser()

    proc = subprocess.Popen(
        [str(exe), '--ros-args', '-p', f'port:={os.ttyname(slave)}'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        env=os.environ.copy())

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
            try:
                parser.feed(os.read(master, 65536))
            except BlockingIOError:
                pass

    def wait_until(predicate, timeout, label):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return
            spin(0.02)
        assert predicate(), f'timeout waiting for {label}'

    try:
        wait_until(
            lambda: (
                proc.poll() is None
                and node.count_publishers('/referee/summary') >= 1
                and node.count_publishers('/fold_state') >= 1
                and node.count_publishers('/chassis_mode') >= 1
                and ref_tx_pub.get_subscription_count() >= 1
                and fold_cmd_pub.get_subscription_count() >= 1
                and mode_pub.get_subscription_count() >= 1
            ),
            5.0,
            'bridge DDS discovery',
        )
        spin(0.1)
        assert proc.poll() is None, 'bridge died'

        payload, expected = build_pack()
        # The event fields precede the appended weapon telemetry extension.
        assert payload[-11:-8] == bytes([7, 2, 0])
        os.write(master, encode('sentry_ref', payload))
        os.write(master, encode('fold_state', bytes([3])))
        wait_until(lambda: bool(summaries) and bool(folds), 2.0, 'initial downlink')
        assert summaries, 'no /referee/summary received'
        assert_summary(summaries[-1], expected)

        # A second snapshot must overwrite every boolean and preserve sentinels,
        # signed extrema, both event parameters and array slot order verbatim.
        overrides = {name: not value for name, value in expected.items()
                     if isinstance(value, bool)}
        overrides.update({
            'damage_difference': -32768,
            'ally_1_bullet_remaining': -2147483648,
            'total_damage_ally': 4294967295,
            'enemy_hp': (65535, 0, 600, 500),
            'enemy_bullet_17_remain': (0, 65535, 20, 30),
            'enemy_major_status': (255, 3, 2, 1),
            'enemy_sentry_posture': 6,
            'r_mechanism_time': 2147483647,
            'b_mechanism_time': -2147483648,
            'latest_event_id': 1,
            'latest_event_param_1': 7,
            'latest_event_param_2': 103,
        })
        payload, expected = build_pack(overrides)
        previous = len(summaries)
        os.write(master, encode('sentry_ref', payload))
        spin(0.3)
        assert len(summaries) == previous + 1
        assert_summary(summaries[-1], expected)

        # Old wire format, truncation and trailing bytes must not publish a summary.
        previous = len(summaries)
        for invalid in (bytes(302), bytes(335), payload[:-1], payload + b'\x00'):
            os.write(master, encode('sentry_ref', invalid))
        spin(0.3)
        assert len(summaries) == previous, 'invalid sentry_ref length accepted'
        # No event is an explicit snapshot value, not an instruction to keep the last event.
        payload, expected = build_pack({
            'latest_event_id': 0, 'latest_event_param_1': 0, 'latest_event_param_2': 0})
        os.write(master, encode('sentry_ref', payload))
        spin(0.3)
        assert len(summaries) == previous + 1
        assert_summary(summaries[-1], expected)

        assert folds and folds[-1].data == 3, 'no /fold_state'
        previous_folds = len(folds)
        os.write(master, encode('fold_state', bytes([5])))
        spin(0.2)
        assert len(folds) == previous_folds, 'invalid fold_state=5 accepted'

        # NaN 坐标应原样透传至 /referee/summary
        nan = float('nan')
        payload, expected = build_pack({
            'heavy_x': nan,
            'enemy_x': (nan, 2.5, nan, 27.0),
        })
        previous = len(summaries)
        os.write(master, encode('sentry_ref', payload))
        spin(0.3)
        assert len(summaries) == previous + 1
        assert_summary(summaries[-1], expected)

        # 上行：一条 /ref_tx → 4 帧串口话题
        parser.frames.clear()
        ref_tx_pub.publish(SentryCommand(buy_bullet_num=100,
                                         remote_buy_bullet_times=301,
                                         remote_buy_hp_times=514,
                                         state=2))
        wait_until(lambda: len(parser.frames) >= 4, 2.0, 'initial /ref_tx uplink')
        got = {crc: payload for crc, payload in parser.frames}
        assert got.get(topic_crc('sentry_buy_bullet_num')) == struct.pack('<H', 100)
        assert got.get(topic_crc('sentry_remote_buy_bullet_times')) == struct.pack('<H', 301)
        assert got.get(topic_crc('sentry_remote_buy_hp_times')) == struct.pack('<H', 514)
        assert got.get(topic_crc('sentry_state')) == bytes([2])

        # 越界 sentry_state (0 / 7) 仅跳过 sentry_state，其余购买字段照常下发
        for bad_state in (0, 7):
            parser.frames.clear()
            ref_tx_pub.publish(SentryCommand(buy_bullet_num=120,
                                             remote_buy_bullet_times=302,
                                             remote_buy_hp_times=515,
                                             state=bad_state))
            spin(0.3)
            got = {crc: payload for crc, payload in parser.frames}
            assert got.get(topic_crc('sentry_buy_bullet_num')) == struct.pack('<H', 120)
            assert got.get(topic_crc('sentry_remote_buy_bullet_times')) == struct.pack('<H', 302)
            assert got.get(topic_crc('sentry_remote_buy_hp_times')) == struct.pack('<H', 515)
            assert topic_crc('sentry_state') not in got, f'invalid sentry_state={bad_state} sent'

        # fold_cmd 合法值下发、非法值拦截
        parser.frames.clear()
        fold_cmd_pub.publish(UInt8(data=1))
        spin(0.3)
        assert parser.frames and parser.frames[0][0] == topic_crc('fold_cmd')
        assert parser.frames[0][1] == bytes([1])
        parser.frames.clear()
        fold_cmd_pub.publish(UInt8(data=3))
        spin(0.3)
        assert not parser.frames, 'fold_cmd=3 must be rejected'

        # 模式双向同名LibXR话题，ROS命令与实际反馈各自独立。
        for mode in range(4):
            parser.frames.clear()
            mode_pub.publish(UInt8(data=mode))
            spin(0.15)
            assert parser.frames == [(topic_crc('chassis_mode'), bytes([mode]))]
            previous = len(modes)
            os.write(master, encode('chassis_mode', bytes([mode])))
            spin(0.15)
            assert len(modes) == previous + 1 and modes[-1].data == mode
        parser.frames.clear()
        previous = len(modes)
        mode_pub.publish(UInt8(data=4))
        os.write(master, encode('chassis_mode', bytes([4])))
        os.write(master, encode('chassis_mode', b''))
        os.write(master, encode('chassis_mode', bytes([2, 3])))
        spin(0.2)
        assert not parser.frames and len(modes) == previous

        print('PASS: bridge pure mapping (sentry_ref/fold_state/chassis_mode downlink, '
              'ref_tx/fold_cmd/chassis_mode uplink)')
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
        os.close(master)
        os.close(slave)
        rclpy.shutdown()


if __name__ == '__main__':
    main()
