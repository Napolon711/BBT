#!/usr/bin/env python3
"""独立 UDP 自瞄桥集成测试：本机 127.0.0.1 UDP 回环模拟本地自瞄进程。

验证：
  - ROS /aim_executor/command -> UDP aim_command (18 B)
  - ROS /aim_executor/cue     -> UDP aim_cue (17 B，仅 target_yaw，无 target_pitch)
  - UDP aim_receipt (8 B)     -> ROS /aim_executor/receipt
  - UDP aim_targets (108 B)   -> ROS /sentry/aim_targets (v2 含尾部 gimbal_yaw 与 NaN 透传)
  - 损坏 UDP 报文丢弃且不影响后续合法帧解析
"""
import math
import os
os.environ['ROS_DOMAIN_ID'] = '192'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

import socket
import struct
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rm2027_interfaces.msg import AimCommand, AimCue, AimReceipt
from std_msgs.msg import Float64MultiArray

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


def decode_frame(datagram):
    if len(datagram) < 17 or datagram[0] != 0x5A or datagram[14] != 0x01:
        return None
    n = int.from_bytes(datagram[1:4], 'little')
    if len(datagram) != 17 + n:
        return None
    if crc8(datagram[:15]) != datagram[15] or crc8(datagram[:-1]) != datagram[-1]:
        return None
    return int.from_bytes(datagram[4:8], 'little'), datagram[16:16 + n]


def reserve_udp_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()
    return port


def main():
    exe = sys.argv[1]
    bridge_port = reserve_udp_port()
    peer_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    peer_sock.bind(('127.0.0.1', 0))
    peer_sock.setblocking(False)
    peer_port = peer_sock.getsockname()[1]

    rclpy.init()
    node = Node('autoaim_bridge_test')
    qos10 = QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=10,
        reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
    qos1 = QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=1,
        reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)

    receipts, target_msgs, udp_frames = [], [], []
    cmd_pub = node.create_publisher(AimCommand, '/aim_executor/command', qos10)
    cue_pub = node.create_publisher(AimCue, '/aim_executor/cue', qos1)
    node.create_subscription(AimReceipt, '/aim_executor/receipt', receipts.append, qos10)
    node.create_subscription(Float64MultiArray, '/sentry/aim_targets', target_msgs.append, qos10)

    proc = subprocess.Popen(
        [str(exe), '--ros-args',
         '-p', f'bind_port:={bridge_port}',
         '-p', f'peer_port:={peer_port}'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
            while True:
                try:
                    data, _ = peer_sock.recvfrom(4096)
                    parsed = decode_frame(data)
                    if parsed is not None:
                        udp_frames.append(parsed)
                except BlockingIOError:
                    break

    try:
        spin(0.5)
        assert proc.poll() is None, 'autoaim_bridge_node exited'

        # 1) ROS /aim_executor/command -> UDP aim_command (18 B)
        cmd = AimCommand(request_id=42, target_type=1, target_id=103, fire=True, free_fire=False)
        cmd_pub.publish(cmd)
        spin(0.3)
        cmd_frames = [p for c, p in udp_frames if c == topic_crc('aim_command')]
        assert cmd_frames, 'no aim_command UDP frame received'
        assert len(cmd_frames[-1]) == 18
        assert struct.unpack('<QiiBB', cmd_frames[-1]) == (42, 1, 103, 1, 0)

        # 2) ROS /aim_executor/cue -> UDP aim_cue (17 B, target_yaw only)
        cue = AimCue(request_id=99, valid=True, target_yaw=-0.75)
        cue_pub.publish(cue)
        spin(0.3)
        cue_frames = [p for c, p in udp_frames if c == topic_crc('aim_cue')]
        assert cue_frames, 'no aim_cue UDP frame received'
        assert len(cue_frames[-1]) == 17
        req_id, valid, yaw = struct.unpack('<QBd', cue_frames[-1])
        assert (req_id, valid) == (99, 1) and math.isclose(yaw, -0.75, abs_tol=1e-9)

        # 3) UDP 损坏报文不得污染后续合法 aim_receipt / aim_targets
        peer_sock.sendto(b'\x5a\x10\x00\x00\x01\x02bad', ('127.0.0.1', bridge_port))
        peer_sock.sendto(encode('aim_receipt', struct.pack('<Q', 42)), ('127.0.0.1', bridge_port))

        targets_payload = bytearray(108)
        struct.pack_into('<fBBBB', targets_payload, 0, 1.25, 2, 0, 0, 0)
        struct.pack_into('<HBBffQ', targets_payload, 8, 101, 1, 0, 4.5, -0.3, 123456)
        struct.pack_into('<HBBffQ', targets_payload, 28, 103, 1, 0, 7.25, 0.4, 123499)
        peer_sock.sendto(encode('aim_targets', bytes(targets_payload)), ('127.0.0.1', bridge_port))
        spin(0.3)

        assert receipts and receipts[-1].request_id == 42, 'no /aim_executor/receipt'
        assert target_msgs, 'no /sentry/aim_targets'
        arr = target_msgs[-1].data
        assert len(arr) == 12, f'expected 2 + 2*5 = 12 doubles, got {len(arr)}'
        assert arr[0] == 2.0
        assert (
            arr[1] == 101.0 and arr[2] == 1.0 and math.isclose(arr[3], 4.5, abs_tol=1e-5)
            and math.isclose(arr[4], -0.3, abs_tol=1e-5) and arr[5] == 123456.0
        )
        assert math.isclose(arr[-1], 1.25, abs_tol=1e-5)

        # 4) count=0 且 gimbal_yaw=NaN 合法透传，count>5 丢弃
        prev_cnt = len(target_msgs)
        empty_nan = bytearray(108)
        struct.pack_into('<fB', empty_nan, 0, float('nan'), 0)
        peer_sock.sendto(encode('aim_targets', bytes(empty_nan)), ('127.0.0.1', bridge_port))
        bad_cnt = bytearray(108)
        struct.pack_into('<fB', bad_cnt, 0, 0.0, 6)
        peer_sock.sendto(encode('aim_targets', bytes(bad_cnt)), ('127.0.0.1', bridge_port))
        spin(0.3)
        assert len(target_msgs) == prev_cnt + 1
        assert len(target_msgs[-1].data) == 2 and target_msgs[-1].data[0] == 0.0
        assert math.isnan(target_msgs[-1].data[1])

        print('PASS: autoaim_bridge UDP <-> ROS2 (command, cue, receipt, targets+gimbal_yaw)')
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
        peer_sock.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
