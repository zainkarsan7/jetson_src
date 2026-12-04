#!/usr/bin/env python3
"""Run after sourcing the built package; uses only a pseudo-terminal, never hardware."""
import json
import math
import os
from pathlib import Path
import pty
import select
import sys
import threading
import time

# Keep the test off the robot's ROS domain, including when invoked from its shell.
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_DOMAIN_ID'] = '97'
sys.path.insert(0, os.environ.get('BAUMER_DRIVER_DIR', str(Path(__file__).resolve().parents[1]/'scripts')))
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, TransformStamped
from diagnostic_msgs.msg import DiagnosticArray
from tf2_ros import StaticTransformBroadcaster
from hb_robot_baumer.msg import BaumerMeasurement, BaumerMonitor
from baumer_oxe7_node import BaumerNode
from oxe7_protocol import Decoder, encode


def main():
    master, slave = pty.openpty()
    path = os.ttyname(slave)
    done = threading.Event()
    commands, emulator_errors = [], []
    dropped = threading.Event()

    def emulate():
        decoder, count = Decoder(), 0
        try:
            while not done.is_set():
                if not select.select([master], [], [], .05)[0]: continue
                for frame in decoder.feed(os.read(master, 1024)):
                    commands.append((frame.command, frame.fields))
                    if frame.command == 91:
                        fields = ('OXE7.E25T-LB3E.SIMD.7AI', 'EMULATOR')
                    elif frame.command == 401:
                        fields = ('0',)+tuple(str(i) for i in range(20))
                    elif frame.command == 31:
                        count += 1
                        if count == 20:
                            dropped.set()
                            continue  # Force timeout, close and reacquisition of ownership.
                        fields = ('9999.99', '2') if count % 4 == 0 else ('2.10', '0')
                    elif frame.command == 93:
                        fields = ('-2', '200')
                    else:
                        fields = frame.fields
                    packet = encode(frame.address, frame.command, *fields)
                    # USB reads can split any frame; inject one corrupt frame as well.
                    if frame.command == 31 and count == 30:
                        os.write(master, b'{1,031,0,0,000}')
                    os.write(master, packet[:5]); time.sleep(.001)
                    os.write(master, packet[5:])
        except Exception as error:
            emulator_errors.append(str(error))

    thread = threading.Thread(target=emulate, daemon=True); thread.start()
    rclpy.init(args=['--ros-args', '-p', 'port:='+path, '-p', 'poll_rate_hz:=20.0',
                    '-p', 'monitor_rate_hz:=2.0', '-p', 'response_timeout_s:=0.05',
                    '-p', 'reconnect_delay_s:=0.3', '-p', 'target_frame:=baumer_test_base'])
    node = probe = executor = None
    measurements, monitors, poses, diagnostics = [], [], [], []
    try:
        probe = Node('baumer_test_probe')
        probe.create_subscription(BaumerMeasurement, 'baumer/measurement', measurements.append, qos_profile_sensor_data)
        probe.create_subscription(BaumerMonitor, 'baumer/live_monitor', monitors.append, qos_profile_sensor_data)
        probe.create_subscription(PoseStamped, 'baumer/sensor_pose', poses.append, qos_profile_sensor_data)
        probe.create_subscription(DiagnosticArray, 'baumer/diagnostics', diagnostics.append, 10)
        broadcaster = StaticTransformBroadcaster(probe)
        tf = TransformStamped(); tf.header.stamp = probe.get_clock().now().to_msg()
        tf.header.frame_id = 'baumer_test_base'; tf.child_frame_id = 'baumer_link'
        tf.transform.translation.x = .123; tf.transform.rotation.w = 1.
        broadcaster.sendTransform(tf)
        node = BaumerNode()
        executor = SingleThreadedExecutor(); executor.add_node(probe); executor.add_node(node)
        end = time.monotonic()+7
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.05)
        assert not emulator_errors, emulator_errors
        assert dropped.is_set()
        assert len(measurements) > 50, len(measurements)
        assert any(m.valid and abs(m.value_m-.0021) < 1e-10 for m in measurements)
        assert any(not m.valid and m.quality == 2 and math.isnan(m.value_m) for m in measurements)
        assert all(m.measurement_type == 6 and m.header.frame_id == 'baumer_link' for m in measurements)
        assert all(a.sequence < b.sequence for a, b in zip(measurements, measurements[1:]))
        assert monitors and all(m.valid and abs(m.distance_m-.2) < 1e-10 for m in monitors)
        assert poses and all(abs(p.pose.position.x-.123) < 1e-10 for p in poses)
        stamps = {(m.header.stamp.sec, m.header.stamp.nanosec) for m in measurements}
        assert any((p.header.stamp.sec, p.header.stamp.nanosec) in stamps for p in poses)
        assert diagnostics
        health = {v.key: v.value for v in diagnostics[-1].status[0].values}
        assert int(health['timeouts']) >= 1, health
        assert int(health['reconnects']) >= 2, health
        # Malformed-frame diagnostics become visible without another disconnect.
        assert int(health['protocol_errors']) >= 1, health
        assert float(health['query_reply_hz']) > 10, health
        assert float(health['valid_reply_hz']) < float(health['query_reply_hz']), health
        assert int(health['tf_dropped']) == 0, health
        assert all(cmd in (0, 20, 31, 91, 93, 401) for cmd, _ in commands), commands
        print(json.dumps(dict(result='PASS', measurements=len(measurements), poses=len(poses),
                              monitors=len(monitors), health=health), indent=2))
    finally:
        if node: node.close(); node.destroy_node()
        if probe: probe.destroy_node()
        if executor: executor.shutdown()
        if rclpy.ok(): rclpy.shutdown()
        done.set(); thread.join(timeout=1)
        os.close(master); os.close(slave)
    assert commands[-1] == (0, ('0',)), commands[-1]  # Ownership released on clean exit.


if __name__ == '__main__': main()
