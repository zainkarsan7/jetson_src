#!/usr/bin/env python3
"""Passive two-MPU tilt diagnostics. Never publishes TF or stability permission."""
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import Imu
from geometry_msgs.msg import QuaternionStamped
from std_srvs.srv import Trigger
from hb_robot_awp.msg import TiltSample
from attitude_filter import AttitudeFilter, rotate, rpy


class AttitudeNode(Node):
    def __init__(self):
        super().__init__('awp_attitude')
        gain = self.declare_parameter('correction_gain', 1.0).value
        calibration = self.declare_parameter('calibration_s', 2.0).value
        max_gap = self.declare_parameter(
            'max_sample_gap_s', 0.3, ParameterDescriptor(read_only=True)).value
        if not math.isfinite(max_gap) or not 0.01 <= max_gap <= 0.5:
            raise ValueError('max_sample_gap_s must be between 0.01 and 0.5 seconds')
        self.max_age = self.declare_parameter('max_sample_age_s', 0.3).value
        if not math.isfinite(self.max_age) or not 0 < self.max_age <= 1:
            raise ValueError('Invalid max_sample_age_s')
        self.channels = []
        fixed_mount = ParameterDescriptor(read_only=True)
        self.platform_frame = self.declare_parameter('platform_frame', 'HB_carriage', fixed_mount).value
        if not self.platform_frame:
            raise ValueError('platform_frame must identify the physical platform axes')
        # "base" in the existing parameter names means the physical platform,
        # not ur10e_base or ur10e_base_link (the arm is wall-mounted).
        # Confirmed mount: sensor +X -> platform +Y, sensor +Y -> platform -X.
        base_from_sensor = [0., 0., math.sqrt(0.5), math.sqrt(0.5)]
        for name, default in [('imu_1', '/mpu6050/imu'), ('imu_2', '/mpu6050_2/imu')]:
            topic = self.declare_parameter(name+'_topic', default).value
            xyzw = self.declare_parameter(name+'_base_from_sensor_xyzw', base_from_sensor, fixed_mount).value
            q = np.asarray([xyzw[3], *xyzw[:3]], dtype=float) if len(xyzw) == 4 else np.zeros(4)
            if not np.isfinite(q).all() or abs(np.linalg.norm(q)-1) > 1e-3:
                raise ValueError('Mount quaternion must be finite and unit length')
            self.get_logger().info(f'{name}: platform_frame={self.platform_frame} base_from_sensor_xyzw={list(xyzw)}')
            channel = dict(name=name, filter=AttitudeFilter(gain, calibration, max_dt=max_gap), mount=q,
                           rx=None, source_age=0., stamp=None, count=0)
            channel['pub'] = self.create_publisher(TiltSample, '~/'+name, qos_profile_sensor_data)
            channel['orientation_pub'] = self.create_publisher(
                QuaternionStamped, '~/'+name+'/orientation', qos_profile_sensor_data)
            channel['sub'] = self.create_subscription(Imu, topic, lambda m, c=channel: self.receive(c, m), qos_profile_sensor_data)
            self.channels.append(channel)
        self.create_service(Trigger, '~/zero', self.zero)
        self.create_timer(0.05, self.publish)

    def receive(self, c, m):
        stamp = m.header.stamp.sec + 1e-9*m.header.stamp.nanosec
        age = self.get_clock().now().nanoseconds*1e-9 - stamp
        f = c['filter']
        if not math.isfinite(age) or not -0.005 <= age <= self.max_age:
            f.valid = False; f.status = 'Source timestamp stale or future'; return
        a = m.linear_acceleration; g = m.angular_velocity
        c['rx'], c['source_age'], c['stamp'] = time.monotonic(), max(0., age), m.header.stamp
        c['count'] += 1
        f.update(stamp, rotate(c['mount'], [a.x, a.y, a.z]), rotate(c['mount'], [g.x, g.y, g.z]))

    def fresh(self, c):
        return c['rx'] is not None and c['source_age']+time.monotonic()-c['rx'] <= self.max_age

    def zero(self, request, response):
        response.success = all(c['filter'].valid and self.fresh(c) for c in self.channels)
        if response.success:
            for c in self.channels: c['filter'].zero()
        response.message = ('Both relative tilt references set' if response.success else
                            '; '.join(f"{c['name']}: valid={c['filter'].valid} "
                                      f"fresh={self.fresh(c)} status={c['filter'].status}"
                                      for c in self.channels))
        return response

    def publish(self):
        for c in self.channels:
            f = c['filter']; m = TiltSample()
            if c['stamp'] is not None: m.header.stamp = c['stamp']  # preserve actual sample age
            m.header.frame_id = self.platform_frame
            m.calibration_generation = f.calibration_generation
            m.sensor = c['name']; m.samples = c['count']; m.valid = f.valid and self.fresh(c)
            m.calibrated = f.calibrated; m.gravity_used = f.gravity_used
            m.source_age_ms = 1000*(c['source_age']+time.monotonic()-c['rx']) if c['rx'] is not None else float('inf')
            m.dt_s = float(f.dt); m.status = f.status if self.fresh(c) else 'Raw sample missing/stale'
            m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z = map(float, f.q)
            for target, values in [(m.rpy_rad, rpy(f.q)), (m.delta_rpy_rad, f.delta()), (m.gyro_bias_rad_s, f.bias)]:
                target.x, target.y, target.z = map(float, values)
            c['pub'].publish(m)
            # Absolute filtered attitude: changing the experiment's zero must not
            # change a previously captured workpiece attitude reference. Never TF.
            if m.valid and m.calibrated:
                orientation = QuaternionStamped()
                orientation.header = m.header
                orientation.quaternion = m.orientation
                c['orientation_pub'].publish(orientation)


def main():
    rclpy.init(); node = AttitudeNode()
    try: rclpy.spin(node)
    finally: node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__': main()
