#!/usr/bin/env python3
"""Publish an observed board TF once per PoseStamped, at acquisition time."""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


def observed_transform(message, camera_frame, board_frame, now_ns, max_age_s):
    """Validate an observation without extrapolating it or replacing its stamp."""
    if message.header.frame_id != camera_frame:
        raise ValueError(f'Expected frame {camera_frame}, got {message.header.frame_id}')
    stamp = message.header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        raise ValueError('Invalid acquisition timestamp')
    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    age_s = (now_ns - stamp_ns) / 1e9
    if stamp_ns <= 0 or age_s < -0.05 or age_s > max_age_s:
        raise ValueError(f'Board observation timestamp invalid/stale: age_s={age_s:.3f}')
    p, q = message.pose.position, message.pose.orientation
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
    if not all(math.isfinite(value) for value in values):
        raise ValueError('Non-finite board pose')
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if abs(norm - 1.0) > 0.01:
        raise ValueError(f'Invalid quaternion norm: {norm}')
    result = TransformStamped()
    result.header.stamp = stamp
    result.header.frame_id = camera_frame
    result.child_frame_id = board_frame
    result.transform.translation.x = p.x
    result.transform.translation.y = p.y
    result.transform.translation.z = p.z
    result.transform.rotation.x = q.x / norm
    result.transform.rotation.y = q.y / norm
    result.transform.rotation.z = q.z / norm
    result.transform.rotation.w = q.w / norm
    return result


class BoardPoseToTF(Node):
    def __init__(self):
        super().__init__('azure_board_pose_to_tf')
        self.declare_parameter('pose_topic', '/handeye_detector/target_pose')
        self.declare_parameter('camera_frame', 'rgb_camera_link')
        self.declare_parameter('board_frame', 'azure_charuco_board')
        self.declare_parameter('max_age_s', 5.0)
        self.camera_frame = self.get_parameter('camera_frame').value
        self.board_frame = self.get_parameter('board_frame').value
        self.max_age_s = float(self.get_parameter('max_age_s').value)
        if any(not f or f.startswith('/') for f in (self.camera_frame, self.board_frame)):
            raise ValueError('TF frame names must be nonempty and have no leading slash')
        if self.camera_frame == self.board_frame:
            raise ValueError('Camera and board frames must differ')
        if not math.isfinite(self.max_age_s) or self.max_age_s <= 0:
            raise ValueError('max_age_s must be positive and finite')
        self.broadcaster = TransformBroadcaster(self)
        self.subscription = self.create_subscription(
            PoseStamped, self.get_parameter('pose_topic').value,
            self.on_pose, qos_profile_sensor_data)
        self.announced = False
        self.get_logger().info(
            f'Waiting for board observations: {self.camera_frame} -> {self.board_frame}; '
            'preserving image timestamps; no camera mount transform is published')

    def on_pose(self, message):
        try:
            transform = observed_transform(message, self.camera_frame, self.board_frame,
                                           self.get_clock().now().nanoseconds, self.max_age_s)
        except ValueError as error:
            self.get_logger().warning(str(error), throttle_duration_sec=5.0)
            return
        self.broadcaster.sendTransform(transform)
        if not self.announced:
            self.get_logger().info('First valid board TF published; board detection is available')
            self.announced = True


def main():
    rclpy.init()
    node = BoardPoseToTF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
