"""Run with the ROS Python environment sourced; no ROS graph is created."""
import math
import unittest

from geometry_msgs.msg import PoseStamped
from board_pose_to_tf import observed_transform


class BoardPoseTests(unittest.TestCase):
    def setUp(self):
        self.pose = PoseStamped()
        self.pose.header.frame_id = 'rgb_camera_link'
        self.pose.header.stamp.sec = 100
        self.pose.header.stamp.nanosec = 123456789
        self.pose.pose.position.x = 0.12
        self.pose.pose.position.y = -0.08
        self.pose.pose.position.z = 0.45
        self.pose.pose.orientation.z = math.sin(0.3)
        self.pose.pose.orientation.w = math.cos(0.3)

    def convert(self):
        return observed_transform(self.pose, 'rgb_camera_link', 'azure_charuco_board',
                                  100_323_456_789, 5.0)

    def test_preserves_acquisition_stamp_frame_and_pose_direction(self):
        tf = self.convert()
        self.assertEqual(tf.header.stamp, self.pose.header.stamp)
        self.assertEqual(tf.header.frame_id, 'rgb_camera_link')
        self.assertEqual(tf.child_frame_id, 'azure_charuco_board')
        self.assertEqual(tf.transform.translation.x, 0.12)
        self.assertEqual(tf.transform.translation.y, -0.08)
        self.assertEqual(tf.transform.translation.z, 0.45)
        self.assertAlmostEqual(tf.transform.rotation.z, math.sin(0.3))
        self.assertAlmostEqual(tf.transform.rotation.w, math.cos(0.3))

    def test_rejects_wrong_frame(self):
        self.pose.header.frame_id = 'camera_base'
        with self.assertRaises(ValueError): self.convert()

    def test_rejects_stale_and_future_stamps(self):
        for seconds in (0, 94, 102):
            self.pose.header.stamp.sec = seconds
            if seconds == 0: self.pose.header.stamp.nanosec = 0
            with self.assertRaises(ValueError): self.convert()

    def test_rejects_invalid_pose(self):
        self.pose.pose.position.x = float('nan')
        with self.assertRaises(ValueError): self.convert()
        self.pose.pose.position.x = 0.0
        self.pose.pose.orientation.z = 0.0
        self.pose.pose.orientation.w = 0.0
        with self.assertRaises(ValueError): self.convert()


if __name__ == '__main__':
    unittest.main()
