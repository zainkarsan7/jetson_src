"""Exercise the real publishing timer and generated ROS message setters."""
from pathlib import Path
import sys
import pytest
import rclpy
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
from attitude_node import AttitudeNode


@pytest.fixture
def node(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '231')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    rclpy.init()
    instance = AttitudeNode()
    try:
        yield instance
    finally:
        instance.destroy_node()
        rclpy.shutdown()


def test_timer_before_any_input_remains_alive_and_invalid(node):
    node.publish()
    rclpy.spin_once(node, timeout_sec=0.1)
    result = node.zero(Trigger.Request(), Trigger.Response())
    assert not result.success
    assert all(not c['filter'].valid for c in node.channels)


def test_first_imu_then_timer_does_not_exit_on_integer_zero(node):
    sample = Imu()
    sample.header.stamp = node.get_clock().now().to_msg()
    sample.linear_acceleration.z = 9.81
    for channel in node.channels:
        node.receive(channel, sample)
        assert channel['count'] == 1
        assert type(channel['filter'].dt) is float
        assert channel['filter'].dt == 0.0
    node.publish()  # Previously raised TiltSample.dt_s AssertionError here.
    rclpy.spin_once(node, timeout_sec=0.1)
    assert not node.zero(Trigger.Request(), Trigger.Response()).success


def test_orientation_prior_is_absolute_and_not_published_when_invalid(node):
    class Capture:
        def __init__(self): self.messages = []
        def publish(self, message): self.messages.append(message)

    channel = node.channels[0]
    output = Capture()
    channel['orientation_pub'] = output
    node.publish()
    assert output.messages == []
    sample = Imu()
    sample.header.stamp = node.get_clock().now().to_msg()
    sample.linear_acceleration.z = 9.81
    node.receive(channel, sample)
    attitude = channel['filter']
    attitude.valid = True
    attitude.calibrated = True
    attitude.zero()
    node.publish()
    assert len(output.messages) == 1
    message = output.messages[0]
    assert message.header.stamp == sample.header.stamp
    assert message.header.frame_id == 'HB_carriage'
    assert message.quaternion.w == float(attitude.q[0])
    attitude.valid = False
    node.publish()
    assert len(output.messages) == 1
