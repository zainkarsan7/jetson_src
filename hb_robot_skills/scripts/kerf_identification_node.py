#!/usr/bin/env python3
"""Optional offline ROS adapter. Production InspectCut owns the engine in-process."""
import dataclasses
import threading
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import CompressedImage, CameraInfo
from visualization_msgs.msg import MarkerArray
from hb_robot_interfaces.msg import KerfObservation, KerfProcessHistory, KerfIdentification, KerfLaserProfile
from kerf_identification_engine import KerfIdentificationEngine
from kerf_surface_support import Config

class KerfIdentificationNode(Node):
    def __init__(self):
        super().__init__('kerf_identification')
        defaults = {'acceptance_threshold': .8, 'support_policy': 'extremity_inboard', 'flange_lead_in_m': .008, 'flange_retry_extra_inboard_m': .001, 'gap_weight': .5,
                    'laser.min_gap_readings': 3, 'laser.min_gap_fraction': .6,
                    'laser.min_assessed_readings': 5, 'laser.accumulate_scans': True,
                    'process.retrospective_mapping': True, 'process.max_pose_bracket_s': .5,
                    'process.max_delivery_lag_s': 2., 'voltage.median_window_s': .3,
                    'bin_size_m': .002, 'voltage.enabled': False,
                    'voltage.source': 'raw_analog', 'voltage.target': 4., 'voltage.half_width': 2.,
                    'voltage.policy': 'above_idle', 'voltage.noise_floor_v': .2, 'voltage.max_v': 10.,
                    'endpoint_unknown_max_m': .004, 'endpoint_process_unknown_max_m': .006,
                    'flange_endpoint_unlocated_max_m': .010}
        defaults.update({'surface.'+f.name: getattr(Config(), f.name) for f in dataclasses.fields(Config)})
        parameters = {key: self.declare_parameter(key, value).value for key, value in defaults.items()}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        outputs = {name: self.create_publisher(kind, topic, qos) for name,kind,topic in (
            ('result_pub', KerfIdentification, '~/result'),
            ('overlay_pub', CompressedImage, '~/pixel_overlay/compressed'),
            ('main_overlay_pub', CompressedImage, '/inspect_cut_server/diagnostics/pixel_overlay/compressed'),
            ('marker_pub', MarkerArray, '/inspect_cut_server/diagnostics/bins'),
            ('strip_pub', CompressedImage, '~/strip/compressed'),
            ('depth_pub', CompressedImage, '/inspect_cut_server/diagnostics/depth_residual/compressed'),
            ('info_pub', CameraInfo, '~/camera_info'))}
        self.engine = KerfIdentificationEngine(parameters, outputs, self.get_logger())
        self.observations = self.create_subscription(KerfObservation, '/inspect_cut_server/observations',
            self.engine.enqueue, QoSProfile(depth=4, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.process = self.create_subscription(KerfProcessHistory, '/cut_profile/kerf_process_history',
            self.engine.history, QoSProfile(depth=16,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.laser_sub = self.create_subscription(KerfLaserProfile, '/inspect_cut_server/laser_profile',
            self.engine.laser, QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.timer = self.create_timer(1., self.engine.republish_results)
        self.engine.worker = threading.Thread(target=self.engine.run, daemon=True)
        self.engine.worker.start()
        self.get_logger().info('Offline kerf adapter active; do not launch beside production InspectCut')

def main():
    rclpy.init(); node = KerfIdentificationNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.engine.close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__ == '__main__': main()
