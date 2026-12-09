"""Exercise the real capture executable against mock ROS scene/TF/LiDAR services.

Run with ROS_LOCALHOST_ONLY=1 and an unused ROS_DOMAIN_ID; never on the robot domain.
Argument: path to the freshly built capture_cut_environment_node executable.
"""
import os
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point, Pose, TransformStamped
from hb_robot_interfaces.msg import TaskState
from hb_robot_interfaces.srv import CaptureCutEnvironment
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from shape_msgs.msg import Mesh, MeshTriangle
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster


class ProfileEnvironmentTest(unittest.TestCase):
    def test_shared_capture_modes(self):
        self.assertEqual(os.environ.get('ROS_LOCALHOST_ONLY'), '1')
        self.assertNotEqual(os.environ.get('ROS_DOMAIN_ID', '0'), '0')
        rclpy.init()
        peer = Node('robot_state_publisher')
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(peer)
        temporary = tempfile.TemporaryDirectory()
        folder = Path(temporary.name)
        mesh_path = folder / 'tetra.stl'
        vertices = [(0., 0., 0.), (.02, 0., 0.), (0., .02, 0.), (0., 0., .02)]
        facets = [(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)]
        mesh_path.write_bytes(b'test'.ljust(80, b'\0') + struct.pack('<I', 4) + b''.join(
            struct.pack('<12fH', 0., 0., 1., *(v for i in f for v in vertices[i]), 0)
            for f in facets))
        links = ['robot_mount', 'ur10e_shoulder_link', 'ur10e_upper_arm_link',
                 'ur10e_forearm_link', 'ur10e_wrist_1_link', 'ur10e_wrist_2_link',
                 'ur10e_wrist_3_link', 'ur10e_bracket_link', 'ur10e_torch_link']
        urdf = '<robot name="fixture"><link name="world"/>'
        for link in links:
            urdf += (f'<link name="{link}"><collision><geometry><mesh filename="{mesh_path}"/>'
                     f'</geometry></collision></link><joint name="{link}_fixed" type="fixed">'
                     f'<parent link="world"/><child link="{link}"/></joint>')
        peer.declare_parameter('robot_description', urdf + '</robot>')
        state = TaskState(geometry_version=1, pose_version=2, scene_version=3,
                          scene_valid=False, imu_stable=True, supervision_valid=True)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        state_pub = peer.create_publisher(TaskState, '/task_state', qos)
        cloud_pub = peer.create_publisher(PointCloud2, '/hb_robot_lidar/cloud', 5)
        objects, applications = {}, []
        lock = threading.Lock()

        def get_scene(request, response):
            with lock:
                response.scene.world.collision_objects = list(objects.values())
            return response

        def apply_scene(request, response):
            with lock:
                applications.append(request.scene)
                for obj in request.scene.world.collision_objects:
                    if obj.operation == CollisionObject.REMOVE:
                        objects.pop(obj.id, None)
                    else:
                        objects[obj.id] = obj
            response.success = True
            return response

        peer.create_service(GetPlanningScene, '/get_planning_scene', get_scene)
        peer.create_service(ApplyPlanningScene, '/apply_planning_scene', apply_scene)
        broadcaster = StaticTransformBroadcaster(peer)
        transforms = []
        for frame in links + ['camera_base', 'lidar']:
            tf = TransformStamped()
            tf.header.frame_id, tf.child_frame_id = 'world', frame
            tf.header.stamp = peer.get_clock().now().to_msg()
            tf.transform.rotation.w = 1.
            tf.transform.translation.x = 0. if frame == 'lidar' else (-.8 if frame == 'camera_base' else .5)
            transforms.append(tf)
        broadcaster.sendTransform(transforms)
        # Robot, camera, future workpiece, distant obstacle. Only the latter two
        # survive the robot-only capture; accepted-cut mode removes the workpiece.
        points = [(.505, .005, .005), (-.8, .01, .01), (.81, .03, .03), (1.51, .03, .03)]
        cloud_until, cloud_period, last_cloud = float('inf'), 0., 0.

        def publish():
            nonlocal last_cloud
            state.header.stamp = peer.get_clock().now().to_msg()
            state_pub.publish(state)
            steady = time.monotonic()
            if steady > cloud_until or steady-last_cloud < cloud_period:
                return
            last_cloud = steady
            msg = PointCloud2(height=1, width=len(points), point_step=12, row_step=12*len(points))
            msg.header.frame_id, msg.header.stamp = 'lidar', state.header.stamp
            msg.fields = [PointField(name=n, offset=i*4, datatype=PointField.FLOAT32, count=1)
                          for i, n in enumerate('xyz')]
            msg.data = b''.join(struct.pack('<3f', *p) for p in points)
            cloud_pub.publish(msg)

        peer.create_timer(.04, publish)
        profile_client = peer.create_client(CaptureCutEnvironment, '/capture_profile_environment')
        cut_client = peer.create_client(CaptureCutEnvironment, '/capture_cut_environment')
        clear_client = peer.create_client(Trigger, '/clear_cut_environment')
        thread = threading.Thread(target=executor.spin)
        thread.start()
        log = (folder / 'node.log').open('w+')
        process = subprocess.Popen([sys.argv[1], '--ros-args', '-p', 'capture_duration_s:=0.5',
                                    '-p', 'voxel_size_m:=0.05', '-p', 'min_voxel_scans:=2'],
                                   stdout=log, stderr=log)

        def call(client, request=None):
            self.assertTrue(client.wait_for_service(timeout_sec=10))
            future = client.call_async(request or CaptureCutEnvironment.Request())
            ready = threading.Event()
            future.add_done_callback(lambda _: ready.set())
            self.assertTrue(ready.wait(15), 'capture response timeout')
            return future.result()

        def workpiece():
            obj = CollisionObject(id='wk_workpiece_collision')
            obj.header.frame_id = 'world'
            obj.pose.orientation.w = 1.
            mesh = Mesh(vertices=[Point(x=x, y=y, z=z) for z in (-.1, .1)
                                  for x, y in ((.7, -.2), (1., -.2), (1., .2), (.7, .2))],
                        triangles=[MeshTriangle(vertex_indices=t) for t in
                                   ([0, 1, 2], [0, 2, 3], [4, 6, 5], [4, 7, 6])])
            pose = Pose(); pose.orientation.w = 1.
            obj.meshes, obj.mesh_poses = [mesh], [pose]
            return obj

        try:
            self.assertTrue(profile_client.wait_for_service(timeout_sec=10))
            time.sleep(.3)
            first = call(profile_client)
            self.assertTrue(first.success, first.message)
            self.assertEqual(first.occupied_voxels, 2)
            self.assertTrue(first.environment_id.startswith('profile_environment_'))
            for box in objects[first.environment_id].primitives:
                self.assertEqual(list(box.dimensions), [.02, .02, .02])
            self.assertEqual(len(objects), 1)

            # Normal mode still denies a scene without authorization/workpiece.
            denied = call(cut_client)
            self.assertFalse(denied.success)
            self.assertEqual(len(applications), 1)
            state.scene_valid = True
            time.sleep(.15)
            missing = call(cut_client, CaptureCutEnvironment.Request(
                geometry_version=1, pose_version=2, scene_version=3))
            self.assertFalse(missing.success)
            self.assertIn('Missing accepted workpiece', missing.message)
            self.assertEqual(len(applications), 1)
            state.scene_valid = False
            with lock:
                objects['wk_workpiece_collision'] = workpiece()
            again = call(profile_client)
            self.assertTrue(again.success, again.message)
            self.assertEqual(again.occupied_voxels, 2, 'Old workpiece must not mask inspection returns')
            self.assertNotIn(first.environment_id, objects)

            state.scene_valid = True
            time.sleep(.15)
            cut = call(cut_client, CaptureCutEnvironment.Request(
                geometry_version=1, pose_version=2, scene_version=3))
            self.assertTrue(cut.success, cut.message)
            self.assertEqual(cut.occupied_voxels, 1)
            self.assertNotIn(again.environment_id, objects)
            for box in objects[cut.environment_id].primitives:
                self.assertEqual(list(box.dimensions), [.05, .05, .05])
            self.assertIn('wk_workpiece_collision', objects)

            state.imu_stable = False
            time.sleep(.15)
            count = len(applications)
            unstable = call(profile_client)
            self.assertFalse(unstable.success, 'Inspection mode must retain supervision')
            self.assertEqual(len(applications), count)
            cleared = call(clear_client, Trigger.Request())
            self.assertTrue(cleared.success, cleared.message)
            self.assertEqual(set(objects), {'wk_workpiece_collision'})

            # Bursty LiDAR while supervision remains fresh: the same useful
            # 1.2 s burst must fail the normal 1.8 s span and pass an explicitly
            # relaxed 0.8 s span. Count, robot filtering and scene checks stay on.
            state.imu_stable = True
            cloud_period = .09
            for allowance, expected in ((.2, False), (1.2, True)):
                process.terminate(); process.wait(timeout=8)
                time.sleep(.5)
                cloud_until = float('inf')
                process = subprocess.Popen([sys.argv[1], '--ros-args',
                    '-p', 'capture_duration_s:=2.0', '-p', 'estimated_hz:=10.0',
                    '-p', 'scan_lenience:=12', '-p', f'scan_span_lenience_s:={allowance}',
                    '-p', 'min_voxel_scans:=2'], stdout=log, stderr=log)
                self.assertTrue(profile_client.wait_for_service(timeout_sec=10))
                time.sleep(.8)
                cloud_until = time.monotonic()+1.4
                burst = call(profile_client)
                self.assertEqual(burst.success, expected, burst.message)
                if expected:
                    self.assertEqual(burst.occupied_voxels, 2)
                else:
                    self.assertIn('failed=scan_span', burst.message)
        finally:
            process.terminate()
            process.wait(timeout=8)
            executor.shutdown(); thread.join(); peer.destroy_node(); rclpy.shutdown()
            log.seek(0); print(log.read()); log.close(); temporary.cleanup()


if __name__ == '__main__':
    unittest.main(argv=[sys.argv[0]], verbosity=2)
