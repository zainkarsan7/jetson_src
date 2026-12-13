#!/usr/bin/env python3
"""Read-only full-scene snapshot or bag input exporter for cut_planning_debugger.
No action client, motion, scene write, process command or bag recording.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time


def write_fixture(out, messages, manifest):
    from rclpy.serialization import serialize_message
    out.mkdir(parents=True, exist_ok=False)
    for name, msg in messages.items():
        (out / (name + '.cdr')).write_bytes(serialize_message(msg))
    for name in ('robot_description', 'robot_description_semantic'):
        value = manifest.pop(name, None)
        if value:
            (out / ('robot.urdf' if name == 'robot_description' else 'robot.srdf')).write_text(value)
    manifest['files_sha256'] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in out.iterdir()}
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(json.dumps(manifest, indent=2))


def from_bag(args):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = {args.estimate_topic: 'estimate', args.camera_info_topic: 'camera_info'}
    missing = [x for x in wanted if x not in types]
    if missing:
        raise RuntimeError('Missing bag topics: ' + ', '.join(missing))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(wanted) + ['/tf_static']))
    static = []
    messages, stamps = {}, {}
    while reader.has_next():
        topic, payload, stamp = reader.read_next()
        if args.time_ns and stamp > args.time_ns:
            continue
        if topic == '/tf_static':
            static.extend(deserialize_message(payload, get_message(types[topic])).transforms)
            continue
        key = wanted[topic]
        messages[key] = deserialize_message(payload, get_message(types[topic]))
        stamps[key] = stamp
    if len(messages) != 2:
        raise RuntimeError('No messages at requested time')
    import rclpy
    from tf2_ros import Buffer
    rclpy.init()
    try:
        buffer = Buffer()
        for transform in static:
            buffer.set_transform_static(transform, 'bag')
        messages['camera_extrinsic'] = buffer.lookup_transform(args.camera_link, messages['camera_info'].header.frame_id, rclpy.time.Time())
    finally:
        rclpy.shutdown()
    # Explicitly partial. Full scene export must come from GetPlanningScene,
    # including ACM, padding, fixed transforms, attached objects and state.
    write_fixture(Path(args.output), messages, dict(
        schema=1, scene_scope='workpiece_only', source_bag=str(Path(args.bag).resolve()),
        message_times_ns=stamps, limitation='Environment and recorded robot model absent; explicit opt-in required.',
        created_unix=time.time()))


def live(args):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from moveit_msgs.srv import GetPlanningScene
    from moveit_msgs.msg import PlanningSceneComponents
    from hb_robot_interfaces.msg import ProfileEstimate
    from sensor_msgs.msg import CameraInfo
    from rcl_interfaces.srv import GetParameters
    rclpy.init()
    node = rclpy.create_node('planning_debug_snapshot')
    messages = {}
    def save(key):
        return lambda msg: messages.__setitem__(key, msg)
    subs = [node.create_subscription(ProfileEstimate, args.estimate_topic, save('estimate'),
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            node.create_subscription(CameraInfo, args.camera_info_topic, save('camera_info'),
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))]
    deadline = time.monotonic() + args.timeout
    def call(client, request):
        while not client.wait_for_service(timeout_sec=.2):
            if time.monotonic() >= deadline:
                raise TimeoutError('Read-only service unavailable: ' + client.srv_name)
        future = client.call_async(request)
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not future.done():
            raise TimeoutError('Snapshot service reply timeout')
        return future.result()
    try:
        pc = node.create_client(GetParameters, args.model_node + '/get_parameters')
        params = call(pc, GetParameters.Request(names=['robot_description', 'robot_description_semantic']))
        model = [v.string_value for v in params.values]
        if not all(model):
            raise RuntimeError('MoveGroup did not provide URDF/SRDF')
        while len(messages) < 2 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if len(messages) < 2:
            raise TimeoutError('Need accepted ProfileEstimate and RGB CameraInfo; no fresh images required')
        client = node.create_client(GetPlanningScene, args.scene_service)
        req = GetPlanningScene.Request()
        req.components.components = 1023  # All ten defined scene components.
        scene = call(client, req).scene
        ids = [obj.id for obj in scene.world.collision_objects]
        if scene.is_diff or 'wk_workpiece_collision' not in ids or not scene.robot_state.joint_state.name:
            raise RuntimeError('Scene is incomplete or lacks the committed workpiece/robot state')
        from tf2_ros import Buffer, TransformListener
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if buffer.can_transform(args.camera_link, messages['camera_info'].header.frame_id, rclpy.time.Time()):
                break
        messages['camera_extrinsic'] = buffer.lookup_transform(args.camera_link, messages['camera_info'].header.frame_id, rclpy.time.Time())
        messages['scene'] = scene
        write_fixture(Path(args.output), messages, dict(
            schema=1, scene_scope='full_snapshot', source='GetPlanningScene',
            created_unix=time.time(), collision_objects=ids,
            estimate_topic=args.estimate_topic, camera_info_topic=args.camera_info_topic,
            robot_description=model[0], robot_description_semantic=model[1]))
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', required=True)
    p.add_argument('--bag', help='Export estimate/intrinsics only; deliberately labelled workpiece_only')
    p.add_argument('--time-ns', type=int, default=0)
    p.add_argument('--estimate-topic', default='/profile_inspection/accepted_estimate')
    p.add_argument('--camera-info-topic', default='/k4a/rgb/camera_info')
    p.add_argument('--camera-link', default='camera_visor')
    p.add_argument('--scene-service', default='/get_planning_scene')
    p.add_argument('--model-node', default='/move_group')
    p.add_argument('--timeout', type=float, default=30.)
    args = p.parse_args()
    if Path(args.output).exists():
        p.error('Output must be a new directory; fixtures are immutable')
    if args.bag:
        from_bag(args)
    else:
        live(args)

if __name__ == '__main__':
    main()
