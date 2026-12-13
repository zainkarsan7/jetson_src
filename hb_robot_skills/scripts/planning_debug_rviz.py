#!/usr/bin/env python3
"""Launch a motion-free RViz viewer in WSL on debugger domain 217."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile
import time
import yaml

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', default=str(Path(__file__).resolve().parents[1] / 'config' / 'planning_debugger.rviz'))
    p.add_argument('--timeout', type=float, default=60.)
    args = p.parse_args()
    os.environ['ROS_DOMAIN_ID'] = '217'
    import rclpy
    from rcl_interfaces.srv import GetParameters
    rclpy.init();node = rclpy.create_node('planning_debug_viewer_setup')
    try:
        client = node.create_client(GetParameters, '/cut_planning_debugger/get_parameters')
        deadline = time.monotonic() + args.timeout
        while not client.wait_for_service(timeout_sec=1.):
            if time.monotonic() >= deadline:
                raise TimeoutError('Debugger discovery timed out; check domain 217 on both machines')
        future = client.call_async(GetParameters.Request(names=['robot_description', 'robot_description_semantic']))
        rclpy.spin_until_future_complete(node, future, timeout_sec=max(.1, deadline-time.monotonic()))
        if not future.done():
            raise TimeoutError('Debugger model response timeout')
        values = [p.string_value for p in future.result().values]
        if not all(values):
            raise RuntimeError('Debugger returned empty model')
    finally:
        node.destroy_node();rclpy.shutdown()
    config = Path(args.config)
    if not config.exists():
        from ament_index_python.packages import get_package_share_directory
        config = Path(get_package_share_directory('hb_robot_skills')) / 'config' / 'planning_debugger.rviz'
    with tempfile.TemporaryDirectory(prefix='planning-debug-rviz-') as tmp:
        params = Path(tmp) / 'model.yaml'
        params.write_text(yaml.safe_dump({'/**': {'ros__parameters': dict(zip(['robot_description','robot_description_semantic'], values))}}))
        return subprocess.call(['rviz2', '-d', str(config), '--ros-args', '--params-file', str(params)])

if __name__ == '__main__':
    raise SystemExit(main())
