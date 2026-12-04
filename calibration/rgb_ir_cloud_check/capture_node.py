#!/usr/bin/env python3
"""On-demand full RGB/native IR/depth snapshots. No motion, TF or calibration writes."""
import os
os.environ['OPENBLAS_NUM_THREADS'] = '1'
os.environ['OMP_NUM_THREADS'] = '1'
import argparse
from collections import deque
from datetime import datetime, timezone
import json
from pathlib import Path
import queue
import shutil
import threading
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Image, CameraInfo, CompressedImage
from std_msgs.msg import String
from std_srvs.srv import Trigger

from capture_core import BOARD, save_batch, stamp_ns


class CaptureNode(Node):
    def __init__(self, output, node_name='rgb_ir_calibration'):
        super().__init__(node_name)
        self.folder = Path(output)/datetime.now(timezone.utc).strftime('session_%Y%m%d_%H%M%S_%f')
        self.folder.mkdir(parents=True)
        (self.folder/'session.json').write_text(json.dumps(dict(board=BOARD, created_utc=datetime.now(timezone.utc).isoformat(),
            calibration_modified=False, protocol='Three matched exposures per manual board pose; no robot TF'), indent=2))
        (self.folder.parent/'latest_session.txt').write_text(str(self.folder))
        self.qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '~/status', retained)
        self.preview_pub = self.create_publisher(CompressedImage, '~/preview/compressed', retained)
        self.create_service(Trigger, '~/capture', self.capture)
        self.create_service(Trigger, '~/cancel', self.cancel_capture)
        self.create_service(Trigger, '~/health', self.health)
        self.subscriptions_active = []; self.buffers = {}; self.infos = {}; self.pairs = []
        self.cancel = threading.Event(); self.results = queue.Queue(); self.worker = None
        self.state = 'IDLE'; self.index = 0; self.completed = 0; self.accepted = 0
        self.create_timer(0.05, self.tick)
        self.publish_state('IDLE', 'Ready; image subscriptions off. Move board between capture requests.')

    def publish_state(self, state, message, **extra):
        self.state = state
        self.status = dict(state=state, message=message, session=str(self.folder),
            capture_index=self.index, completed_captures=self.completed, usable_captures=self.accepted,
            image_subscriptions_active=bool(self.subscriptions_active), calibration_modified=False, **extra)
        content = json.dumps(self.status, allow_nan=False)
        temporary = self.folder/'latest.tmp'; temporary.write_text(content)
        temporary.replace(self.folder/'latest.json')
        self.status_pub.publish(String(data=content)); self.get_logger().info(content)

    def health(self, request, response):
        response.success = True; response.message = json.dumps(self.status)
        return response

    def capture(self, request, response):
        if self.state in ('ACQUIRING', 'PROCESSING'):
            response.success = False; response.message = f'Capture already active; observe /{self.get_name()}/status'
            return response
        if shutil.disk_usage(self.folder).free < 256*1024*1024:
            response.success = False; response.message = 'Less than 256 MiB free; snapshot not started'
            return response
        self.index += 1; self.cancel.clear(); self.pairs = []; self.infos = {}
        self.buffers = {s: deque(maxlen=8) for s in ('rgb', 'ir', 'depth')}
        self.started_ns = self.get_clock().now().nanoseconds
        self.deadline = time.monotonic()+45; self.last_stamp = 0
        topics = [('rgb', CompressedImage, '/k4a/rgb/image_raw/compressed'),
                  ('ir', Image, '/k4a/ir/image_raw'), ('depth', Image, '/k4a/depth/image_raw')]
        for name, typ, topic in topics:
            self.subscriptions_active.append(self.create_subscription(typ, topic,
                lambda msg, key=name: self.receive(key, msg), self.qos))
        for name, topic in [('rgb', '/k4a/rgb/camera_info'), ('depth', '/k4a/depth/camera_info')]:
            self.subscriptions_active.append(self.create_subscription(CameraInfo, topic,
                lambda msg, key=name: self.infos.__setitem__(key, msg), self.qos))
        self.publish_state('ACQUIRING', 'Hold board still; waiting for three matched exposures', matched=0)
        response.success = True; response.message = f'Capture {self.index:03d} queued; observe /{self.get_name()}/status'
        return response

    def receive(self, name, message):
        if self.state == 'ACQUIRING' and name in self.buffers:
            self.buffers[name].append(message)

    def stop_inputs(self):
        for subscription in self.subscriptions_active:
            self.destroy_subscription(subscription)
        self.subscriptions_active = []
        self.buffers = {}; self.infos = {}

    def cancel_capture(self, request, response):
        if self.state not in ('ACQUIRING', 'PROCESSING'):
            response.success = True; response.message = 'No capture active'
            return response
        self.cancel.set()
        if self.state == 'ACQUIRING':
            self.stop_inputs(); self.pairs = []
            self.publish_state('CANCELED', 'Capture canceled; ready for another request')
        response.success = True; response.message = 'Cancellation requested'
        return response

    def process(self, pairs, folder):
        try:
            report, preview = save_batch(folder, pairs, self.cancel)
            self.results.put((report, preview, None))
        except Exception as error:
            folder.mkdir(exist_ok=True)
            (folder/'failure.json').write_text(json.dumps(dict(error=str(error), usable=False)))
            self.results.put((None, b'', str(error)))

    def tick(self):
        if self.state == 'PROCESSING':
            try:
                report, preview, error = self.results.get_nowait()
            except queue.Empty:
                return
            self.worker.join(); self.worker = None
            if error:
                self.publish_state('RETRY', error+'; raw files, if any, retained. Request another capture.')
                return
            if self.cancel.is_set():
                report['quality']['usable'] = False
                report['quality']['reasons'].append('Canceled before result delivery')
                (Path(report['path'])/'summary.json').write_text(json.dumps(report, indent=2))
            self.completed += 1; self.accepted += int(report['quality']['usable'])
            if preview:
                message = CompressedImage(); message.header.stamp = self.get_clock().now().to_msg()
                message.format = 'jpeg'; message.data = preview
                self.preview_pub.publish(message)
            self.publish_state('COMPLETE' if report['quality']['usable'] else 'RETRY',
                'Snapshot saved; board may now move' if report['quality']['usable'] else '; '.join(report['quality']['reasons']),
                capture=report)
            return
        if self.state != 'ACQUIRING':
            return
        if time.monotonic() > self.deadline:
            counts = {key: len(value) for key, value in self.buffers.items()}
            matched = len(self.pairs); self.stop_inputs(); self.pairs = []
            self.publish_state('RETRY', 'Capture timed out; no campaign state lost; request another capture',
                               received_queue_counts=counts, matched=matched)
            return
        if set(self.infos) != {'rgb', 'depth'}:
            return
        now_ns = self.get_clock().now().nanoseconds
        for depth in reversed(self.buffers['depth']):
            stamp = stamp_ns(depth.header.stamp)
            if stamp <= max(self.started_ns, self.last_stamp+350000000) or not 0 <= now_ns-stamp < 2000000000:
                continue
            irs = [m for m in self.buffers['ir'] if stamp_ns(m.header.stamp) == stamp]
            rgbs = [m for m in self.buffers['rgb'] if abs(stamp_ns(m.header.stamp)-stamp) <= 1000000]
            if not irs or not rgbs:
                continue
            rgb = min(rgbs, key=lambda m: abs(stamp_ns(m.header.stamp)-stamp))
            self.pairs.append((rgb, irs[-1], depth, self.infos['rgb'], self.infos['depth']))
            self.last_stamp = stamp
            self.publish_state('ACQUIRING', 'Matched exposure; hold board still', matched=len(self.pairs))
            break
        if len(self.pairs) == 3:
            pairs = self.pairs; self.pairs = []; self.stop_inputs()
            folder = self.folder/f'capture_{self.index:03d}'
            self.publish_state('PROCESSING', 'Image subscriptions off; checking corners and saving snapshots')
            self.worker = threading.Thread(target=self.process, args=(pairs, folder), daemon=False)
            self.worker.start()

    def close(self):
        self.cancel.set(); self.stop_inputs()
        if self.worker is not None:
            self.worker.join()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', default=str(Path.home()/'ros2_pac_ws/calibration_data/rgb_ir'))
    args, ros_args = parser.parse_known_args()
    cv2.setNumThreads(1); rclpy.init(args=ros_args); node = CaptureNode(args.output)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
