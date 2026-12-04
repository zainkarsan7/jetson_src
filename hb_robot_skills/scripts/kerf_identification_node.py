#!/usr/bin/env python3
"""Passive bounded RGB-D/process kerf identification; no services/actions to hardware."""
import os
for _key in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[_key] = '1'
import collections
import dataclasses
import threading
import time
import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import CompressedImage, CameraInfo
from hb_robot_interfaces.msg import (KerfObservation, KerfProcessHistory,
                                     KerfIdentification, KerfIdentificationBin)
from kerf_surface_support import (Config, analyse_observation, image_array, transform_matrix,
                                  fuse_support, project, process_support)


def xyz(p): return [p.x, p.y, p.z]
def matrix(p):
    t = p.position if hasattr(p, 'position') else p.translation
    q = p.orientation if hasattr(p, 'orientation') else p.rotation
    return transform_matrix(xyz(t), [q.x, q.y, q.z, q.w])
def ns(t): return int(t.sec)*1000000000+int(t.nanosec)
def number(value): return float('nan') if value is None else float(value)


class KerfIdentificationNode(Node):
    def __init__(self):
        super().__init__('kerf_identification')
        cv2.setNumThreads(1)
        values = {f.name: self.declare_parameter('surface.'+f.name, getattr(Config(), f.name)).value
                  for f in dataclasses.fields(Config)}
        self.cfg = Config(**values)
        self.bin_size = float(self.declare_parameter('bin_size_m', .002).value)
        self.voltage_enabled = bool(self.declare_parameter('voltage.enabled', False).value)
        self.voltage_source = str(self.declare_parameter('voltage.source', 'raw_analog').value)
        self.voltage_target = float(self.declare_parameter('voltage.target', 3.5).value)
        self.voltage_half_width = float(self.declare_parameter('voltage.half_width', .5).value)
        if self.voltage_source not in ('raw_analog', 'arc_voltage') or not math.isfinite(self.voltage_target) or not (
                math.isfinite(self.voltage_half_width) and self.voltage_half_width > 0):
            raise ValueError('Invalid voltage support settings')
        if not .0005 <= self.bin_size <= .01: raise ValueError('Invalid bin_size_m')
        self.cv = threading.Condition(); self.queue = collections.deque(); self.stopping = False
        self.histories = collections.OrderedDict(); self.revision = 0; self.dropped = 0
        self.groups = collections.OrderedDict()
        output_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        input_qos = QoSProfile(depth=4, reliability=ReliabilityPolicy.BEST_EFFORT)
        history_qos = QoSProfile(depth=16, reliability=ReliabilityPolicy.BEST_EFFORT,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.result_pub = self.create_publisher(KerfIdentification, '~/result', output_qos)
        self.overlay_pub = self.create_publisher(CompressedImage, '~/pixel_overlay/compressed', output_qos)
        self.strip_pub = self.create_publisher(CompressedImage, '~/strip/compressed', output_qos)
        self.info_pub = self.create_publisher(CameraInfo, '~/camera_info', output_qos)
        self.observations = self.create_subscription(KerfObservation, '/inspect_cut_server/observations', self.enqueue, input_qos)
        self.process = self.create_subscription(KerfProcessHistory, '/cut_profile/kerf_process_history', self.history, history_qos)
        self.worker = threading.Thread(target=self.run, name='kerf_surface_worker', daemon=True); self.worker.start()
        self.get_logger().info('Kerf identification enabled: RGB + local measured depth + matched process history; '
                               'through-thickness NOT_ASSESSED; voltage scoring '+('enabled' if self.voltage_enabled else 'disabled'))

    def enqueue(self, message):
        with self.cv:
            if len(self.queue) >= 4:
                self.queue.popleft(); self.dropped += 1
            self.queue.append((message, time.monotonic())); self.cv.notify()

    def history(self, message):
        if len(message.samples) > 2400: return
        key = (message.cut_id, message.plan_id, message.feature_id, message.execution_version,
               ns(message.header.stamp))
        with self.cv:
            old = self.histories.get(key)
            if old and ns(old.header.stamp) >= ns(message.header.stamp): return
            self.histories[key] = message; self.histories.move_to_end(key)
            while len(self.histories) > 16: self.histories.popitem(last=False)
            self.revision += 1; self.cv.notify()

    def run(self):
        seen_revision = 0
        while True:
            with self.cv:
                self.cv.wait_for(lambda: self.stopping or self.queue or seen_revision != self.revision, timeout=.5)
                if self.stopping: return
                item = self.queue.popleft() if self.queue else None
                revision = self.revision
            try:
                if item: self.consume(*item)
                if revision != seen_revision:
                    for group in list(self.groups.values()): self.publish_result(group)
                seen_revision = revision
            except Exception as error:
                self.get_logger().warning('[KERF IDENTIFICATION] frame excluded: '+str(error))

    def consume(self, ob, received):
        began = time.monotonic()
        if not ob.inspection_id: raise ValueError('Observation has no inspection identity; rebuild InspectCut')
        if not ob.cut_id or not ob.feature_name: raise ValueError('Missing observation scope')
        key = (ob.inspection_id, ob.cut_id, ob.feature_name, ob.source_plan_id,
               ob.source_execution_version, ob.geometry_version, ob.pose_version, ob.local_context.context_id)
        group = self.groups.get(key)
        if group and ns(ob.header.stamp) in group['stamps']: return
        rgb, depth = image_array(ob.rgb), image_array(ob.depth)
        info = ob.camera_info
        if rgb.shape[:2] != depth.shape or depth.shape != (info.height, info.width):
            raise ValueError('Aligned RGB/depth/calibration dimensions disagree')
        if ob.camera_pose.header.frame_id != ob.header.frame_id or ob.camera_pose.child_frame_id != info.header.frame_id:
            raise ValueError('Observation/calibration TF frames disagree')
        k = np.asarray(info.k).reshape(3, 3); d = np.zeros(8)
        if len(info.d) and (len(info.d) not in (5, 8) or info.distortion_model not in ('plumb_bob', 'rational_polynomial')):
            raise ValueError('Unsupported raw RGB distortion model')
        if len(info.d): d[:len(info.d)] = info.d
        if not np.isfinite(k).all() or not np.isfinite(d).all() or k[0, 0] <= 0 or k[1, 1] <= 0:
            raise ValueError('Invalid camera intrinsics')
        world_from_cut, world_from_camera = matrix(ob.cut_pose), matrix(ob.camera_pose.transform)
        camera_from_cut = np.linalg.inv(world_from_camera)@world_from_cut
        frame = analyse_observation(rgb, depth, k, d, camera_from_cut, xyz(ob.feature_start),
                                    xyz(ob.feature_end), xyz(ob.feature_inward), self.cfg, self.bin_size)
        if group is None:
            group = dict(frames=collections.deque(maxlen=32), stamps=set(), ob=ob, first_stamp=ns(ob.header.stamp))
            self.groups[key] = group
            while len(self.groups) > 4: self.groups.popitem(last=False)
        group['ob'] = ob; group['stamps'].add(ns(ob.header.stamp))
        # Only small per-bin aggregates are retained across frames.
        if len(group['stamps']) > 64: group['stamps'] = set(sorted(group['stamps'])[-64:])
        small_depth = {k: v for k, v in frame['depth'].items() if k != 'residual_mm'}
        group['frames'].append(dict(rgb=frame['rgb'], depth=small_depth))
        result = self.publish_result(group)
        if self.overlay_pub.get_subscription_count():
            overlay = self.overlay(rgb, frame, ob, result)
            self.publish_image(self.overlay_pub, overlay, ob.rgb.header)
            self.info_pub.publish(info)
        if self.strip_pub.get_subscription_count():
            strip = np.uint8(np.clip(np.nan_to_num(frame['strip'])*255, 0, 255))
            self.publish_image(self.strip_pub, strip, ob.rgb.header)
        self.get_logger().info('[KERF IDENTIFICATION FRAME] feature=%s frames=%d result=%s rgb_fraction=%.3f '
            'longest=%.3f plane=%s noise_mm=%.3f raw_depth_pixels=%d stride=%d process=%s '
            'processing_ms=%.1f queue_ms=%.1f dropped=%d' %
            (ob.feature_name, len(group['frames']), result['identification'], result['trace_fraction'],
             result['longest_trace_fraction'], frame['depth']['plane_reason'], frame['depth']['noise_mm'],
             frame['raw_depth_pixels'], frame['depth_stride'], result['process_status'],
             (time.monotonic()-began)*1000, (began-received)*1000, self.dropped))

    def publish_result(self, group):
        ob = group['ob']; n = len(group['frames'][0]['rgb']['s'])
        key = (ob.cut_id, ob.source_plan_id, ob.feature_name, ob.source_execution_version)
        with self.cv:
            candidates = [h for k, h in self.histories.items()
                          if k[:4] == key and ns(h.header.stamp) < group['first_stamp']]
            history = max(candidates, key=lambda h: ns(h.header.stamp), default=None)
        p, status = process_support(history, ob, n, self.voltage_enabled, self.voltage_source,
                                    self.voltage_target, self.voltage_half_width, group['first_stamp'])
        result = fuse_support(list(group['frames']), self.cfg, p); result['process_status'] = status
        msg = KerfIdentification(); msg.header = ob.header; msg.inspection_id = ob.inspection_id
        msg.cut_id = ob.cut_id; msg.feature_id = ob.feature_name; msg.source_plan_id = ob.source_plan_id
        msg.local_context_id = ob.local_context.context_id; msg.source_execution_version = ob.source_execution_version
        msg.geometry_version = ob.geometry_version; msg.pose_version = ob.pose_version
        msg.frames = len(group['frames']); msg.dropped_frames = self.dropped
        msg.identification = result['identification']; msg.process_status = status
        msg.trace_fraction = float(result['trace_fraction']); msg.longest_trace_fraction = float(result['longest_trace_fraction'])
        msg.through_thickness = 'NOT_ASSESSED'; msg.voltage_source = self.voltage_source
        msg.voltage_scoring_enabled = self.voltage_enabled
        labels = {'INSUFFICIENT_DATA': 0, 'NO_TRACE_SUPPORT': 1, 'RGB_TRACE_ONLY': 2, 'TRACE_WITH_DEPTH_SUPPORT': 3}
        for b in result['bins']:
            item = KerfIdentificationBin(); item.s0 = b['s0']; item.s1 = b['s1']; item.classification = labels[b['label']]
            item.trace_offset_m = b['median_axial_mm']/1000; item.rgb_contrast = b['median_rgb_contrast']
            item.rgb_support_fraction = b['rgb_frame_support']; item.rgb_depth_support_fraction = b['joint_frame_support']
            item.local_depth_response_m = number(b['median_depth_mm'])/1000; item.depth_gradient = number(b['depth_gradient'])
            item.usable_rgb_frames = b['rgb_usable_frames']; item.usable_depth_frames = b['depth_usable_frames']
            item.missing_depth_fraction = number(b['median_missing_depth_fraction'])
            item.process_samples = b['process_samples']; item.arc_samples = b['arc_samples']; item.arc_fraction = number(b['arc_fraction'])
            item.voltage_samples = b['voltage_samples']; item.voltage_support = number(b['voltage_support'])
            item.support_score = number(b['support_score']); msg.bins.append(item)
        self.result_pub.publish(msg)
        return result

    def overlay(self, rgb, frame, ob, result):
        image = rgb.copy(); start, end = frame['start'], frame['end']
        def pixels(s, z, transform=None):
            points = start+np.asarray(s)[:, None]*(end-start); points[:, 2] += np.asarray(z)/1000
            transform = frame['camera_from_cut'] if transform is None else transform
            camera = points@transform[:3, :3].T+transform[:3, 3]
            return project(camera, frame['k'], frame['d'])
        def line(uv, color, thickness=1):
            for a, b in zip(uv[:-1], uv[1:]):
                if not np.isfinite(np.r_[a, b]).all() or max(abs(np.r_[a, b])) > 100000: continue
                ok, aa, bb = cv2.clipLine((0, 0, image.shape[1], image.shape[0]), tuple(np.rint(a).astype(int)), tuple(np.rint(b).astype(int)))
                if ok: cv2.line(image, aa, bb, color, thickness, cv2.LINE_AA)
        ss = np.linspace(0, 1, 31)
        if ob.local_context.context_id:
            nominal = np.linalg.inv(matrix(ob.local_context.correction))@matrix(ob.cut_pose)
            transform = np.linalg.inv(matrix(ob.camera_pose.transform))@nominal
            uv = pixels(ss, np.zeros(len(ss)), transform)
            for i in range(0, len(uv)-1, 2): line(uv[i:i+2], (255, 176, 32))
        line(pixels(ss, np.zeros(len(ss))), (0, 255, 255))
        for interval in ob.attempted_intervals:
            if interval.segment_id == ob.feature_name:
                line(pixels(np.linspace(interval.s0, interval.s1, 20), np.zeros(20)), (255, 255, 255), 1)
        b = result['bins']; centres = np.array([(x['s0']+x['s1'])/2 for x in b])
        uv = pixels(centres, np.array([x['median_axial_mm'] for x in b]))
        for i, p in enumerate(uv):
            if not np.isfinite(p).all() or not (0 <= p[0] < image.shape[1] and 0 <= p[1] < image.shape[0]): continue
            supported = b[i]['label'] in ('RGB_TRACE_ONLY', 'TRACE_WITH_DEPTH_SUPPORT')
            color = (64, 255, 64) if b[i]['label'] == 'TRACE_WITH_DEPTH_SUPPORT' else (255, 220, 0) if supported else (140, 140, 140)
            cv2.circle(image, tuple(np.rint(p).astype(int)), 3, color, -1, cv2.LINE_AA)
            if i and supported and b[i-1]['label'] in ('RGB_TRACE_ONLY', 'TRACE_WITH_DEPTH_SUPPORT'):
                line(uv[i-1:i+1], color, 2)
        cv2.rectangle(image, (0, 0), (min(image.shape[1]-1, 900), min(image.shape[0]-1, 47)), (20, 20, 20), -1)
        cv2.putText(image, 'RGB trace: yellow | RGB+depth: green | unsupported: grey', (5, 16), cv2.FONT_HERSHEY_SIMPLEX, .42, (255,255,255), 1)
        cv2.putText(image, result['identification']+' | THROUGH THICKNESS NOT ASSESSED', (5, 35), cv2.FONT_HERSHEY_SIMPLEX, .4, (255,255,255), 1)
        return image

    @staticmethod
    def publish_image(publisher, image, header):
        ok, data = cv2.imencode('.jpg', image[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88])
        if ok:
            msg = CompressedImage(); msg.header = header; msg.format = 'rgb8; jpeg compressed bgr8'
            msg.data = data.tobytes(); publisher.publish(msg)

    def close(self):
        with self.cv: self.stopping = True; self.cv.notify_all()
        self.worker.join()


def main():
    rclpy.init(); node = KerfIdentificationNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == '__main__': main()
