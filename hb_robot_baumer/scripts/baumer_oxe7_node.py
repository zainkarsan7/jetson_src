#!/usr/bin/env python3
"""Standalone OXE7 measurement polling. No robot motion or kerf verdict logic."""
import collections
import json
import math
import signal
import threading
import time
import serial
from serial.rs485 import RS485Settings
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from tf2_ros import Buffer, TransformListener, TransformException
from hb_robot_baumer.msg import BaumerMeasurement, BaumerMonitor
from oxe7_protocol import Link, MODES, SensorError, FrameError, ReplyTimeout, measurement, monitor, settings


class BaumerNode(Node):
    def __init__(self):
        super().__init__('baumer_oxe7')
        defaults = dict(port='', baud_rate=115200, address=1, measurement_mode='gap_width',
                        poll_rate_hz=50.0, monitor_rate_hz=1.0, response_timeout_s=.15,
                        reconnect_delay_s=1.0, local_echo=False, use_kernel_rs485=False,
                        rts_level_for_tx=True, rts_level_for_rx=False, precision=-1,
                        object_mode=-1, min_edge_height_mm=-1.0, startup_settle_s=.1,
                        frame_id='baumer_link', target_frame='', tf_wait_s=1.0)
        self.cfg = {key: self.declare_parameter(key, value,
                    ParameterDescriptor(read_only=True)).value for key, value in defaults.items()}
        c = self.cfg
        if not c['port'] or c['measurement_mode'] not in MODES:
            raise ValueError('Set an explicit serial port and a documented measurement_mode')
        if c['baud_rate'] not in (38400, 57600, 115200) or not 1 <= c['address'] <= 999:
            raise ValueError('Unsupported baud rate/address')
        if not (1 <= c['poll_rate_hz'] <= 200 and 0 <= c['monitor_rate_hz'] <= 10 and
                .02 <= c['response_timeout_s'] <= 2 and .3 <= c['reconnect_delay_s'] <= 30 and
                .02 <= c['startup_settle_s'] <= 5 and .05 <= c['tf_wait_s'] <= 5):
            raise ValueError('Invalid polling/timing parameters')
        if c['precision'] not in (-1, 0, 1, 2) or c['object_mode'] not in (-1, 0, 1):
            raise ValueError('Invalid precision/object mode')
        if not (c['min_edge_height_mm'] == -1 or 0 < c['min_edge_height_mm'] <= 1000):
            raise ValueError('Invalid minimum edge height')
        if not c['frame_id'] or c['frame_id'].startswith('/') or any(x.isspace() for x in c['frame_id']):
            raise ValueError('Invalid sensor frame_id')
        if c['target_frame'].startswith('/') or any(x.isspace() for x in c['target_frame']):
            raise ValueError('Invalid target_frame')
        self.mode = MODES[c['measurement_mode']]
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.measurement_pub = self.create_publisher(BaumerMeasurement, 'baumer/measurement', qos)
        self.monitor_pub = self.create_publisher(BaumerMonitor, 'baumer/live_monitor', qos)
        self.pose_pub = self.create_publisher(PoseStamped, 'baumer/sensor_pose', qos)
        self.diagnostic_pub = self.create_publisher(DiagnosticArray, 'baumer/diagnostics', 10)
        self.info_pub = self.create_publisher(String, 'baumer/device_info',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.stop_event = threading.Event(); self.lock = threading.Lock()
        self.began = time.monotonic(); self.sequence = 0
        self.active_link = None
        self.replies = collections.deque(maxlen=1000); self.pending_tf = collections.deque(maxlen=128)
        self.state = dict(connected=False, sensor='', serial='', error='not connected',
                          rx=0, invalid=0, timeouts=0, protocol_errors=0, reconnects=0,
                          last_rx=0., last_valid=0., last_rtt_ms=0., max_rtt_ms=0.,
                          max_reply_gap_ms=0., last_quality=255, last_measurement_valid=False, tf_dropped=0,
                          last_tf=0., tf_error='disabled' if not c['target_frame'] else 'awaiting TF')
        self.tf_buffer = None
        if c['target_frame']:
            self.tf_buffer = Buffer(); self.tf_listener = TransformListener(self.tf_buffer, self)
            self.tf_timer = self.create_timer(.05, self.publish_poses)
        self.diagnostics_timer = self.create_timer(1., self.diagnostics)
        self.worker = threading.Thread(target=self.run, name='baumer_serial', daemon=True)
        self.worker.start()

    def open_port(self):
        c = self.cfg
        port = serial.Serial(c['port'], c['baud_rate'], bytesize=8, parity='N', stopbits=1,
                             timeout=.01, write_timeout=c['response_timeout_s'], exclusive=True)
        try:
            if c['use_kernel_rs485']:
                port.rs485_mode = RS485Settings(rts_level_for_tx=c['rts_level_for_tx'],
                                                rts_level_for_rx=c['rts_level_for_rx'])
            # Drain reconnect leftovers to a quiet boundary before the first command.
            until, quiet_since = time.monotonic()+.3, time.monotonic()
            while time.monotonic() < until and not self.stop_event.is_set():
                if port.read(max(1, min(1024, port.in_waiting))): quiet_since = time.monotonic()
                if time.monotonic()-quiet_since >= .05: break
            port.reset_input_buffer()
            return port
        except Exception:
            port.close()
            raise

    def run(self):
        c = self.cfg
        while not self.stop_event.is_set():
            port = link = None; locked = False
            try:
                port = self.open_port()
                link = Link(port, c['address'], c['response_timeout_s'], c['local_echo'])
                with self.lock: self.active_link = link
                link.request(0, 1); locked = True
                identity, _ = link.request(91)
                sensor, serial_number = identity.fields
                if not sensor.startswith('OXE7.'):
                    raise FrameError('Unexpected sensor family: '+sensor)
                before, _ = link.request(401, 0)
                original = settings(before)
                link.request(20, self.mode)
                overrides = dict(measurement_type=self.mode)
                for key, command, name in [('precision', 40, 'precision'), ('object_mode', 44, 'object'),
                                           ('min_edge_height_mm', 42, 'edge_height_mm')]:
                    if c[key] != -1:
                        link.request(command, c[key]); overrides[name] = c[key]
                if self.stop_event.wait(c['startup_settle_s']): break
                self.info_pub.publish(String(data=json.dumps(dict(sensor=sensor, serial=serial_number,
                    saved_setting_0=original, volatile_overrides=overrides,
                    baud=c['baud_rate'], address=c['address'], frame_id=c['frame_id'],
                    sensor_timestamps=False, raw_profile_available=False))))
                with self.lock:
                    self.state.update(connected=True, sensor=sensor, serial=serial_number, error='')
                    self.state['reconnects'] += 1
                self.get_logger().info('Connected %s serial=%s: %s at %.1f queries/s; host timestamps. '
                    'RS485 owns sensor; analogue/switch outputs and panel editing are disabled.' %
                    (sensor, serial_number, c['measurement_mode'], c['poll_rate_hz']))
                next_poll = time.monotonic()
                next_monitor = next_poll+(1/c['monitor_rate_hz'] if c['monitor_rate_hz'] else math.inf)
                while not self.stop_event.wait(max(0., next_poll-time.monotonic())):
                    self.read_measurement(link)
                    if time.monotonic() >= next_monitor:
                        self.read_monitor(link)
                        next_monitor = time.monotonic()+1/c['monitor_rate_hz']
                    # No backlog or catch-up bursts after a slow transaction.
                    next_poll = max(next_poll+1/c['poll_rate_hz'], time.monotonic())
            except (OSError, ValueError, RuntimeError) as error:
                with self.lock:
                    self.state.update(connected=False, error=str(error))
                    self.state['timeouts'] += int(isinstance(error, ReplyTimeout))
                    self.state['protocol_errors'] += int(isinstance(error, (FrameError, SensorError)))
                if not self.stop_event.is_set(): self.get_logger().warning('Baumer session: '+str(error))
            finally:
                with self.lock:
                    self.state['connected'] = False
                    if link: self.state['protocol_errors'] += link.decoder.errors
                    self.active_link = None
                if port:
                    if locked and link and not link.poisoned:
                        try: link.request(0, 0)
                        except Exception as error:
                            self.get_logger().warning('Could not release RS485 control: '+str(error))
                    try: port.close()
                    except OSError: pass
            self.stop_event.wait(c['reconnect_delay_s'])

    def read_measurement(self, link):
        msg = BaumerMeasurement(); msg.request_stamp = self.get_clock().now().to_msg()
        start = time.monotonic()
        try:
            frame, msg.round_trip_ms = link.request(31)
            value = measurement(frame)
            msg.value_m, msg.raw_value_mm, msg.valid = value['value_m'], value['raw'], value['valid']
            msg.quality, msg.quality_text = value['quality'], value['quality_text']
        except SensorError as error:
            if error.code in (5, 200): raise
            msg.round_trip_ms = (time.monotonic()-start)*1000
            msg.value_m = msg.raw_value_mm = math.nan
            msg.valid = False; msg.quality = 255; msg.quality_text = str(error)
            msg.sensor_error_code = error.code
        msg.header.stamp = self.get_clock().now().to_msg(); msg.header.frame_id = self.cfg['frame_id']
        self.sequence += 1; msg.sequence = self.sequence
        msg.measurement_type = self.mode; msg.measurement_name = self.cfg['measurement_mode']
        self.measurement_pub.publish(msg)
        now = time.monotonic()
        with self.lock:
            s = self.state
            if s['last_rx']: s['max_reply_gap_ms'] = max(s['max_reply_gap_ms'], (now-s['last_rx'])*1000)
            s['last_rx'] = now; s['rx'] += 1; s['invalid'] += int(not msg.valid)
            s['last_quality'] = msg.quality; s['last_measurement_valid'] = msg.valid
            s['last_rtt_ms'] = msg.round_trip_ms
            s['max_rtt_ms'] = max(s['max_rtt_ms'], msg.round_trip_ms)
            if msg.valid: s['last_valid'] = now
            self.replies.append((now, msg.valid))
            if self.tf_buffer is not None:
                if len(self.pending_tf) == self.pending_tf.maxlen: s['tf_dropped'] += 1
                self.pending_tf.append((msg.header.stamp, now))

    def read_monitor(self, link):
        msg = BaumerMonitor(); msg.request_stamp = self.get_clock().now().to_msg()
        start = time.monotonic()
        try:
            frame, msg.round_trip_ms = link.request(93)
            msg.surface_angle_rad, msg.distance_m, msg.valid = monitor(frame)
        except SensorError as error:
            if error.code in (5, 200): raise
            msg.round_trip_ms = (time.monotonic()-start)*1000
            msg.surface_angle_rad = msg.distance_m = math.nan
            msg.valid = False; msg.sensor_error_code = error.code
        msg.header.stamp = self.get_clock().now().to_msg(); msg.header.frame_id = self.cfg['frame_id']
        self.monitor_pub.publish(msg)

    def publish_poses(self):
        for _ in range(16):
            with self.lock:
                if not self.pending_tf: return
                stamp, received = self.pending_tf[0]
            try:
                transform = self.tf_buffer.lookup_transform(self.cfg['target_frame'], self.cfg['frame_id'], Time.from_msg(stamp))
            except TransformException as error:
                with self.lock:
                    self.state['tf_error'] = str(error)
                    if time.monotonic()-received > self.cfg['tf_wait_s']:
                        if self.pending_tf and self.pending_tf[0] == (stamp, received):
                            self.pending_tf.popleft(); self.state['tf_dropped'] += 1
                        continue
                return
            pose = PoseStamped(); pose.header.stamp = stamp; pose.header.frame_id = self.cfg['target_frame']
            pose.pose.position.x = transform.transform.translation.x
            pose.pose.position.y = transform.transform.translation.y
            pose.pose.position.z = transform.transform.translation.z
            pose.pose.orientation = transform.transform.rotation
            self.pose_pub.publish(pose)
            with self.lock:
                # The serial thread may evict the oldest item at the capacity limit.
                if self.pending_tf and self.pending_tf[0] == (stamp, received): self.pending_tf.popleft()
                self.state.update(last_tf=time.monotonic(), tf_error='')

    def diagnostics(self):
        now = time.monotonic()
        with self.lock:
            s = dict(self.state); samples = [x for x in self.replies if now-x[0] <= 5]
            if self.active_link:
                s['protocol_errors'] += self.active_link.decoder.errors
                s['unmatched_replies_session'] = self.active_link.unsolicited
            pending = len(self.pending_tf)
        duration = max(.001, min(5., now-self.began))
        s.update(query_reply_hz=len(samples)/duration, valid_reply_hz=sum(x[1] for x in samples)/duration,
                 last_reply_age_s=now-s['last_rx'] if s['last_rx'] else -1.,
                 valid_fraction=sum(x[1] for x in samples)/len(samples) if samples else 0.,
                 target_poll_hz=self.cfg['poll_rate_hz'], tf_pending=pending,
                 timestamp_basis='host_reply_completion; internal update rate unknown',
                 frame_id=self.cfg['frame_id'], target_frame=self.cfg['target_frame'])
        status = DiagnosticStatus(); status.name = 'baumer_oxe7/acquisition'
        status.hardware_id = s['sensor']+'/'+s['serial']
        if not s['connected']:
            status.level = DiagnosticStatus.ERROR; status.message = s['error'] or 'Disconnected'
        elif s['last_reply_age_s'] < 0 or s['last_reply_age_s'] > 1:
            status.level = DiagnosticStatus.STALE; status.message = 'No recent measurement reply'
        elif not s['last_measurement_valid']:
            status.level = DiagnosticStatus.WARN; status.message = 'Sensor returned invalid/low-quality measurement'
        else:
            status.level = DiagnosticStatus.OK; status.message = 'Receiving measurements'
        status.values = [KeyValue(key=str(k), value=str(v)) for k, v in s.items()]
        msg = DiagnosticArray(); msg.header.stamp = self.get_clock().now().to_msg(); msg.status = [status]
        self.diagnostic_pub.publish(msg)

    def close(self):
        self.stop_event.set(); self.worker.join()


def main():
    rclpy.init(); node = None
    try:
        node = BaumerNode(); rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # ros2 launch can forward a second SIGINT while serial ownership is released.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node: node.close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
