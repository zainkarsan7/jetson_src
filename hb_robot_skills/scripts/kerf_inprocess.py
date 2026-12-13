"""In-process C++/Python boundary. No ROS node, executor, services or subscriptions.

CDR here is an in-memory type bridge, not a DDS transport. Inference returns its
result synchronously; diagnostic messages are collected for a separate publisher.
"""
import collections
import time
import yaml
from rclpy.serialization import deserialize_message, serialize_message
from hb_robot_interfaces.msg import KerfObservation, KerfProcessHistory, KerfLaserProfile
from kerf_identification_engine import KerfIdentificationEngine


TOPICS = {
    'result_pub': '/kerf_identification/result',
    'overlay_pub': '/kerf_identification/pixel_overlay/compressed',
    'main_overlay_pub': '/inspect_cut_server/diagnostics/pixel_overlay/compressed',
    'marker_pub': '/inspect_cut_server/diagnostics/bins',
    'strip_pub': '/kerf_identification/strip/compressed',
    'depth_pub': '/inspect_cut_server/diagnostics/depth_residual/compressed',
    'info_pub': '/kerf_identification/camera_info',
}


class _Sink:
    def __init__(self, owner, name): self.owner, self.name = owner, name
    def get_subscription_count(self): return int(self.name in self.owner.enabled)
    def publish(self, message):
        # Keep small transient-local markers available to RViz subscribers that
        # arrive after inference. Only expensive images are subscriber-gated.
        if self.name in ('result_pub', 'marker_pub', 'info_pub') or self.get_subscription_count():
            self.owner.outgoing[TOPICS[self.name]] = serialize_message(message)


class _Logger:
    def __init__(self, records): self.records = records
    def info(self, text): self.records.append(('info', text))
    def warning(self, text): self.records.append(('warning', text))
    def debug(self, text): pass  # Per-bin data remain in result/markers/TSV.


class InProcessKerf:
    def __init__(self, config_path, flange_lead_in_m=None, flange_retry_extra_inboard_m=None):
        with open(config_path) as stream:
            parameters = yaml.safe_load(stream)['kerf_identification']['ros__parameters']
        if flange_lead_in_m is not None: parameters['flange_lead_in_m']=float(flange_lead_in_m)
        if flange_retry_extra_inboard_m is not None: parameters['flange_retry_extra_inboard_m']=float(flange_retry_extra_inboard_m)
        self.outgoing = collections.OrderedDict()
        self.logs = []
        self.enabled = set(TOPICS)
        self.engine = KerfIdentificationEngine(parameters,
            {name: _Sink(self, name) for name in TOPICS}, _Logger(self.logs))

    def call(self, operation, payload, histories, enabled):
        self.outgoing.clear(); self.logs.clear(); self.enabled = set(enabled)
        revision = self.engine.revision
        for data in histories:
            self.engine.history(deserialize_message(data, KerfProcessHistory))
        if operation == 'observation':
            self.engine.consume(deserialize_message(payload, KerfObservation), time.monotonic())
        elif operation == 'laser':
            self.engine.laser(deserialize_message(payload, KerfLaserProfile))
            self.engine.refresh()
        elif operation == 'refresh':
            if revision != self.engine.revision: self.engine.refresh()
        else:
            raise ValueError('Unknown local kerf operation: '+operation)
        return ([serialize_message(result) for result in self.engine.last_results.values()],
                list(self.outgoing.items()), list(self.logs))
