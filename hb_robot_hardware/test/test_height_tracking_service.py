"""Exercise real tracking callback predicates without serial, ROS or motion."""
import ast
from pathlib import Path
from types import SimpleNamespace
import threading
import unittest


SOURCE = Path(__file__).resolve().parents[1] / 'hb_robot_hardware' / 'torch_height_bridge.py'
CLASS = next(n for n in ast.parse(SOURCE.read_text()).body
             if isinstance(n, ast.ClassDef) and n.name == 'TorchHeightBridge')
METHOD = next(n for n in CLASS.body if isinstance(n, ast.FunctionDef) and n.name == 'set_tracking')
NAMESPACE = {'time': SimpleNamespace(monotonic=lambda: 10.0, time_ns=lambda: 123456789)}
exec(compile(ast.Module(body=[METHOD], type_ignores=[]), str(SOURCE), 'exec'), NAMESPACE)


def bridge():
    b = SimpleNamespace(
        lock=threading.Lock(), configured=True, h_at=9.99,
        h=['HOLD', -500, 0, 0, 20, 123, 0, 25, 1, 0, 1, 1],
        p=dict(calibration_mode=False, voltage_tracking_enabled=True,
               status_timeout_s=.75, link_timeout_ms=500, arc_established_wait_ms=100),
        arc_since=9.8, tracking_authorized=False, wake=threading.Event(), messages=[])
    b.permission = lambda now: 2
    b.voltage = lambda: 3.5
    def record(message):
        assert not b.lock.locked(), 'Logging must not block the hardware-state mutex'
        b.messages.append(message)
    b.get_logger = lambda: SimpleNamespace(info=record)
    return b


def call(b, enabled=True):
    return NAMESPACE['set_tracking'](b, SimpleNamespace(data=enabled), SimpleNamespace())


class TrackingService(unittest.TestCase):
    def test_enable_requires_no_serial_wait(self):
        b = bridge()
        response = call(b)
        self.assertTrue(response.success)
        self.assertTrue(b.tracking_authorized)
        self.assertTrue(b.wake.is_set())
        self.assertIn('lock_wait_ms=0.000', b.messages[0])
        self.assertIn('session=123', b.messages[0])

    def test_each_gate_reports_cause_and_retains_authorization(self):
        mutations = [
            ('calibration_mode', lambda b: b.p.update(calibration_mode=True)),
            ('voltage_tracking_enabled', lambda b: b.p.update(voltage_tracking_enabled=False)),
            ('height_configured', lambda b: setattr(b, 'configured', False)),
            ('height_missing', lambda b: setattr(b, 'h', None)),
            ('height_fresh', lambda b: setattr(b, 'h_at', 9.25)),
            ('height_hold_or_track', lambda b: b.h.__setitem__(0, 'HOME')),
            ('height_fault', lambda b: b.h.__setitem__(3, 1)),
            ('height_referenced', lambda b: b.h.__setitem__(11, 0)),
            ('nano_heartbeat_age', lambda b: b.h.__setitem__(4, 501)),
            ('torch_permission', lambda b: setattr(b, 'permission', lambda now: 3)),
            ('arc_missing', lambda b: setattr(b, 'arc_since', None)),
            ('arc_established_dwell', lambda b: setattr(b, 'arc_since', 9.95)),
            ('voltage_valid', lambda b: setattr(b, 'voltage', lambda: None)),
        ]
        for predicate, mutate in mutations:
            with self.subTest(predicate=predicate):
                b = bridge()
                # A rejected request must not mutate the previous flag. The
                # existing worker/supervision policy owns revocation.
                b.tracking_authorized = True
                mutate(b)
                response = call(b)
                self.assertFalse(response.success)
                self.assertTrue(b.tracking_authorized)
                self.assertFalse(b.wake.is_set())
                self.assertIn(predicate, response.message)
                self.assertIn('predicate='+predicate, b.messages[0])

    def test_disable_is_unconditional_even_when_status_missing(self):
        b = bridge()
        b.h = None
        b.configured = False
        b.tracking_authorized = True
        response = call(b, False)
        self.assertTrue(response.success)
        self.assertFalse(b.tracking_authorized)
        self.assertTrue(b.wake.is_set())

    def test_heartbeat_limit_is_inclusive(self):
        b = bridge()
        b.h[4] = b.p['link_timeout_ms']
        self.assertTrue(call(b).success)


if __name__ == '__main__':
    unittest.main()
