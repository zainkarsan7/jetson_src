"""Replay analog dropouts against the real bridge control and input callbacks."""
import ast
import math
from pathlib import Path
import threading
from types import MethodType, SimpleNamespace
import unittest

SOURCE = Path(__file__).resolve().parents[1] / 'hb_robot_hardware/torch_height_bridge.py'
TREE = ast.parse(SOURCE.read_text())
METHODS = ('permission', 'voltage', 'control', 'on_torch')

class VoltageHold(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        methods = [n for n in ast.walk(TREE)
                   if isinstance(n, ast.FunctionDef) and n.name in METHODS]
        scope = dict(math=math, time=SimpleNamespace(monotonic=lambda: self.now))
        exec(compile(ast.Module(body=methods, type_ignores=[]), str(SOURCE), 'exec'), scope)
        self.b = SimpleNamespace(
            p=dict(calibration_mode=False, arc_established_wait_ms=300,
                   status_timeout_s=.75, torch_status_timeout_s=1.,
                   voltage_tracking_enabled=True, voltage_correction_dwell_ms=100,
                   voltage_invalid_warn_ms=250, voltage_recovery_dwell_ms=100,
                   voltage_source='analog_input_value', voltage_analog_domain=1,
                   voltage_min_valid_v=.1, voltage_max_valid_v=10.,
                   voltage_high_direction=-1),
            low=3., high=4., arc_since=0., configured=True,
            h=['HOLD', -500, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1], h_at=self.now,
            torch_at=self.now, tracking_authorized=True,
            correction_since=0., correction_direction=-1,
            voltage_hold_since=None, voltage_recovery_since=None,
            voltage_invalid_first_value=None, tracking_fault_reason='',
            lock=threading.Lock(), wake=threading.Event())
        for name in METHODS:
            setattr(self.b, name, MethodType(scope[name], self.b))
        self.sample(0., 4.5)

    def sample(self, offset, voltage, **flags):
        self.now = 10. + offset
        self.b.h_at = self.now
        values = dict(command_on=True, output_on=True, transfer_detected=True,
                      io_connected=True, fault=False, analog_valid=True,
                      analog_domain=1, analog_input_value=voltage,
                      arc_voltage_valid=True, arc_voltage_v=voltage)
        values.update(flags)
        self.b.on_torch(SimpleNamespace(**values))
        return self.b.control(self.now)

    def test_prolonged_dropout_holds_height_without_revoking_cut_permission(self):
        for i in range(1201):
            self.assertEqual(self.sample(i*.05, 0.), (2, 1, 0, 1))
        self.assertTrue(self.b.tracking_authorized)
        self.assertEqual(self.b.tracking_fault_reason, '')

    def test_latest_run_recovers_after_old_250ms_deadline(self):
        self.assertEqual(self.sample(0., -0.), (2, 1, 0, 1))
        self.assertEqual(self.sample(.20, .828335), (2, 1, 0, 1))
        self.assertEqual(self.sample(.252, .828335), (2, 1, 0, 1))
        self.assertEqual(self.sample(.301, .828335), (2, 1, 1, 1))
        self.assertIsNone(self.b.voltage_hold_since)

    def test_flicker_keeps_correction_zero_until_continuously_valid(self):
        for i in range(80):
            self.assertEqual(self.sample(i*.05, 4.5 if i%2 else 0.), (2, 1, 0, 1))
        self.assertEqual(self.sample(4., 4.5), (2, 1, 0, 1))
        self.assertEqual(self.sample(4.051, 4.5), (2, 1, -1, 1))

    def test_late_control_tick_does_not_convert_recovered_voltage_to_fault(self):
        self.sample(0., 0.)
        self.sample(.05, 4.5)
        self.assertEqual(self.sample(.30, 4.5), (2, 1, -1, 1))

    def test_invalid_domain_or_value_never_drives_height(self):
        for value, flags in ((float('nan'), {}), (float('inf'), {}), (-1., {}),
                             (11., {}), (3.5, dict(analog_valid=False)),
                             (3.5, dict(analog_domain=0))):
            self.assertEqual(self.sample(0., value, **flags), (2, 1, 0, 1))

    def test_actual_transfer_loss_and_io_faults_are_not_masked(self):
        for flags, expected in ((dict(transfer_detected=False), 1),
                                (dict(io_connected=False), 3),
                                (dict(fault=True), 3)):
            self.setUp();self.sample(0., 0.)
            self.assertEqual(self.sample(.02, 0., **flags), (expected, 0, 0, 0))
            self.assertFalse(self.b.tracking_authorized)

    def test_stale_io_keeps_existing_watchdog(self):
        self.sample(0., 0.)
        self.b.h_at = 11.01
        self.assertEqual(self.b.control(11.01), (3, 0, 0, 0))

    def test_stale_height_hardware_fault_and_reference_loss_disarm_tracking(self):
        for change in (lambda b:setattr(b, 'h_at', 0.),
                       lambda b:b.h.__setitem__(3, 6),
                       lambda b:b.h.__setitem__(11, 0)):
            self.setUp();self.sample(0., 0.);change(self.b)
            self.assertEqual(self.b.control(10.02)[2:], (0, 0))

    def test_torch_off_clears_hold_and_does_not_rearm_tracking(self):
        self.sample(0., 0.)
        self.assertEqual(self.sample(.02, 0., command_on=False, output_on=False,
                                    transfer_detected=False), (0, 0, 0, 0))
        self.assertIsNone(self.b.voltage_hold_since)
        self.assertFalse(self.b.tracking_authorized)

    def test_repeated_diagnostic_and_serial_calls_do_not_create_a_fault(self):
        self.sample(0., 0.)
        for _ in range(10):
            self.assertEqual(self.b.control(10.3), (2, 1, 0, 1))

if __name__ == '__main__':
    unittest.main()
