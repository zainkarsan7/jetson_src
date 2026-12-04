"""Check wire configuration without opening a serial port or a ROS node."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace
import unittest

SOURCE = Path(__file__).resolve().parents[1] / 'hb_robot_hardware' / 'torch_height_bridge.py'
TREE = ast.parse(SOURCE.read_text())
CLASS = next(n for n in TREE.body if isinstance(n, ast.ClassDef) and n.name == 'TorchHeightBridge')
INIT = next(n for n in CLASS.body if isinstance(n, ast.FunctionDef) and n.name == '__init__')
DEFAULTS = ast.literal_eval(next(n.value for n in INIT.body if isinstance(n, ast.Assign)
                                and any(isinstance(t, ast.Name) and t.id == 'defaults' for t in n.targets)))
METHOD = next(n for n in CLASS.body if isinstance(n, ast.FunctionDef) and n.name == 'make_config')
NAMESPACE = {'math': math}
exec(compile(ast.Module(body=[METHOD], type_ignores=[]), str(SOURCE), 'exec'), NAMESPACE)


def configure(**changes):
    return NAMESPACE['make_config'](SimpleNamespace(p={**DEFAULTS, **changes}))


class HeightConfiguration(unittest.TestCase):
    def test_requested_geometry_and_rate_in_firmware_units(self):
        wire = configure()
        self.assertEqual(wire[1:8], [200, 800, 1080, 600, 400, 600, 4000])
        self.assertEqual(wire[12], 80)  # Existing 2 mm tracking window.
        self.assertLess(800 / 600 + 0.1, wire[7] / 1000)

    def test_explicit_speed_does_not_change_with_deadline(self):
        self.assertEqual(configure(search_duration_s=8.0)[6], 600)

    def test_zero_speed_preserves_legacy_rate_derivation(self):
        self.assertEqual(configure(prep_distance_mm=10.0, search_distance_mm=15.0,
                                   search_speed_mm_s=0.0)[6], 154)

    def test_insufficient_search_time_is_rejected(self):
        with self.assertRaisesRegex(ValueError, 'Search duration cannot cover'):
            configure(search_duration_s=1.0)

    def test_travel_cannot_exceed_home_budget(self):
        with self.assertRaisesRegex(ValueError, 'Home travel budget'):
            configure(search_distance_mm=30.0)


if __name__ == '__main__':
    unittest.main()
