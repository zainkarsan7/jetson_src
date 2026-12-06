"""The compatibility guard must reject before calling any native routine."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from kerf_opencv_runtime import configure


class OpenCvRuntimeTests(unittest.TestCase):
    def check(self, version, expected, outside=False):
        root=Path(__file__).resolve().parent
        file=root.parent/'cv2.so' if outside else root/'cv2.so'
        native=Mock(return_value=(True,(10,10),(900,300)))
        module=SimpleNamespace(__version__=version,__file__=str(file),clipLine=native)
        with patch.dict(sys.modules,cv2=module),patch.object(sys,'path',list(sys.path)):
            return configure(expected,str(root)),native

    def test_matching_minor_runs_overlay_probe(self):
        result,native=self.check('4.8.0','4.8.0')
        self.assertEqual(result[0],'4.8.0');native.assert_called_once()

    def test_old_binding_is_rejected_before_native_call(self):
        native=Mock(side_effect=AssertionError('must not invoke incompatible native code'))
        module=SimpleNamespace(__version__='4.5.4',__file__='/old/cv2.so',clipLine=native)
        with patch.dict(sys.modules,cv2=module),patch.object(sys,'path',list(sys.path)):
            with self.assertRaisesRegex(RuntimeError,r'ABI mismatch.*C\+\+=4.8.0 Python=4.5.4'):
                configure('4.8.0',str(Path(__file__).parent))
        native.assert_not_called()

    def test_cached_binding_outside_pin_requires_restart(self):
        with self.assertRaisesRegex(RuntimeError,'outside pinned directory'):
            self.check('4.8.0','4.8.0',outside=True)

    def test_missing_pin_is_explicit(self):
        with self.assertRaisesRegex(RuntimeError,'directory does not exist'):
            configure('4.8.0',str(Path(__file__).parent/'absent_opencv_binding'))


if __name__=='__main__':unittest.main()
