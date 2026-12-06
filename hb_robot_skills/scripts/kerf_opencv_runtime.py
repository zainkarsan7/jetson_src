"""Select and validate the OpenCV binding before embedded inference imports it.

The Jetson provides two cv2 bindings. Its version-specific dist-packages holds
4.8, matching the C++ libraries; the generic Python directory holds 4.5. Do not
change the environment of other ROS processes or try to reload a native module.
"""
import importlib
from pathlib import Path
import re
import sys


def version_pair(version):
    match = re.match(r'^(\d+)\.(\d+)(?:\.|$)', str(version))
    if not match:
        raise RuntimeError('Invalid OpenCV version: '+str(version))
    return tuple(map(int, match.groups()))


def configure(expected_version, binding_root=''):
    expected = version_pair(expected_version)
    if not binding_root:
        # NVIDIA's package is installed here rather than in the generic Ubuntu
        # directory. On other hosts, the normal import is still version-checked.
        candidate = Path('/usr/lib/python%d.%d/dist-packages' % sys.version_info[:2])
        if (candidate/'cv2').is_dir():
            binding_root = str(candidate)
    root = Path(binding_root).resolve() if binding_root else None
    if root:
        if not root.is_dir():
            raise RuntimeError('OpenCV Python binding directory does not exist: '+str(root))
        sys.path.insert(0, str(root))
        importlib.invalidate_caches()
    cv2 = importlib.import_module('cv2')
    actual = str(cv2.__version__)
    module_file = Path(cv2.__file__).resolve()
    # Check metadata before invoking ANY native cv2 routine. In particular,
    # clipLine itself segfaults when a 4.5 binding resolves the 4.8 C++ symbol.
    if version_pair(actual) != expected:
        raise RuntimeError('OpenCV ABI mismatch: C++=%s Python=%s binding=%s; '
                           'select a matching binding with kerf_opencv_python_path '
                           'and restart InspectCut' % (expected_version, actual, module_file))
    if root and root not in module_file.parents:
        raise RuntimeError('OpenCV binding already loaded from %s, outside pinned directory %s; '
                           'restart InspectCut with the matching binding' % (module_file, root))
    ok, start, end = cv2.clipLine((0, 0, 1280, 720), (10, 10), (900, 300))
    if not ok or tuple(start) != (10, 10) or tuple(end) != (900, 300):
        raise RuntimeError('OpenCV overlay clipping startup check failed')
    return actual, str(module_file)
