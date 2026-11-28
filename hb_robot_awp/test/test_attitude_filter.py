import importlib.util
from pathlib import Path
import numpy as np

spec = importlib.util.spec_from_file_location('filter', Path(__file__).parents[1]/'scripts/attitude_filter.py')
module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)

def calibrated(**kwargs):
    f = module.AttitudeFilter(**kwargs)
    for i in range(120): f.update(i/50, [0, 0, 9.81], [0.01, -0.02, 0.03])
    assert f.valid and f.calibrated
    return f

def test_stationary_bias_and_no_drift():
    f = calibrated()
    for i in range(120, 600): f.update(i/50, [0, 0, 9.81], [0.01, -0.02, 0.03])
    assert np.linalg.norm(f.delta()) < 1e-6

def test_tilt_convergence_and_zero():
    f = calibrated(); angle = np.deg2rad(3)
    for i in range(120, 720): f.update(i/50, [0, 9.81*np.sin(angle), 9.81*np.cos(angle)], [0.01, -0.02, 0.03])
    assert abs(f.delta()[0]-angle) < 0.001
    f.zero(); assert np.linalg.norm(f.delta()) < 1e-8

def test_gap_invalidates_and_requires_calibration():
    f = calibrated()
    assert not f.update(10, [0, 0, 9.81], [0.01, -0.02, 0.03])
    assert not f.calibrated
    assert not f.update(10, [0, 0, 9.81], [0.01, -0.02, 0.03])

def test_configurable_gap_and_preserved_zero():
    f = calibrated()
    angle = np.deg2rad(3)
    a = [0, 9.81*np.sin(angle), 9.81*np.cos(angle)]
    g = [0.01, -0.02, 0.03]
    for i in range(120, 720): f.update(i/50, a, g)
    f.zero()
    reference, generation = f.reference.copy(), f.calibration_generation
    assert f.update(f.last+0.25, a, g)
    assert f.calibrated and f.calibration_generation == generation
    assert np.array_equal(f.reference, reference)
    strict = calibrated(max_dt=0.15)
    assert not strict.update(strict.last+0.25, [0, 0, 9.81], g)
    assert not strict.calibrated

def test_long_gap_recalibrates_without_rezeroing_or_changing_yaw_gauge():
    f = calibrated()
    g = [0.01, -0.02, 0.03]
    yaw = 0.4
    f.q = np.array([np.cos(yaw/2), 0., 0., np.sin(yaw/2)])
    f.zero()
    reference = f.reference.copy()
    angle = np.deg2rad(4)
    a = [0, 9.81*np.sin(angle), 9.81*np.cos(angle)]
    assert not f.update(f.last+0.4, a, g)
    assert not f.valid and f.yaw_uncertain
    assert np.array_equal(f.reference, reference)
    stamp = f.last
    for i in range(1, 125): f.update(stamp+i/50, a, g)
    assert f.valid and f.calibrated and f.calibration_generation == 2
    assert np.array_equal(f.reference, reference)
    assert abs(module.rpy(f.q)[2]-yaw) < 1e-6
    assert abs(f.delta()[0]-angle) < 1e-6
    assert 'yaw uncertain' in f.status
    f.zero()
    assert not f.yaw_uncertain and np.linalg.norm(f.delta()) < 1e-8

def test_initial_calibration_window_cannot_bridge_a_long_outage():
    f = module.AttitudeFilter()
    for i in range(90): f.update(i/50, [0, 0, 9.81], [0, 0, 0])
    for i in range(90): f.update(4+i/50, [0, 0, 9.81], [0, 0, 0])
    assert not f.calibrated
    for i in range(90, 120): f.update(4+i/50, [0, 0, 9.81], [0, 0, 0])
    assert f.calibrated

def test_dynamic_acceleration_not_used_as_gravity():
    f = calibrated()
    f.update(2.4, [10, 0, 9.81], [0.01, -0.02, 0.03])
    assert f.valid and not f.gravity_used
    assert np.linalg.norm(f.delta()) < 1e-6

def test_confirmed_base_mount_axes_and_roll_sign():
    mount = np.array([np.sqrt(0.5), 0., 0., np.sqrt(0.5)])  # wxyz
    assert np.allclose(module.rotate(mount, [1., 0., 0.]), [0., 1., 0.])
    assert np.allclose(module.rotate(mount, [0., 1., 0.]), [-1., 0., 0.])
    f = module.AttitudeFilter()
    # Positive base roll has gravity toward base +Y, hence sensor +X.
    angle = np.deg2rad(3)
    raw_gravity = [9.81*np.sin(angle), 0., 9.81*np.cos(angle)]
    for i in range(150):
        f.update(i/50, module.rotate(mount, raw_gravity), [0., 0., 0.])
    assert f.valid
    assert abs(module.rpy(f.q)[0]-angle) < 1e-6
    assert abs(module.rpy(f.q)[1]) < 1e-6
