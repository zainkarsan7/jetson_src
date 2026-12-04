"""Diagnostic cloud geometry only. No ROS, ICP, refitting or depth-value changes."""
import json
from pathlib import Path
import cv2
import numpy as np
from evaluate_offline import camera_points, fixed_depth_pixels, pose, normal_away, metrics, angle_deg


def transform(points, T):
    return points @ T[:3, :3].T + T[:3, 3]


def load_models(path):
    raw = json.loads(Path(path).read_text())['candidates']
    models = {name: {k: np.asarray(raw[name][k], dtype=float) for k in ('Ki','Kr','Di','Dr','R','t')}
              for name in ('factory', 'extrinsics_only')}
    for m in models.values():
        assert np.allclose(m['R'].T @ m['R'], np.eye(3), atol=1e-6)
        assert np.linalg.det(m['R']) > .999999
        assert np.isfinite(np.concatenate([v.ravel() for v in m.values()])).all()
    for k in ('Ki','Kr','Di','Dr'):
        if not np.array_equal(models['factory'][k], models['extrinsics_only'][k]):
            raise ValueError('This diagnostic requires extrinsics-only candidate, unchanged K/D')
    return models


def check_live_calibration(meta, model):
    for camera, key in [('native','i'),('rgb','r')]:
        if not np.allclose(np.asarray(meta[camera]['K']).reshape(3,3), model['K'+key], rtol=0, atol=1e-8):
            raise ValueError(camera+' intrinsics changed since fitting; candidate not applied')
        if not np.allclose(meta[camera]['D'], model['D'+key], rtol=0, atol=1e-10):
            raise ValueError(camera+' distortion changed since fitting; candidate not applied')


def fit_plane(points, normal_hint):
    center = np.median(points, axis=0)
    residual = (points-center) @ normal_hint
    median = np.median(residual); mad = np.median(np.abs(residual-median))
    keep = np.abs(residual-median) <= max(.005, 4*1.4826*mad)
    if keep.sum() < 100:
        raise ValueError('Insufficient board depth for plane comparison')
    p = points[keep]; center = p.mean(axis=0)
    _, _, vt = np.linalg.svd(p-center, full_matrices=False)
    normal = vt[-1]
    if normal @ normal_hint < 0: normal = -normal
    return dict(center_base_m=center.tolist(), normal_base=normal.tolist(),
        points_used=int(keep.sum()), points_total=len(points),
        rms_mm=float(np.sqrt(np.mean(((p-center) @ normal)**2))*1000))


def analyze_frame(path, base_from_rgb, models, max_cloud_points=20000):
    path = Path(path); meta = json.loads(path.read_text())
    check_live_calibration(meta, models['factory'])
    if meta['rgb']['frame'] != 'rgb_camera_link' or meta['native']['frame'] != 'depth_camera_link':
        raise ValueError('Unexpected optical frames; do not silently apply fitted camera transform')
    zimage = np.load(path.with_suffix('.npz'))['native_depth_m']
    yy, xx = np.mgrid[0:zimage.shape[0]:2, 0:zimage.shape[1]:2]
    z = zimage[yy, xx].ravel(); pixels = np.column_stack((xx.ravel(), yy.ravel())).astype(float)
    valid = np.isfinite(z) & (z >= .25) & (z <= 2.)
    z, pixels = z[valid], pixels[valid]
    if len(z) > max_cloud_points:
        ix = np.linspace(0, len(z)-1, max_cloud_points, dtype=int)
        z, pixels = z[ix], pixels[ix]
    factory = models['factory']
    native = camera_points(pixels, z, factory['Ki'], factory['Di'])
    board_pixels, board_z = fixed_depth_pixels(path, meta)
    native_board = camera_points(board_pixels, board_z, factory['Ki'], factory['Di'])
    rr, tr = pose(meta, 'rgb', factory['Kr'], factory['Dr'])
    Tboard = np.eye(4); Tboard[:3,:3] = rr; Tboard[:3,3] = tr
    Tboard = base_from_rgb @ Tboard
    center = transform(np.array([[.275/2,.385/2,0.]]), Tboard)[0]
    normal = base_from_rgb[:3,:3] @ normal_away(rr, tr)
    report = dict(rgb_stamp_ns=meta['rgb_stamp_ns'], native_depth_stamp_ns=meta['native_depth_stamp_ns'],
        base_from_rgb=base_from_rgb.tolist(), base_from_rgb_board=Tboard.tolist(),
        rgb_board_center_base_m=center.tolist(), rgb_board_normal_base=normal.tolist(),
        original_definition='Native depth unprojected with factory IR K/D, transformed by SDK RGB-from-IR then exposure-time base-from-RGB TF; no aligned-image rasterization',
        corrected_definition='Same pixels, depth values and base-from-RGB TF; only RGB-from-IR replaced by fixed offline extrinsics-only candidate',
        metrics={}, planes={}, published_cloud_point_count=len(z))
    clouds = {}
    for name, model in models.items():
        label = 'original' if name == 'factory' else 'corrected'
        clouds[label] = transform(native @ model['R'].T + model['t'], base_from_rgb).astype(np.float32)
        board_base = transform(native_board @ model['R'].T + model['t'], base_from_rgb)
        report['metrics'][label] = metrics(meta, board_pixels, board_z, model)
        report['planes'][label] = fit_plane(board_base, normal)
    gx, gy = np.meshgrid(np.linspace(0,.275,29),np.linspace(0,.385,40))
    clouds['board_rgb'] = transform(np.column_stack((gx.ravel(),gy.ravel(),np.zeros(gx.size))),Tboard).astype(np.float32)
    return report, clouds


def compare_baseline(current, baseline):
    delta = np.asarray(current['rgb_board_center_base_m']) - baseline['rgb_board_center_base_m']
    r = np.asarray(current['base_from_rgb_board'])[:3,:3]
    rb = np.asarray(baseline['base_from_rgb_board'])[:3,:3]
    result = dict(rgb_board_center_delta_xyz_mm=(1000*delta).tolist(),
                  rgb_board_center_delta_norm_mm=float(np.linalg.norm(delta)*1000),
                  rgb_board_rotation_delta_deg=angle_deg(r @ rb.T), planes={})
    anchor = np.asarray(baseline['rgb_board_center_base_m'])
    for name in ('original','corrected'):
        a,b=current['planes'][name],baseline['planes'][name]
        n,nb=np.asarray(a['normal_base']),np.asarray(b['normal_base'])
        # Plane-centroid shifts are NOT translations: cropping changes centroids.
        # Compare the signed normal offsets at the same fixed baseline point.
        offset = float(n @ (np.asarray(a['center_base_m'])-anchor))
        offset0 = float(nb @ (np.asarray(b['center_base_m'])-anchor))
        result['planes'][name] = dict(normal_offset_at_baseline_board_center_mm=offset*1000,
            change_from_baseline_mm=(offset-offset0)*1000,
            normal_angle_from_baseline_deg=float(np.degrees(np.arccos(np.clip(n @ nb,-1,1)))))
    return result
