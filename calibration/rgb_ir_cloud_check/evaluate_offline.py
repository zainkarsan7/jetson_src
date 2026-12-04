#!/usr/bin/env python3
"""Offline, diagnostic-only camera calibration. Never connects to ROS/device.

Training and validation are split by complete board placement. No raw depth
values or distortion coefficients are fitted. Same depth pixels across models.
"""
import argparse
import json
from pathlib import Path
import cv2
import numpy as np


def dump(path, obj):
    path.write_text(json.dumps(obj, indent=2, allow_nan=False) + '\n')


def points(frame, camera):
    d = frame[camera + '_detection']
    return (np.asarray(d['object_points_m'], np.float64),
            np.asarray(d['pixels'], np.float64))


def pose(frame, camera, K, D):
    obj, pix = points(frame, camera)
    ok, rv, tv = cv2.solvePnP(obj, pix, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok or tv[2, 0] <= 0:
        raise ValueError('Invalid positive-depth board pose')
    return cv2.Rodrigues(rv)[0], tv.ravel()


def rms_projection(obj, pix, R, t, K, D):
    projected = cv2.projectPoints(obj, cv2.Rodrigues(R)[0], t, K, D)[0].reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum((projected - pix) ** 2, axis=1))))


def angle_deg(R):
    return float(np.degrees(np.linalg.norm(cv2.Rodrigues(R)[0])))


def fit_intrinsics(frames, camera, K, D, size):
    objs, pixels = zip(*(points(f, camera) for f in frames))
    flags = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_RATIONAL_MODEL |
             cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3 |
             cv2.CALIB_FIX_K4 | cv2.CALIB_FIX_K5 | cv2.CALIB_FIX_K6 |
             cv2.CALIB_FIX_TANGENT_DIST)
    result = cv2.calibrateCameraExtended(
        [o.astype(np.float32) for o in objs],
        [p.astype(np.float32) for p in pixels], size, K.copy(), D.copy(), flags=flags,
        criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 150, 1e-10))
    rms, fitted, distortion, _, _, std, _, per_view = result
    assert np.allclose(distortion.ravel()[:len(D)], D, atol=1e-12)
    return fitted, {'rms_px': float(rms), 'per_training_pose_rms_px': per_view.ravel().tolist(),
                    'intrinsic_standard_deviations': std.ravel().tolist(),
                    'K': fitted.tolist(), 'D_unchanged': D.tolist()}


def fit_stereo(frames, Ki, Di, Kr, Dr):
    objs, ipix, rpix = [], [], []
    for f in frames:
        a, b = f['ir_detection'], f['rgb_detection']
        ii = {v: j for j, v in enumerate(a['ids'])}
        ri = {v: j for j, v in enumerate(b['ids'])}
        ids = sorted(ii.keys() & ri.keys())
        for k in ids:
            assert np.allclose(a['object_points_m'][ii[k]], b['object_points_m'][ri[k]])
        objs.append(np.float32([a['object_points_m'][ii[k]] for k in ids]))
        ipix.append(np.float32([a['pixels'][ii[k]] for k in ids]))
        rpix.append(np.float32([b['pixels'][ri[k]] for k in ids]))
    result = cv2.stereoCalibrate(
        objs, ipix, rpix, Ki.copy(), Di.copy(), Kr.copy(), Dr.copy(), (640, 576),
        flags=cv2.CALIB_FIX_INTRINSIC | cv2.CALIB_RATIONAL_MODEL,
        criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 150, 1e-10))
    rms, fitted_ki, fitted_di, fitted_kr, fitted_dr, R, t, _, _ = result
    assert np.allclose(fitted_ki, Ki) and np.allclose(fitted_kr, Kr)
    assert np.allclose(fitted_di.ravel()[:8], Di) and np.allclose(fitted_dr.ravel()[:8], Dr)
    return R, t.ravel(), float(rms)


def fixed_depth_pixels(path, frame):
    """Convex hull of observed native IR corners, eroded 4 px; no fitted pose."""
    depth = np.load(path.with_suffix('.npz'))['native_depth_m']
    mask = np.zeros(depth.shape, np.uint8)
    hull = cv2.convexHull(np.float32(frame['ir_detection']['pixels']))
    cv2.fillConvexPoly(mask, np.rint(hull.reshape(-1, 2)).astype(np.int32), 1)
    mask = cv2.erode(mask, np.ones((9, 9), np.uint8))
    yy, xx = np.nonzero((mask != 0) & np.isfinite(depth) & (depth > 0))
    # Deterministic spatial sampling only, independent of candidate and depth residual.
    keep = (yy % 2 == 0) & (xx % 2 == 0)
    yy, xx = yy[keep], xx[keep]
    if len(xx) < 100:
        raise ValueError('Too little board depth for diagnostic')
    return np.column_stack((xx, yy)).astype(np.float64), depth[yy, xx].astype(np.float64)


def camera_points(pixels, z, K, D):
    # Iterative inverse of full rational model, not pinhole-only unprojection.
    xy = cv2.undistortPointsIter(pixels.reshape(-1, 1, 2), K, D, None, None,
                                (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 40, 1e-12)).reshape(-1, 2)
    return np.column_stack((xy, np.ones(len(xy)))) * z[:, None]


def normal_away(R, t):
    n = R[:, 2].copy()
    return n if np.dot(n, t) > 0 else -n


def metrics(frame, pixels, z, model):
    Ki, Kr, Di, Dr, R, t = (model[k] for k in ('Ki', 'Kr', 'Di', 'Dr', 'R', 't'))
    Ri, ti = pose(frame, 'ir', Ki, Di)
    Rr, tr = pose(frame, 'rgb', Kr, Dr)
    oi, pi = points(frame, 'ir')
    or_, pr = points(frame, 'rgb')
    native = camera_points(pixels, z, Ki, Di)
    color = native @ R.T + t
    ir_res = (native - ti) @ normal_away(Ri, ti) * 1000
    rgb_res = (color - tr) @ normal_away(Rr, tr) * 1000
    center = np.array([.275 / 2, .385 / 2, 0.])
    diff = (R @ (Ri @ center + ti) + t - (Rr @ center + tr)) * 1000
    return {
        'rgb_own_reprojection_rms_px': rms_projection(or_, pr, Rr, tr, Kr, Dr),
        'ir_own_reprojection_rms_px': rms_projection(oi, pi, Ri, ti, Ki, Di),
        'ir_to_rgb_cross_reprojection_rms_px': rms_projection(or_, pr, R @ Ri, R @ ti + t, Kr, Dr),
        'rgb_to_ir_cross_reprojection_rms_px': rms_projection(oi, pi, R.T @ Rr, R.T @ (tr - t), Ki, Di),
        'board_center_disagreement_mm': float(np.linalg.norm(diff)),
        'board_center_difference_xyz_rgb_mm': diff.tolist(),
        'board_rotation_disagreement_deg': angle_deg(Rr.T @ R @ Ri),
        'depth_minus_ir_plane_median_mm': float(np.median(ir_res)),
        'depth_minus_rgb_plane_median_mm': float(np.median(rgb_res)),
        'depth_minus_rgb_plane_p10_p90_mm': np.percentile(rgb_res, [10, 90]).tolist(),
        'depth_minus_ir_plane_p10_p90_mm': np.percentile(ir_res, [10, 90]).tolist(),
        'depth_pixel_count': len(z), 'median_raw_depth_m': float(np.median(z)),
    }


def self_check():
    """Synthetic cross-camera direction, units, normal sign, unprojection checks."""
    Ki = np.array([[500., 0, 320], [0, 500, 288], [0, 0, 1]])
    Kr = np.array([[600., 0, 640], [0, 600, 360], [0, 0, 1]])
    D = np.zeros(8)
    R = cv2.Rodrigues(np.array([.08, -.01, .004]))[0]
    t = np.array([-.032, -.002, .0035])
    rb = cv2.Rodrigues(np.array([.2, -.3, .05]))[0]
    tb = np.array([-.1, -.12, .8])
    obj = np.array([[x * .055, y * .055, 0] for y in range(1, 7) for x in range(1, 5)])
    ip = cv2.projectPoints(obj, cv2.Rodrigues(rb)[0], tb, Ki, D)[0].reshape(-1, 2)
    rp = cv2.projectPoints(obj, cv2.Rodrigues(R @ rb)[0], R @ tb + t, Kr, D)[0].reshape(-1, 2)
    frame = {c + '_detection': {'pixels': p.tolist(), 'object_points_m': obj.tolist()}
             for c, p in [('ir', ip), ('rgb', rp)]}
    z = (obj @ rb.T + tb)[:, 2]
    m = metrics(frame, ip, z, dict(Ki=Ki, Kr=Kr, Di=D, Dr=D, R=R, t=t))
    assert m['board_center_disagreement_mm'] < 1e-3, m
    assert abs(m['depth_minus_rgb_plane_median_mm']) < 1e-3, m
    assert m['ir_to_rgb_cross_reprojection_rms_px'] < 1e-3, m


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('session', type=Path)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    self_check()
    root = args.session
    out = root / 'offline_evaluation'
    out.mkdir(exist_ok=True)
    plan = json.loads((root / 'validation_plan.json').read_text())
    train_ids, val_ids = plan['fit_captures'], plan['validation_captures_acquired']
    assert not set(train_ids) & set(val_ids)
    all_frames, training, selection = [], [], []
    for cap in train_ids + val_ids:
        entries = []
        for path in sorted((root / f'capture_{cap:03d}').glob('frame_*.json')):
            f = json.loads(path.read_text())
            entries.append((path, f))
            all_frames.append((cap, path, f))
        if cap in train_ids:
            counts = [len(set(f['ir_detection']['ids']) & set(f['rgb_detection']['ids'])) for _, f in entries]
            ties = [i for i, n in enumerate(counts) if n == max(counts)]
            index = ties[len(ties) // 2]
            path, f = entries[index]
            training.append(f)
            selection.append({'capture': cap, 'frame': path.name, 'shared_corners': counts[index]})
    f = training[0]
    Ki, Kr = [np.asarray(f[k]['K']).reshape(3, 3) for k in ('native', 'rgb')]
    Di, Dr = [np.asarray(f[k]['D']) for k in ('native', 'rgb')]
    for _, _, x in all_frames:
        for key in ('native', 'rgb'):
            assert x[key]['K'] == f[key]['K'] and x[key]['D'] == f[key]['D']
    R0 = np.array([[.999984, .00332369, -.00463367], [-.00285009, .995112, .0987128], [.00493911, -.098698, .995105]])
    u, _, vt = np.linalg.svd(R0)
    R0 = u @ vt
    t0 = np.array([-.0322334, -.00202592, .00357195])
    # Fix candidate definitions BEFORE any held-out metrics are evaluated.
    definitions = {
        'factory': 'Factory K/D and SDK IR-to-RGB extrinsics (rounded startup log R orthogonalized).',
        'extrinsics_only': 'Factory K/D; stereo R/t fitted on 12 training placements.',
        'rgb_intrinsics_only': 'RGB fx/fy/cx/cy fitted; all D and IR K fixed; SDK R/t fixed.',
        'rgb_intrinsics_and_extrinsics': 'RGB fx/fy/cx/cy fitted; all D and IR K fixed; stereo R/t fitted.',
        'both_intrinsics_and_extrinsics': 'Both cameras fx/fy/cx/cy fitted independently; all D fixed; stereo R/t fitted.',
    }
    dump(out / 'candidate_plan.json', {'definitions': definitions, 'training_selection': selection,
        'validation_captures': val_ids, 'depth_values_used_in_fitting': False,
        'notes': 'No model choice or parameter tuning on held-out poses. All candidates reported.'})
    Kr_fit, rgb_fit = fit_intrinsics(training, 'rgb', Kr, Dr, (1280, 720))
    Ki_fit, ir_fit = fit_intrinsics(training, 'ir', Ki, Di, (640, 576))
    models = {}
    for name in definitions:
        ki = Ki_fit if name == 'both_intrinsics_and_extrinsics' else Ki
        kr = Kr_fit if name.startswith('rgb_') or name.startswith('both_') else Kr
        R, t, rms = R0, t0, None
        if name in ('extrinsics_only', 'rgb_intrinsics_and_extrinsics', 'both_intrinsics_and_extrinsics'):
            R, t, rms = fit_stereo(training, ki, Di, kr, Dr)
        models[name] = dict(Ki=ki, Kr=kr, Di=Di, Dr=Dr, R=R, t=t)
        models[name]['training_stereo_rms_px'] = rms
    candidates = {name: {k: v.tolist() if isinstance(v, np.ndarray) else v for k, v in model.items()}
                  for name, model in models.items()}
    for name, model in models.items():
        candidates[name]['extrinsics_change_translation_mm'] = ((model['t'] - t0) * 1000).tolist()
        candidates[name]['extrinsics_change_rotation_deg'] = angle_deg(model['R'] @ R0.T)
    dump(out / 'candidates_DIAGNOSTIC_ONLY.json', {
        'production_modified': False, 'opencv_version': cv2.__version__,
        'rgb_intrinsics_fit': rgb_fit, 'ir_intrinsics_fit': ir_fit, 'candidates': candidates})
    print('FITS', json.dumps({'rgb': rgb_fit, 'ir': ir_fit}), flush=True)
    records = []
    for cap, path, frame in all_frames:
        pixels, z = fixed_depth_pixels(path, frame)
        for name, model in models.items():
            records.append(dict(capture=cap, frame=path.stem, split='validation' if cap in val_ids else 'training',
                                candidate=name, **metrics(frame, pixels, z, model)))
    dump(out / 'frame_metrics.json', records)
    scalar_keys = [k for k, v in records[0].items() if isinstance(v, (float, int)) and k != 'capture']
    by_pose = []
    for name in models:
        for cap in train_ids + val_ids:
            subset = [r for r in records if r['candidate'] == name and r['capture'] == cap]
            by_pose.append(dict(candidate=name, capture=cap, split=subset[0]['split'],
                                **{k: float(np.median([r[k] for r in subset])) for k in scalar_keys}))
    dump(out / 'pose_metrics.json', by_pose)
    val = [r for r in by_pose if r['split'] == 'validation']
    dump(out / 'validation_metrics.json', val)
    for row in val:
        print('VALIDATION', json.dumps({k: row[k] for k in ('candidate', 'capture', 'ir_to_rgb_cross_reprojection_rms_px',
              'board_center_disagreement_mm', 'depth_minus_ir_plane_median_mm', 'depth_minus_rgb_plane_median_mm')}), flush=True)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    labels = ['Factory', 'Extrinsics only', 'RGB intrinsics only', 'RGB intrinsics + extrinsics', 'Both intrinsics + extrinsics']
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.8), constrained_layout=True)
    cols = ['depth_minus_rgb_plane_median_mm', 'board_center_disagreement_mm', 'ir_to_rgb_cross_reprojection_rms_px']
    titles = ['Native depth − RGB board plane (mm)', 'IR/RGB board-centre disagreement (mm)', 'IR → RGB corner error (pixels)']
    for ax, key, title in zip(axes, cols, titles):
        for cap, marker in zip(val_ids, ['o', 's', '^']):
            values = [next(r[key] for r in val if r['capture'] == cap and r['candidate'] == name) for name in models]
            ax.plot(range(len(models)), values, marker=marker, label=f'Validation pose {cap}')
        ax.set_xticks(range(len(models)))
        ax.set_xticklabels(labels, rotation=38, ha='right', fontsize=9)
        ax.set_title(title, fontsize=10)
        ax.grid(alpha=.25)
        ax.axhline(0, color='black', linewidth=.6)
    axes[0].legend(fontsize=9)
    fig.suptitle('Unseen board placements: median of three exposures per pose\nNo depth fitting, no robot TF, no ICP; candidates fitted only to placements 1–12', fontsize=12)
    fig.savefig(out / 'held_out_comparison.png', dpi=160)
    plt.close(fig)


if __name__ == '__main__':
    main()
