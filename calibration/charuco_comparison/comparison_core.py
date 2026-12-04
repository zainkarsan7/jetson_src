"""Stationary RGB/PnP and aligned-depth comparison. No ICP or extrinsic solve."""
from collections import deque
import math
import cv2
import numpy as np


def image_array(msg):
    """Decode ROS Image stride/endianness directly, without cv_bridge."""
    formats = {'bgr8': ('u1', 3), 'rgb8': ('u1', 3), 'bgra8': ('u1', 4),
               'rgba8': ('u1', 4), 'mono8': ('u1', 1), '16UC1': ('u2', 1), '32FC1': ('f4', 1)}
    if msg.encoding not in formats:
        raise ValueError('Unsupported image encoding: ' + msg.encoding)
    dtype, channels = formats[msg.encoding]
    dtype = np.dtype(dtype).newbyteorder('>' if msg.is_bigendian else '<')
    row_bytes = msg.width * channels * dtype.itemsize
    if min(msg.width, msg.height) <= 0 or msg.step < row_bytes or len(msg.data) < msg.step * msg.height:
        raise ValueError('Invalid image dimensions, stride or buffer')
    shape = (msg.height, msg.width, channels) if channels > 1 else (msg.height, msg.width)
    strides = (msg.step, channels * dtype.itemsize, dtype.itemsize) if channels > 1 else (msg.step, dtype.itemsize)
    a = np.ndarray(shape, dtype=dtype, buffer=memoryview(msg.data), strides=strides).copy()
    if msg.encoding == '16UC1': return a.astype(np.float32) * 0.001
    if msg.encoding == '32FC1': return a.astype(np.float32)
    if msg.encoding == 'rgb8': return cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
    if msg.encoding == 'rgba8': return cv2.cvtColor(a, cv2.COLOR_RGBA2BGR)
    if msg.encoding == 'bgra8': return cv2.cvtColor(a, cv2.COLOR_BGRA2BGR)
    if msg.encoding == 'mono8': return cv2.cvtColor(a, cv2.COLOR_GRAY2BGR)
    return a


def rigid_matrix(translation, quaternion):
    q = np.asarray(quaternion, dtype=float)
    if not np.isfinite(q).all() or np.linalg.norm(q) < 1e-10:
        raise ValueError('Invalid TF quaternion')
    x, y, z, w = q / np.linalg.norm(q)
    t = np.eye(4)
    t[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                 [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                 [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    t[:3, 3] = translation
    if not np.isfinite(t).all(): raise ValueError('Invalid TF translation')
    return t


class SettlingWindow:
    def __init__(self, seconds, span, velocity, max_gap):
        self.seconds, self.span, self.velocity, self.max_gap = seconds, span, velocity, max_gap
        self.samples = deque()
        self.epoch = 0
        self.last_time = None
        self.quiet_since = None

    def add(self, stamp, q, velocities=None):
        q = np.asarray(q, dtype=float)
        if not np.isfinite(q).all():
            self.samples.clear(); self.quiet_since = None; self.epoch += 1; return
        gap = self.last_time is not None and (stamp <= self.last_time or stamp-self.last_time > self.max_gap)
        moving = velocities is not None and (not np.isfinite(velocities).all() or np.max(np.abs(velocities)) > self.velocity)
        if self.samples and np.max(np.abs(q-self.samples[-1][1])) > self.span: moving = True
        if gap or moving:
            self.samples.clear(); self.quiet_since = None; self.epoch += 1
        self.last_time = stamp
        if not moving and (not self.samples or stamp-self.samples[-1][0] >= 0.04):
            if self.quiet_since is None: self.quiet_since = stamp
            self.samples.append((stamp, q.copy()))
            if np.max(np.ptp(np.stack([s[1] for s in self.samples]), axis=0)) > self.span:
                self.samples.clear(); self.samples.append((stamp, q.copy()))
                self.quiet_since = stamp; self.epoch += 1
        while len(self.samples) > 2 and self.samples[1][0] < stamp-self.seconds:
            self.samples.popleft()

    def ready(self, now):
        if self.last_time is None or now-self.last_time > self.max_gap or now < self.last_time:
            return False, 'joint feedback missing/stale'
        if len(self.samples) < 2 or self.quiet_since is None or self.last_time-self.quiet_since < self.seconds:
            return False, 'waiting for settling window'
        if np.max(np.ptp(np.stack([s[1] for s in self.samples]), axis=0)) > self.span:
            return False, 'joint position changed during settling window'
        return True, 'stationary'


class BoardDetector:
    def __init__(self, cfg):
        self.cfg = cfg
        b = cfg['board']
        self.width = b['columns']*b['square_length_m']
        self.height = b['rows']*b['square_length_m']
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, b['dictionary']))
        if hasattr(cv2.aruco, 'CharucoBoard_create'):
            self.board = cv2.aruco.CharucoBoard_create(b['columns'], b['rows'], b['square_length_m'], b['marker_length_m'], dictionary)
        else:
            self.board = cv2.aruco.CharucoBoard((b['columns'], b['rows']), b['square_length_m'], b['marker_length_m'], dictionary)
        if hasattr(self.board, 'setLegacyPattern'): self.board.setLegacyPattern(b.get('legacy_pattern', False))
        params = cv2.aruco.DetectorParameters() if hasattr(cv2.aruco, 'DetectorParameters') else cv2.aruco.DetectorParameters_create()
        self.dictionary, self.parameters = dictionary, params
        self.detector = cv2.aruco.ArucoDetector(dictionary, params) if hasattr(cv2.aruco, 'ArucoDetector') else None
        self.object_points = np.asarray(self.board.getChessboardCorners() if hasattr(self.board, 'getChessboardCorners') else self.board.chessboardCorners)

    def detect(self, image, k, d):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray) if self.detector else cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.parameters)
        if ids is None: raise ValueError('No ArUco markers detected in RGBD crop')
        count, chess, chess_ids = cv2.aruco.interpolateCornersCharuco(corners, ids, gray, self.board, cameraMatrix=k, distCoeffs=d)
        if chess_ids is None or count < self.cfg['min_corners']:
            raise ValueError(f'Only {count} ChArUco corners; need {self.cfg["min_corners"]}')
        objects = self.object_points[chess_ids.ravel()].astype(np.float64)
        if np.linalg.matrix_rank(objects[:, :2]-objects[:, :2].mean(axis=0)) < 2:
            raise ValueError('Detected ChArUco corners are collinear')
        ok, rvec, tvec = cv2.solvePnP(objects, chess, k, d, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok: raise ValueError('RGB PnP failed')
        r = cv2.Rodrigues(rvec)[0]
        if np.min((objects@r.T+tvec.ravel())[:, 2]) <= 0: raise ValueError('PnP board behind camera')
        projected = cv2.projectPoints(objects, rvec, tvec, k, d)[0].reshape(-1, 2)
        errors = np.linalg.norm(projected-chess.reshape(-1, 2), axis=1)
        rms = float(np.sqrt(np.mean(errors**2)))
        if rms > self.cfg['max_reprojection_px']: raise ValueError(f'RGB reprojection RMS {rms:.3f} px exceeds limit')
        t = np.eye(4); t[:3, :3] = r; t[:3, 3] = tvec.ravel()
        # Planar PnP can have two plausible solutions. Record both raw IPPE errors;
        # do not hide a weak/ambiguous RGB pose behind depth or registration.
        candidates = []
        try:
            solutions = cv2.solvePnPGeneric(objects, chess, k, d, flags=cv2.SOLVEPNP_IPPE)
            for rv, tv in zip(solutions[1], solutions[2]):
                pix = cv2.projectPoints(objects, rv, tv, k, d)[0].reshape(-1, 2)
                candidates.append({'rms_px': float(np.sqrt(np.mean(np.sum((pix-chess.reshape(-1,2))**2, axis=1)))),
                                   'rvec': rv.ravel().tolist(), 'tvec_m': tv.ravel().tolist()})
        except cv2.error: pass
        return t, chess, chess_ids, {'corners': int(count), 'markers': len(ids), 'reprojection_rms_px': rms,
            'reprojection_max_px': float(errors.max()), 'ippe_candidates': candidates,
            'corner_span_board_m': np.ptp(objects[:, :2], axis=0).tolist()}


def stats_mm(values):
    v = np.asarray(values)*1000
    return {'median_mm': float(np.median(v)), 'p10_mm': float(np.percentile(v, 10)),
            'p90_mm': float(np.percentile(v, 90)), 'rms_mm': float(np.sqrt(np.mean(v*v))),
            'mad_mm': float(np.median(np.abs(v-np.median(v))))}


def depth_comparison(depth, k, d, camera_from_board, width, height, cfg):
    """Independent plane fit and unmodified depth residuals, no cloud alignment."""
    vv, uu = np.mgrid[0:depth.shape[0]:cfg['depth_stride'], 0:depth.shape[1]:cfg['depth_stride']]
    pixels = np.c_[uu.ravel(), vv.ravel()].astype(float)
    if len(pixels) > cfg['max_depth_points']:
        pixels = pixels[np.linspace(0, len(pixels)-1, cfg['max_depth_points'], dtype=int)]
    z = depth[pixels[:, 1].astype(int), pixels[:, 0].astype(int)].astype(float)
    uv = cv2.undistortPoints(pixels[:, None, :], k, d).reshape(-1, 2)
    rays = np.c_[uv, np.ones(len(uv))]
    pinhole = np.c_[(pixels[:,0]-k[0,2])/k[0,0], (pixels[:,1]-k[1,2])/k[1,1], np.ones(len(uv))]
    r, origin = camera_from_board[:3,:3], camera_from_board[:3,3]
    center = r@np.array([width/2, height/2, 0.])+origin
    normal = r[:,2].copy()
    if normal@center < 0: normal = -normal
    denominator = rays@normal
    expected_z = np.divide(normal@origin, denominator, out=np.full(len(rays), np.nan), where=np.abs(denominator)>1e-6)
    predicted = rays*expected_z[:,None]
    board = (predicted-origin)@r
    margin = cfg['board_margin_m']
    inside = (expected_z>0) & (board[:,0]>margin) & (board[:,0]<width-margin) & (board[:,1]>margin) & (board[:,1]<height-margin)
    valid = inside & np.isfinite(z) & (z>cfg['depth_min_m']) & (z<cfg['depth_max_m'])
    count = int(valid.sum()); eligible = int(inside.sum())
    if count < cfg['min_depth_points']:
        raise ValueError(f'Insufficient aligned depth on board: valid={count}, eligible={eligible}')
    xyz = rays[valid]*z[valid,None]
    xyz_pinhole = pinhole[valid]*z[valid,None]
    residual = (xyz-origin)@normal
    residual_pinhole = (xyz_pinhole-origin)@normal
    # Trim gross foreground/background contamination for the independent plane
    # fit only. All valid samples remain in the reported raw residual statistics.
    median = np.median(residual); mad = np.median(np.abs(residual-median))
    retained = np.abs(residual-median) <= max(.005, 4*1.4826*mad)
    q = xyz[retained]
    if len(q) < 30: raise ValueError('Insufficient depth-plane support')
    centroid = q.mean(axis=0)
    _, singular, vh = np.linalg.svd(q-centroid, full_matrices=False)
    nfit = vh[-1]
    if nfit@normal < 0: nfit = -nfit
    cosine = float(np.clip(nfit@normal, -1, 1))
    shift = float(nfit@(centroid-center)/cosine) if cosine > .05 else None
    report = {'eligible_pixels': eligible, 'valid_pixels': count, 'valid_fraction': count/max(1,eligible),
        'normal_residual': stats_mm(residual), 'optical_z_residual': stats_mm(z[valid]-expected_z[valid]),
        'pinhole_without_distortion_normal_residual': stats_mm(residual_pinhole),
        'plane_retained_points': len(q), 'plane_singular_values_m': singular.tolist(),
        'plane_rms_mm': float(np.sqrt(np.mean(((q-centroid)@nfit)**2))*1000),
        'plane_tilt_vs_rgb_deg': math.degrees(math.acos(cosine)),
        'plane_shift_at_rgb_center_mm': None if shift is None else shift*1000,
        'rgb_normal_camera': normal.tolist(), 'depth_normal_camera': nfit.tolist(),
        'depth_centroid_camera_m': centroid.tolist(),
        'sign_convention': 'positive normal residual is behind the RGB board plane, away from camera',
        'lateral_depth_translation_observable': False}
    arrays = {'pixels': pixels[valid], 'depth_points_camera': xyz, 'pinhole_points_camera': xyz_pinhole,
              'expected_points_camera': predicted[valid], 'normal_residual_m': residual, 'plane_retained': retained}
    return report, arrays


def mean_transform(transforms):
    out = np.eye(4)
    out[:3,3] = np.mean([t[:3,3] for t in transforms], axis=0)
    u, _, vh = np.linalg.svd(np.mean([t[:3,:3] for t in transforms], axis=0))
    out[:3,:3] = u@np.diag([1.,1.,np.linalg.det(u@vh)])@vh
    return out


def compare_pose(current, baseline, width, height):
    center = np.array([width/2, height/2, 0, 1.])
    delta = ((current@center)-(baseline@center))[:3]*1000
    cosine = np.clip((np.trace(baseline[:3,:3].T@current[:3,:3])-1)/2, -1, 1)
    return {'delta_center_base_mm': delta.tolist(), 'center_shift_mm': float(np.linalg.norm(delta)),
            'rotation_difference_deg': math.degrees(math.acos(float(cosine)))}
