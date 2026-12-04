"""Offline snapshot validation; never installs or estimates a replacement calibration."""
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

BOARD = dict(dictionary='DICT_5X5_250', columns=5, rows=7,
             square_length_m=0.055, marker_length_m=0.041248,
             legacy_pattern=False)


def stamp_ns(stamp):
    return int(stamp.sec) * 1000000000 + int(stamp.nanosec)


def camera_info(info):
    return dict(frame=info.header.frame_id, stamp_ns=stamp_ns(info.header.stamp),
                width=info.width, height=info.height, K=list(info.k), D=list(info.d),
                R=list(info.r), P=list(info.p), model=info.distortion_model,
                binning=[info.binning_x, info.binning_y],
                roi=dict(x_offset=info.roi.x_offset, y_offset=info.roi.y_offset,
                         width=info.roi.width, height=info.roi.height,
                         do_rectify=info.roi.do_rectify))


def fingerprint(info):
    stable = {k: v for k, v in info.items() if k != 'stamp_ns'}
    return hashlib.sha256(json.dumps(stable, sort_keys=True).encode()).hexdigest()


def decode_native(msg, infrared=False):
    allowed = ('mono16', '16UC1') if infrared else ('16UC1', '32FC1')
    if msg.encoding not in allowed:
        raise ValueError('Unexpected native encoding ' + msg.encoding)
    dtype = np.dtype(('>' if msg.is_bigendian else '<') +
                     ('f4' if msg.encoding == '32FC1' else 'u2'))
    if min(msg.width, msg.height) <= 0 or msg.step < msg.width * dtype.itemsize or len(msg.data) < msg.step * msg.height:
        raise ValueError('Invalid native image dimensions/stride/buffer')
    array = np.ndarray((msg.height, msg.width), dtype=dtype,
                       buffer=memoryview(msg.data), strides=(msg.step, dtype.itemsize))
    if infrared:
        return array.astype(np.uint16)
    return array.astype(np.float32) * (0.001 if msg.encoding == '16UC1' else 1.0)


def validate_geometry(rgb_shape, ir_shape, depth_shape, rgb_info, depth_info,
                      rgb_frame, ir_frame, depth_frame):
    if tuple(rgb_shape[:2]) != (rgb_info['height'], rgb_info['width']):
        raise ValueError('RGB image and CameraInfo dimensions differ')
    if tuple(ir_shape[:2]) != tuple(depth_shape[:2]) or tuple(ir_shape[:2]) != (depth_info['height'], depth_info['width']):
        raise ValueError('Native IR/depth/CameraInfo dimensions differ')
    if rgb_frame != rgb_info['frame'] or not rgb_frame:
        raise ValueError('RGB image and CameraInfo frames differ')
    if ir_frame != depth_frame or depth_frame != depth_info['frame'] or not ir_frame:
        raise ValueError('Native IR/depth/CameraInfo frames differ')
    for info in (rgb_info, depth_info):
        k = np.asarray(info['K']).reshape(3, 3)
        if not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0 or not np.isfinite(info['D']).all():
            raise ValueError('Invalid calibration coefficients')
        if info['binning'] not in ([0, 0], [1, 1]):
            raise ValueError('Unexpected camera binning; preserve full native images')
        if info['roi']['width'] or info['roi']['height']:
            raise ValueError('Unexpected CameraInfo ROI; full-image capture required')


def normalize_ir(ir, gamma=0.5):
    low, high = np.percentile(ir, [1, 99])
    return np.uint8(np.clip((ir.astype(float) - low) / max(1, high-low), 0, 1)**gamma * 255)


class Corners:
    def __init__(self):
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, BOARD['dictionary']))
        if hasattr(cv2.aruco, 'CharucoBoard_create'):
            self.board = cv2.aruco.CharucoBoard_create(BOARD['columns'], BOARD['rows'],
                BOARD['square_length_m'], BOARD['marker_length_m'], self.dictionary)
        else:
            self.board = cv2.aruco.CharucoBoard((BOARD['columns'], BOARD['rows']),
                BOARD['square_length_m'], BOARD['marker_length_m'], self.dictionary)
        if hasattr(self.board, 'setLegacyPattern'):
            self.board.setLegacyPattern(BOARD['legacy_pattern'])
        self.objects = np.asarray(self.board.getChessboardCorners() if hasattr(self.board, 'getChessboardCorners')
                                  else self.board.chessboardCorners)
        self.parameters = (cv2.aruco.DetectorParameters() if hasattr(cv2.aruco, 'DetectorParameters')
                           else cv2.aruco.DetectorParameters_create())

    def detect(self, gray, info):
        markers, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.parameters)
        if ids is None:
            raise ValueError('No ArUco markers detected')
        # Deliberately omit K/D: use local homographies, so factory calibration
        # does not seed the corners that will later test that same calibration.
        count, pixels, corner_ids = cv2.aruco.interpolateCornersCharuco(markers, ids, gray, self.board)
        if corner_ids is None or count < 4:
            raise ValueError('Fewer than four ChArUco corners')
        objects = self.objects[corner_ids.ravel()].astype(np.float64)
        if np.linalg.matrix_rank(objects[:, :2] - objects[:, :2].mean(axis=0)) < 2:
            raise ValueError('ChArUco corners collinear')
        k = np.asarray(info['K']).reshape(3, 3); d = np.asarray(info['D'])
        ok, rv, tv = cv2.solvePnP(objects, pixels, k, d, flags=cv2.SOLVEPNP_ITERATIVE)
        pose = None; rms = None
        if ok:
            projected = cv2.projectPoints(objects, rv, tv, k, d)[0].reshape(-1, 2)
            rms = float(np.sqrt(np.mean(np.sum((projected - pixels.reshape(-1, 2))**2, axis=1))))
            if np.isfinite(rms) and np.isfinite(tv).all():
                pose = dict(rvec=rv.ravel().tolist(), tvec_m=tv.ravel().tolist())
            else:
                rms = None
        p = pixels.reshape(-1, 2)
        hull = cv2.convexHull(p.astype(np.float32))
        return dict(corners=int(count), markers=len(ids), ids=corner_ids.ravel().tolist(),
                    pixels=p.tolist(), object_points_m=objects.tolist(),
                    corner_method='charuco_local_homography_without_intrinsics',
                    factory_pnp=pose, factory_reprojection_rms_px=rms,
                    hull_fraction=float(cv2.contourArea(hull)/(gray.shape[0]*gray.shape[1])),
                    centroid_normalized=(p.mean(axis=0)/[gray.shape[1], gray.shape[0]]).tolist(),
                    span_normalized=(np.ptp(p, axis=0)/[gray.shape[1], gray.shape[0]]).tolist())

    def infrared(self, ir, info):
        options = []
        for gamma in (0.5, 1.0):
            gray = normalize_ir(ir, gamma)
            try:
                result = self.detect(gray, info)
                result['display_gamma'] = gamma
                options.append((result, gray))
            except (ValueError, cv2.error):
                pass
        if not options:
            raise ValueError('No usable IR ChArUco detection with either intensity normalization')
        # Corner coverage first; PnP RMS breaks ties only, never rejects a frame.
        return max(options, key=lambda x: (x[0]['corners'],
                   -(x[0]['factory_reprojection_rms_px'] if x[0]['factory_reprojection_rms_px'] is not None else float('inf'))))


def batch_quality(frames, minimum_common=12, maximum_drift_px=2.0):
    reasons = []
    if len(frames) < 3:
        reasons.append('Need three matched exposures')
    common_counts = []
    for i, frame in enumerate(frames):
        rgb = frame.get('rgb_detection', {}); ir = frame.get('ir_detection', {})
        common = set(rgb.get('ids', [])) & set(ir.get('ids', []))
        common_counts.append(len(common))
        if len(common) < minimum_common:
            reasons.append(f'frame {i+1}: {len(common)} shared corners; need {minimum_common}')
        for stream in ('rgb', 'native'):
            if fingerprint(frame[stream]) != fingerprint(frames[0][stream]):
                reasons.append(f'{stream} calibration changed within capture')
    drifts = {}
    for stream in ('rgb_detection', 'ir_detection'):
        base = frames[0].get(stream, {})
        first = dict(zip(base.get('ids', []), base.get('pixels', [])))
        drift = []
        for frame in frames[1:]:
            detection = frame.get(stream, {})
            current = dict(zip(detection.get('ids', []), detection.get('pixels', [])))
            shared = set(first) & set(current)
            if len(shared) >= minimum_common:
                drift.extend(np.linalg.norm(np.asarray(first[k])-current[k]) for k in shared)
        drifts[stream] = float(max(drift)) if drift else None
        if drift and max(drift) > maximum_drift_px:
            reasons.append(f'{stream}: board corner drift {max(drift):.2f}px exceeds {maximum_drift_px:.2f}px')
    return dict(usable=not reasons, reasons=reasons, shared_corner_counts=common_counts,
                corner_drift_max_px=drifts, minimum_common_corners=minimum_common,
                maximum_drift_px=maximum_drift_px,
                note='Snapshot quality only; factory PnP residual is diagnostic, not an acceptance gate')


def annotated(image, detection, label):
    out = image.copy()
    if out.ndim == 2:
        out = cv2.cvtColor(out, cv2.COLOR_GRAY2BGR)
    if detection:
        cv2.aruco.drawDetectedCornersCharuco(out, np.float32(detection['pixels']).reshape(-1, 1, 2),
                                           np.int32(detection['ids']).reshape(-1, 1))
        label += f' | {detection["corners"]} corners'
    cv2.putText(out, label, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA)
    return out


def save_batch(folder, pairs, cancel, minimum_common=12, maximum_drift_px=2.0):
    folder = Path(folder); folder.mkdir(parents=True, exist_ok=False)
    detector = Corners(); frames = []; preview = None
    for i, (rgb_msg, ir_msg, depth_msg, rgb_info_msg, depth_info_msg) in enumerate(pairs, 1):
        if cancel.is_set():
            raise ValueError('Capture canceled during processing; partial raw files retained')
        rgb = cv2.imdecode(np.frombuffer(rgb_msg.data, np.uint8), cv2.IMREAD_COLOR)
        if rgb is None:
            raise ValueError('RGB JPEG decode failed')
        ir = decode_native(ir_msg, True); depth = decode_native(depth_msg)
        rgb_info = camera_info(rgb_info_msg); depth_info = camera_info(depth_info_msg)
        validate_geometry(rgb.shape, ir.shape, depth.shape, rgb_info, depth_info,
                          rgb_msg.header.frame_id, ir_msg.header.frame_id, depth_msg.header.frame_id)
        meta = dict(rgb=rgb_info, native=depth_info, board=BOARD,
                    rgb_stamp_ns=stamp_ns(rgb_msg.header.stamp),
                    native_ir_stamp_ns=stamp_ns(ir_msg.header.stamp),
                    native_depth_stamp_ns=stamp_ns(depth_msg.header.stamp),
                    ir_depth_skew_us=(stamp_ns(ir_msg.header.stamp)-stamp_ns(depth_msg.header.stamp))/1000,
                    rgb_depth_skew_us=(stamp_ns(rgb_msg.header.stamp)-stamp_ns(depth_msg.header.stamp))/1000,
                    rgb_compressed_format=rgb_msg.format,
                    board_placement='independent pose; board may move between capture requests',
                    uses_robot_tf=False, calibration_modified=False, errors=[])
        np.savez_compressed(folder/f'frame_{i:02d}.npz', ir_u16=ir, native_depth_m=depth)
        # PNG is a lossless save of the decoded full camera JPEG; original bytes
        # are retained separately for exact reproducibility.
        if not cv2.imwrite(str(folder/f'frame_{i:02d}_rgb.png'), rgb):
            raise IOError('RGB PNG write failed')
        (folder/f'frame_{i:02d}_rgb_original.bin').write_bytes(bytes(rgb_msg.data))
        try:
            meta['rgb_detection'] = detector.detect(cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY), rgb_info)
        except (ValueError, cv2.error) as error:
            meta['errors'].append('RGB: '+str(error))
        ir_preview = normalize_ir(ir)
        try:
            meta['ir_detection'], ir_preview = detector.infrared(ir, depth_info)
        except (ValueError, cv2.error) as error:
            meta['errors'].append('IR: '+str(error))
        (folder/f'frame_{i:02d}.json').write_text(json.dumps(meta, indent=2, allow_nan=False))
        frames.append(meta)
        if i == 1:
            left = annotated(rgb, meta.get('rgb_detection'), 'Full RGB')
            right = annotated(ir_preview, meta.get('ir_detection'), 'Native IR')
            cv2.imwrite(str(folder/'rgb_overlay.png'), left)
            cv2.imwrite(str(folder/'ir_overlay.png'), right)
            width = 720
            left = cv2.resize(left, (width, round(left.shape[0]*width/left.shape[1])))
            right = cv2.resize(right, (width, round(right.shape[0]*width/right.shape[1])))
            canvas = np.zeros((max(left.shape[0], right.shape[0]), width*2, 3), np.uint8)
            canvas[:left.shape[0], :width] = left; canvas[:right.shape[0], width:] = right
            preview = canvas
    quality = batch_quality(frames, minimum_common, maximum_drift_px)
    report = dict(path=str(folder), quality=quality, frames=len(frames),
                  rgb_size=[frames[0]['rgb']['width'], frames[0]['rgb']['height']],
                  ir_size=[frames[0]['native']['width'], frames[0]['native']['height']],
                  calibration_fingerprints={s: fingerprint(frames[0][s]) for s in ('rgb', 'native')},
                  view_descriptor={s: {k: frames[0].get(s, {}).get(k) for k in
                      ('centroid_normalized', 'span_normalized', 'hull_fraction', 'factory_pnp')}
                      for s in ('rgb_detection', 'ir_detection')},
                  calibration_modified=False)
    if cancel.is_set():
        report['quality']['usable'] = False
        report['quality']['reasons'].append('Canceled before completion')
    (folder/'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False))
    label = 'USABLE' if quality['usable'] else 'RETRY - raw images retained'
    cv2.putText(preview, label, (12, preview.shape[0]-16), cv2.FONT_HERSHEY_SIMPLEX, .65,
                (0, 255, 0) if quality['usable'] else (0, 140, 255), 2, cv2.LINE_AA)
    cv2.imwrite(str(folder/'preview.png'), preview)
    ok, jpeg = cv2.imencode('.jpg', preview, [cv2.IMWRITE_JPEG_QUALITY, 80])
    return report, jpeg.tobytes() if ok else b''
