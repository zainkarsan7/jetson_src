"""Offline tests and optional replay of saved native capture triplets."""
import argparse
import copy
import json
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace as NS
import unittest

import cv2
import numpy as np
from capture_core import batch_quality, decode_native, save_batch, validate_geometry


def header(stamp=1000000000, frame='depth_camera_link'):
    return NS(stamp=NS(sec=stamp//1000000000, nanosec=stamp%1000000000), frame_id=frame)


def image(array, encoding, stamp=1000000000):
    return NS(header=header(stamp), encoding=encoding, is_bigendian=False,
              width=array.shape[1], height=array.shape[0], step=array.strides[0], data=array.tobytes())


def info_message(meta):
    return NS(header=header(meta['stamp_ns'], meta['frame']), width=meta['width'], height=meta['height'],
              k=meta['K'], d=meta['D'], r=meta.get('R', np.eye(3).ravel().tolist()),
              p=meta.get('P', [0.]*12), distortion_model=meta['model'], binning_x=0, binning_y=0,
              roi=NS(x_offset=0, y_offset=0, width=0, height=0, do_rectify=False))


class Tests(unittest.TestCase):
    def test_depth_units_and_ir_intensity(self):
        raw = image(np.array([[1000, 0], [1500, 65535]], np.uint16), '16UC1')
        self.assertAlmostEqual(float(decode_native(raw)[0, 0]), 1.0)
        self.assertEqual(int(decode_native(raw, True)[0, 0]), 1000)
        raw.encoding = 'mono16'
        with self.assertRaises(ValueError): decode_native(raw)

    def test_stride_and_endian(self):
        raw = NS(header=header(), encoding='16UC1', is_bigendian=True,
                 width=2, height=2, step=6, data=bytes([3,232,5,220,0,0,7,208,0,0,0,0]))
        np.testing.assert_allclose(decode_native(raw), [[1,1.5],[2,0]])
        raw.step=3
        with self.assertRaises(ValueError): decode_native(raw)

    def test_motion_and_shared_corners(self):
        camera = dict(frame='f',width=640,height=480,K=np.eye(3).ravel().tolist(),D=[],model='test')
        detection = dict(ids=list(range(12)),pixels=[[float(i),float(i%3)] for i in range(12)])
        frame = dict(rgb=camera,native=camera,rgb_detection=detection,ir_detection=copy.deepcopy(detection))
        frames = [copy.deepcopy(frame) for _ in range(3)]
        self.assertTrue(batch_quality(frames)['usable'])
        frames[2]['ir_detection']['pixels'][4][0] += 3
        self.assertFalse(batch_quality(frames)['usable'])
        frames[2] = copy.deepcopy(frame); frames[2]['ir_detection']['ids'] = [0,1]
        self.assertFalse(batch_quality(frames)['usable'])

    def test_geometry_rejects_mismatched_frame(self):
        camera = dict(frame='f',width=640,height=480,K=np.eye(3).ravel().tolist(),D=[],
                      binning=[0,0],roi=dict(width=0,height=0))
        validate_geometry((480,640,3),(480,640),(480,640),camera,camera,'f','f','f')
        with self.assertRaises(ValueError):
            validate_geometry((480,640,3),(480,640),(480,640),camera,camera,'f','other','f')


def replay(folder):
    pairs = []
    for path in sorted(Path(folder).glob('frame_*.npz')):
        data = np.load(path); meta = json.loads(path.with_suffix('.json').read_text())
        rgb = cv2.imread(str(path.with_name(path.stem+'_rgb.png')))
        ok, encoded = cv2.imencode('.png', rgb)
        assert ok
        rgb_msg = NS(header=header(meta['rgb_stamp_ns'],meta['rgb']['frame']), format='png', data=encoded.tobytes())
        ir = image(data['ir_u16'], 'mono16', meta['native_ir_stamp_ns'])
        depth = image(data['native_depth_m'], '32FC1', meta['native_depth_stamp_ns'])
        pairs.append((rgb_msg,ir,depth,info_message(meta['rgb']),info_message(meta['native'])))
    with tempfile.TemporaryDirectory(prefix='rgb_ir_replay_') as temporary:
        result, preview = save_batch(Path(temporary)/'replay',pairs,threading.Event())
        assert result['quality']['usable'], result
        assert len(preview)>0
        print(json.dumps(result,indent=2))


if __name__ == '__main__':
    parser=argparse.ArgumentParser(); parser.add_argument('--replay'); args=parser.parse_args()
    cv2.setNumThreads(1)
    result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Tests))
    if not result.wasSuccessful(): raise SystemExit(1)
    if args.replay: replay(args.replay)
