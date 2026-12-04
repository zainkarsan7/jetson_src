#!/usr/bin/env python3
import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest
import cv2
import numpy as np
from cloud_core import transform,load_models,analyze_frame,check_live_calibration,compare_baseline

SESSION=Path(sys.argv.pop(1)) if len(sys.argv)>1 else None


class TestCloud(unittest.TestCase):
    def test_transform_direction(self):
        T=np.eye(4);T[:3,:3]=[[0,-1,0],[1,0,0],[0,0,1]];T[:3,3]=[1,2,3]
        np.testing.assert_allclose(transform(np.array([[1.,0,2]]),T),[[1,3,5]])

    @unittest.skipIf(SESSION is None,'Pass saved session for real snapshot replay')
    def test_saved_frame(self):
        models=load_models(SESSION/'offline_evaluation/candidates_DIAGNOSTIC_ONLY.json')
        p=SESSION/'capture_013/frame_02.json'
        T=np.eye(4);T[:3,3]=[.1,.2,.3]
        a,cloud=analyze_frame(p,T,models)
        b,zero=analyze_frame(p,np.eye(4),models)
        for name in cloud:
            np.testing.assert_allclose(cloud[name]-zero[name],np.broadcast_to(T[:3,3],cloud[name].shape),atol=2e-7)
            self.assertTrue(np.isfinite(cloud[name]).all())
        self.assertLessEqual(len(cloud['original']),20000)
        # Independently check original -> corrected relation; correction applied
        # once in RGB coordinates, before the shared base transform.
        f,c=models['factory'],models['extrinsics_only']
        ir=(zero['original'].astype(float)-f['t']) @ f['R']
        expected=ir @ c['R'].T+c['t']
        np.testing.assert_allclose(zero['corrected'],expected,atol=2e-7)
        row=next(x for x in json.loads((SESSION/'offline_evaluation/frame_metrics.json').read_text())
                 if x['capture']==13 and x['frame']=='frame_02' and x['candidate']=='extrinsics_only')
        self.assertAlmostEqual(a['metrics']['corrected']['depth_minus_rgb_plane_median_mm'],row['depth_minus_rgb_plane_median_mm'],places=7)
        meta=json.loads(p.read_text());meta['rgb']['K'][0]+=.1
        with self.assertRaises(ValueError):check_live_calibration(meta,f)
        self.assertLess(compare_baseline(a,a)['rgb_board_center_delta_norm_mm'],1e-8)
        # Tangential centroid change due to cropping must not be called plane motion.
        moved=copy.deepcopy(a)
        for name in ('original','corrected'):
            n=np.array(a['planes'][name]['normal_base'])
            tangent=np.cross(n,[1,0,0])*.1
            moved['planes'][name]['center_base_m']=(np.array(a['planes'][name]['center_base_m'])+tangent).tolist()
        result=compare_baseline(moved,a)
        for plane in result['planes'].values():self.assertAlmostEqual(plane['change_from_baseline_mm'],0.,places=8)


if __name__=='__main__':
    cv2.setNumThreads(1)
    unittest.main()
