"""Offline geometry and acquisition-window tests. No ROS graph or hardware."""
import unittest
from pathlib import Path
from types import SimpleNamespace
import cv2
import numpy as np
import yaml
from comparison_core import image_array, rigid_matrix, SettlingWindow, BoardDetector, depth_comparison, compare_pose

CFG=yaml.safe_load(Path(__file__).with_name('config.yaml').read_text())


class ComparisonTests(unittest.TestCase):
    def test_image_padding_endianness_and_units(self):
        for dtype,encoding,scale in [('>u2','16UC1',.001),('<u2','16UC1',.001),('>f4','32FC1',1.)]:
            a=np.array([[100,200],[300,400]],dtype=dtype)
            data=b''.join(row.tobytes()+b'padding!' for row in a)
            msg=SimpleNamespace(width=2,height=2,encoding=encoding,is_bigendian=dtype.startswith('>'),step=2*a.dtype.itemsize+8,data=data)
            np.testing.assert_allclose(image_array(msg),a.astype(float)*scale,rtol=1e-6)

    def test_image_bad_buffer_rejected(self):
        m=SimpleNamespace(width=2,height=2,encoding='32FC1',is_bigendian=False,step=8,data=b'123')
        with self.assertRaises(ValueError): image_array(m)

    def test_transform_direction(self):
        t=rigid_matrix([1,2,3],[0,0,2**-.5,2**-.5])
        np.testing.assert_allclose(t@np.array([1.,0,0,1]),[1,3,3,1],atol=1e-12)
        other=t.copy();other[:3,3]+=[.01,-.02,.003]
        result=compare_pose(other,t,.275,.385)
        np.testing.assert_allclose(result['delta_center_base_mm'],[10,-20,3],atol=1e-10)
        self.assertAlmostEqual(result['rotation_difference_deg'],0.,places=5)

    def test_window_requires_settling_and_restarts_after_gap(self):
        w=SettlingWindow(2,.001,.01,.3)
        for stamp in np.arange(0,2.21,.01): w.add(float(stamp),np.zeros(6),np.zeros(6))
        self.assertTrue(w.ready(2.21)[0])
        epoch=w.epoch
        w.add(2.7,np.zeros(6),np.zeros(6))
        self.assertGreater(w.epoch,epoch)
        self.assertFalse(w.ready(2.7)[0])
        for stamp in np.arange(2.71,4.92,.01): w.add(float(stamp),np.zeros(6),np.zeros(6))
        self.assertTrue(w.ready(4.92)[0])
        self.assertFalse(w.ready(5.5)[0])

    def test_window_detects_slow_drift_and_velocity(self):
        w=SettlingWindow(2,.001,.01,.3)
        for stamp in np.arange(0,4,.01):
            w.add(float(stamp),np.ones(6)*stamp*.002,None)
            self.assertFalse(w.ready(float(stamp))[0])
        for stamp in np.arange(4,6.21,.01): w.add(float(stamp),np.zeros(6),np.zeros(6))
        self.assertTrue(w.ready(6.21)[0])
        w.add(6.22,np.zeros(6),np.ones(6)*.02)
        self.assertFalse(w.ready(6.22)[0])

    def plane_data(self, distortion=False, shift=.005):
        k=np.array([[400.,0,320],[0,400,240],[0,0,1.]])
        d=np.array([.4,-.1,.002,.001,.02]) if distortion else np.zeros(5)
        t=np.eye(4);t[:3,3]=[-.1375,-.1925,.65]
        if distortion: t[:3,:3]=cv2.Rodrigues(np.array([.1,.35,.02]))[0]
        vv,uu=np.mgrid[:480,:640]
        pixels=np.c_[uu.ravel(),vv.ravel()].astype(float)
        rays=np.c_[cv2.undistortPoints(pixels[:,None,:],k,d).reshape(-1,2),np.ones(len(pixels))]
        n=t[:3,2]
        z=(n@t[:3,3]+shift)/(rays@n)
        return z.reshape(480,640),k,d,t

    def test_normal_depth_shift_without_cloud_alignment(self):
        depth,k,d,t=self.plane_data()
        report,arrays=depth_comparison(depth,k,d,t,.275,.385,CFG)
        self.assertAlmostEqual(report['normal_residual']['median_mm'],5,places=7)
        self.assertAlmostEqual(report['plane_shift_at_rgb_center_mm'],5,places=7)
        self.assertLess(report['plane_tilt_vs_rgb_deg'],1e-5)
        self.assertLess(report['plane_rms_mm'],1e-8)
        self.assertFalse(report['lateral_depth_translation_observable'])
        np.testing.assert_allclose(arrays['depth_points_camera'][:,2],.655,atol=1e-12)

    def test_distorted_rays_match_pnp_camera_model(self):
        depth,k,d,t=self.plane_data(distortion=True,shift=0)
        report,_=depth_comparison(depth,k,d,t,.275,.385,CFG)
        self.assertLess(report['normal_residual']['rms_mm'],1e-8)
        self.assertGreater(report['pinhole_without_distortion_normal_residual']['rms_mm'],.1)

    def test_raw_depth_outliers_remain_in_statistics(self):
        depth,k,d,t=self.plane_data(shift=0)
        depth[220:230,300:320]+=.2
        report,arrays=depth_comparison(depth,k,d,t,.275,.385,CFG)
        self.assertGreater(report['normal_residual']['rms_mm'],1.)
        self.assertLess(report['plane_retained_points'],report['valid_pixels'])
        self.assertAlmostEqual(report['plane_shift_at_rgb_center_mm'],0,places=7)
        self.assertGreater(arrays['normal_residual_m'].max(),.19)

    def test_generated_board_detection(self):
        detector=BoardDetector(CFG)
        size=(550,770)
        gray=detector.board.generateImage(size) if hasattr(detector.board,'generateImage') else detector.board.draw(size)
        gray=cv2.copyMakeBorder(gray,40,40,40,40,cv2.BORDER_CONSTANT,value=255)
        image=cv2.cvtColor(gray,cv2.COLOR_GRAY2BGR)
        k=np.array([[1000.,0,image.shape[1]/2],[0,1000.,image.shape[0]/2],[0,0,1.]])
        t,corners,ids,report=detector.detect(image,k,np.zeros(5))
        self.assertGreaterEqual(report['corners'],20)
        self.assertLess(report['reprojection_rms_px'],.2)
        self.assertGreater(t[2,3],.1)


if __name__=='__main__':
    print('OpenCV',cv2.__version__,cv2.__file__,flush=True)
    unittest.main(verbosity=2)
