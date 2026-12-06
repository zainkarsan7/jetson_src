import sys
import unittest
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as S
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from kerf_surface_support import (Config, image_array, project, analyse_observation,
    process_support, fuse_support, rgb_trace, local_depth)

def point(x=0, y=0, z=0): return S(x=x,y=y,z=z)
def stamp(s): return S(sec=int(s),nanosec=int(round((s-int(s))*1e9)))
def fixture():
    ob=S(cut_id='cut',source_plan_id='local_plan',feature_name='web',source_execution_version=9,
         geometry_version=2,pose_version=3,header=S(frame_id='world',stamp=stamp(2)),
         cut_pose=S(position=point(),orientation=S(x=0,y=0,z=0,w=1)),
         feature_start=point(),feature_end=point(.08),feature_inward=point(0,-1,0))
    sample=S(stamp=stamp(1),joint_stamp=stamp(.99),io_stamp=stamp(.99),position_valid=True,io_valid=True,
             tcp_position=point(.02),output_on=True,transfer=True,cutting_state=True,
             analog_valid=True,analog_domain=1,analog_input_value=3.5,arc_voltage_valid=False,arc_voltage_v=0)
    history=S(cut_id='cut',plan_id='local_plan',feature_id='web',execution_version=9,
              geometry_version=2,pose_version=3,header=S(frame_id='world',stamp=stamp(.5)),
              arm_cut_requested=True,truncated=False,samples=[sample])
    return ob,history,sample

class MultimodalTests(unittest.TestCase):
    def test_actual_tcp_only_votes_for_its_own_bin(self):
        ob,h,_=fixture();bins,status=process_support(h,ob,40,True)
        self.assertEqual(status,'AVAILABLE');self.assertEqual(sum(b['samples'] for b in bins),1)
        self.assertEqual(bins[10]['arc_samples'],1);self.assertEqual(bins[10]['voltage_support'],1)
        self.assertIsNone(bins[11]['voltage_support'])

    def test_wrong_attempt_not_joined(self):
        for field,value in [('plan_id','nominal_plan'),('execution_version',8),('geometry_version',1)]:
            ob,h,_=fixture();setattr(h,field,value)
            bins,status=process_support(h,ob,40)
            self.assertEqual(status,'LINEAGE_OR_FRAME_MISMATCH');self.assertEqual(sum(b['samples'] for b in bins),0)

    def test_stale_missing_and_post_inspection_telemetry_cannot_vote(self):
        for field,value in [('position_valid',False),('io_valid',False),('io_stamp',stamp(.6)),('stamp',stamp(2.1))]:
            ob,h,s=fixture();setattr(s,field,value)
            bins,_=process_support(h,ob,40);self.assertFalse(any(b['samples'] for b in bins))

    def test_false_arc_voltage_valid_stays_unavailable(self):
        ob,h,_=fixture();bins,_=process_support(h,ob,40,True,'arc_voltage')
        self.assertEqual(bins[10]['arc_samples'],1);self.assertEqual(bins[10]['voltage_samples'],0)

    def test_raw_current_domain_and_missing_transfer_excluded_from_voltage(self):
        for field,value in [('analog_domain',0),('transfer',False),('analog_valid',False)]:
            ob,h,s=fixture();setattr(s,field,value)
            bins,_=process_support(h,ob,40,True)
            self.assertEqual(bins[10]['voltage_samples'],0)

    def test_no_arm_cut_is_not_spatial_negative_evidence(self):
        ob,h,_=fixture();h.arm_cut_requested=False
        bins,status=process_support(h,ob,40)
        self.assertEqual(status,'NO_ARM_CUT_REQUESTED');self.assertFalse(any(b['samples'] for b in bins))

    def test_duplicate_process_sample_not_double_counted(self):
        ob,h,s=fixture();h.samples=[s,s]
        bins,_=process_support(h,ob,40);self.assertEqual(sum(b['samples'] for b in bins),1)

    def test_diagnostic_counts_use_same_timestamp_alignment_as_process_verdict(self):
        ob,h,s=fixture();h.samples=[]
        for i in range(5):
            x=deepcopy(s);x.joint_stamp=stamp(.99+i*.1)
            x.io_stamp=stamp(1.19+i*.1);x.stamp=stamp(1.20+i*.1);h.samples.append(x)
        bins,status=process_support(h,ob,40,True)
        self.assertEqual(status,'AVAILABLE')
        self.assertEqual(bins[10]['voltage_samples'],3)
        self.assertEqual(bins[10]['arc_samples'],3)

    def test_single_unpaired_io_reading_is_not_extrapolated(self):
        ob,h,s=fixture();s.io_stamp=stamp(.98)
        bins,status=process_support(h,ob,40,True)
        self.assertEqual(status,'NO_VALID_SPATIAL_SAMPLES')
        self.assertEqual(sum(b['samples'] for b in bins),0)

    def test_process_projection_respects_corrected_cut_pose(self):
        ob,h,s=fixture();ob.cut_pose.position.x=.01;s.tcp_position.x=.03
        bins,_=process_support(h,ob,40);self.assertEqual(bins[9]['samples']+bins[10]['samples'],1)
        self.assertEqual(bins[15]['samples'],0)

    def test_raw_16bit_depth_units_padding_and_endianness(self):
        raw=np.array([1000,2000,99,3000,0,99],dtype='>u2').tobytes()
        msg=S(encoding='16UC1',is_bigendian=True,width=2,height=2,step=6,data=raw)
        d=image_array(msg);np.testing.assert_allclose(d[0],[1,2]);self.assertEqual(d[1,0],3);self.assertTrue(np.isnan(d[1,1]))
        msg.data=raw[:-1]
        with self.assertRaises(ValueError):image_array(msg)

    def test_raw_rgb_bgr_channel_order(self):
        msg=S(encoding='bgr8',is_bigendian=False,width=1,height=1,step=3,data=bytes([10,20,30]))
        np.testing.assert_equal(image_array(msg),[[[30,20,10]]])

    def test_process_alone_does_not_identify_kerf(self):
        cfg=Config();s=np.linspace(0,1,81);z=np.linspace(-15,15,61);sg,zg=np.meshgrid(s,z)
        rgb=rgb_trace(np.ones((61,81,3))*.8,s,z,20,cfg)
        depth=local_depth(sg.ravel(),zg.ravel(),np.zeros(sg.size),rgb,80,cfg)
        process=[dict(samples=10,arc_samples=10,voltage_samples=10,voltage_support=1) for _ in range(20)]
        r=fuse_support([dict(rgb=rgb,depth=depth)]*4,cfg,process)
        self.assertEqual(r['identification'],'NO_SUPPORTED_TRACE');self.assertEqual(r['through_thickness'],'NOT_ASSESSED')
        self.assertFalse(r['recut_authorized']);self.assertEqual(r['residual_intervals'],[])

    def test_distorted_projection_matches_opencv(self):
        import cv2
        k=np.array([[300.,0,160],[0,305,120],[0,0,1]]);d=np.array([.1,-.03,.002,.001,.01,.01,.005,.001])
        p=np.array([[-.1,.04,.3],[.02,-.06,.3]])
        expected=cv2.projectPoints(p,np.zeros(3),np.zeros(3),k,d)[0].reshape(-1,2)
        np.testing.assert_allclose(project(p,k,d),expected,atol=1e-9)

    def test_raw_ribbon_does_not_require_idealized_profile_intersection(self):
        width,height=320,240;u,v=np.meshgrid(np.arange(width),np.arange(height))
        shade=.8-.65*np.exp(-.5*((v-122.5)/.9)**2)
        rgb=np.uint8(np.repeat(shade[:,:,None],3,axis=2)*255)
        depth=.314+ .002*np.exp(-.5*((v-122.5)/.9)**2)
        k=np.array([[300.,0,160],[0,300,120],[0,0,1]])
        transform=np.array([[1.,0,0,0],[0,0,1,0],[0,-1,0,.3],[0,0,0,1]])
        frame=analyse_observation(rgb,depth,k,np.zeros(8),transform,[-.04,0,0],[.04,0,0],[0,-1,0],Config())
        self.assertTrue(frame['depth']['plane_valid'])
        self.assertGreater(frame['rgb']['observed'].mean(),.9)
        self.assertLess(frame['raw_depth_pixels'],width*height)
        result=fuse_support([frame]*4,Config())
        self.assertEqual(result['identification'],'KERF_LIKE_TRACE')
        self.assertEqual(result['through_thickness'],'NOT_ASSESSED')

if __name__=='__main__':unittest.main()
