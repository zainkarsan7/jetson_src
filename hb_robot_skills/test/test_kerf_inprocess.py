"""Real ROS message types, but no ROS context, publishers, executor or network."""
from pathlib import Path
import sys, math, copy, unittest
import numpy as np
import rclpy
from rclpy.serialization import serialize_message, deserialize_message
from hb_robot_interfaces.msg import KerfObservation,KerfProcessHistory,KerfProcessSample,CutInterval,KerfLaserProfile,KerfLaserBin,KerfIdentification
from geometry_msgs.msg import Point,Vector3
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from kerf_inprocess import InProcessKerf, TOPICS
from kerf_identification_engine import ns

def stamp(t):
 from builtin_interfaces.msg import Time
 return Time(sec=int(t),nanosec=int(round((t-int(t))*1e9)))

def fixture():
    ob=KerfObservation();ob.header.frame_id='world';ob.cut_id='cut';ob.feature_name='web';ob.inspection_id=42
    ob.source_plan_id='plan';ob.source_execution_version=5;ob.geometry_version=2;ob.pose_version=3;ob.cut_pose.orientation.w=1.
    ob.feature_start.x=-.04;ob.feature_end.x=.04;ob.feature_inward.y=-1.
    interval=CutInterval(segment_id='web',s0=0.,s1=1.);ob.attempted_intervals=[interval]
    ob.camera_pose.header.frame_id='world';ob.camera_pose.child_frame_id='rgb'
    ob.camera_pose.transform.translation.y=.3;ob.camera_pose.transform.rotation.x=math.sqrt(.5);ob.camera_pose.transform.rotation.w=math.sqrt(.5)
    info=ob.camera_info;info.width=320;info.height=240;info.k=[300.,0.,160.,0.,300.,120.,0.,0.,1.];info.header.frame_id='rgb'
    u,v=np.meshgrid(np.arange(320),np.arange(240));shade=.8-.65*np.exp(-.5*((v-132.5)/.9)**2)
    rgb=np.uint8(np.repeat(shade[:,:,None],3,axis=2)*255);depth=np.float32(.314+.002*np.exp(-.5*((v-132.5)/.9)**2))
    for m,data,encoding in [(ob.rgb,rgb,'rgb8'),(ob.depth,depth,'32FC1')]:
     m.width=320;m.height=240;m.step=data.strides[0];m.encoding=encoding;m.header.frame_id='rgb';m.data=data.tobytes()
    h=KerfProcessHistory();h.header.frame_id='world';h.header.stamp=stamp(1);h.cut_id='cut';h.plan_id='plan';h.feature_id='web'
    h.execution_version=5;h.geometry_version=2;h.pose_version=3;h.feature_geometry_valid=True;h.attempt_finished=True;h.motion_finished=True;h.arm_cut_requested=True
    h.cut_pose=ob.cut_pose;h.feature_start=ob.feature_start;h.feature_end=ob.feature_end;h.feature_inward=ob.feature_inward;h.attempted_intervals=[interval]
    for i,x in enumerate(np.linspace(-.04,.04,81)):
     t=2+i*.1;m=KerfProcessSample();m.stamp=stamp(t);m.joint_stamp=stamp(t-.01);m.io_stamp=stamp(t-.01)
     m.position_valid=m.io_valid=m.output_on=m.transfer=m.cutting_state=m.analog_valid=True;m.analog_domain=1;m.analog_input_value=3.5
     m.tcp_position=Point(x=float(x),y=.01,z=0.);m.torch_axis=Vector3(x=0.,y=-1.,z=0.);h.samples.append(m)
    p=KerfLaserProfile();p.header.frame_id='world';p.inspection_id=42;p.cut_id='cut';p.feature_id='web';p.source_plan_id='plan';p.source_execution_version=5
    p.geometry_version=2;p.pose_version=3;p.sweep_completed=p.registration_valid=True
    for i in range(40):
     b=KerfLaserBin();b.interval=CutInterval(segment_id='web',s0=i/40,s1=(i+1)/40);b.sample_cells=3
     b.cell_valid_readings=[5,5,5];b.cell_no_edge_readings=[0,0,0];b.cell_median_width_m=[.0016]*3;p.bins.append(b)
    ob.header.stamp=stamp(20);ob.rgb.header.stamp=ob.header.stamp;ob.depth.header.stamp=ob.header.stamp
    return ob,h,p

class LocalInferenceTests(unittest.TestCase):
    def setUp(self):
        self.core=InProcessKerf(str(Path(__file__).resolve().parents[1]/'config/kerf_identification.yaml'))
        self.ob,self.h,self.laser=fixture()
    def call(self,op,msg=None,histories=(),enabled=()):
        results,out,logs=self.core.call(op,None if msg is None else serialize_message(msg),
            [serialize_message(h) for h in histories],list(enabled))
        return [deserialize_message(x,KerfIdentification) for x in results],dict(out),logs
    def frames(self):
        for i in range(3):
            self.ob.header.stamp=stamp(20+i)
            results,_,_=self.call('observation',self.ob,[self.h] if i==0 else [])
        return results[-1]
    def test_measured_join_survives_partial_recut_and_reinspection(self):
        self._exercise_join_lifecycle(False)

    def test_later_process_fault_preserves_join_through_recut_and_reinspection(self):
        self._exercise_join_lifecycle(True)

    def _exercise_join_lifecycle(self,later_fault):
        self.core.engine.support_policy="extremity_inboard"
        from kerf_operational_support import reentry_join
        self.ob.feature_name=self.h.feature_id=self.laser.feature_id='top_flange'
        for message in (self.ob,self.h):
            for interval in message.attempted_intervals:interval.segment_id='top_flange'
        for b in self.laser.bins:b.interval.segment_id='top_flange'
        template=copy.deepcopy(self.h.samples[0]);self.h.samples=[];t=2.
        for positions,on in [([.008,.007,.006,.005,.004],True),
                ([.004,.006,.008,.009],False),(np.linspace(.009,.080,72),True)]:
            for x in positions:
                s=copy.deepcopy(template);s.stamp=s.io_stamp=s.joint_stamp=stamp(t);t+=.1
                s.tcp_position.x=-.04+float(x)
                s.output_on=s.transfer=s.cutting_state=on;s.analog_input_value=4.5 if on else 0.
                self.h.samples.append(s)
        if later_fault:
            self.h.motion_finished=False
            for j in range(4):
                s=copy.deepcopy(self.h.samples[-1]);s.stamp=s.io_stamp=s.joint_stamp=stamp(t);t+=.1
                s.tcp_position.x=.03+j*.001
                s.output_on=s.transfer=s.cutting_state=j>0
                self.h.samples.append(s)
        self.frames()
        first=self.call('laser',self.laser)[0][-1]
        join=reentry_join(first.support_policy);self.assertIsNotNone(join)
        accepted=[b for b in first.bins if b.reason=='flange_reentry_join_gap_confirmed']
        self.assertTrue(accepted);self.assertTrue(all(b.process_coverage<1 and b.verdict==1 for b in accepted))

        partial=copy.deepcopy(self.h);partial.header.stamp=stamp(30.)
        partial.plan_id='partial_recut';partial.execution_version+=1
        partial.attempted_intervals[0].s0=.35;partial.attempted_intervals[0].s1=.375
        partial.samples=[]
        for i,x in enumerate(np.linspace(.028,.030,5)):
            s=copy.deepcopy(template);s.stamp=s.io_stamp=s.joint_stamp=stamp(31.+.1*i)
            s.tcp_position.x=-.04+float(x);s.analog_input_value=4.5;partial.samples.append(s)
        self.ob.source_plan_id=partial.plan_id;self.ob.source_execution_version=partial.execution_version
        self.ob.inspection_id=43;self.ob.attempted_intervals=partial.attempted_intervals
        for i in range(3):
            self.ob.header.stamp=stamp(40.+i)
            self.call('observation',self.ob,[partial] if i==0 else [])
        self.laser.inspection_id=43;self.laser.source_plan_id=partial.plan_id
        self.laser.source_execution_version=partial.execution_version
        result,_,logs=self.call('laser',self.laser);result=result[-1]
        self.assertEqual(reentry_join(result.support_policy),join)
        accepted=[b for b in result.bins if b.reason=='flange_reentry_join_gap_confirmed']
        self.assertTrue(accepted)
        self.assertTrue(all(b.verdict==1 and b.gap_support==1 and b.combined_support==1 and b.process_coverage<1 for b in accepted))
        self.assertTrue(any('retained=1' in text and 'source_plan=plan ' in text and 'current_plan=partial_recut' in text for _,text in logs))
        # New measured no-gap cells override retained green evidence and join provenance.
        for b in self.laser.bins:
            if min(b.interval.s1,join[1])>max(b.interval.s0,join[0]):
                b.cell_valid_readings=[0,0,0];b.cell_no_edge_readings=[100,100,100]
                b.cell_median_width_m=[float('nan')]*3
        result=self.call('laser',self.laser)[0][-1]
        join_bins=[b for b in result.bins if min(b.s1,join[1])>max(b.s0,join[0])+1e-9]
        self.assertTrue(join_bins);self.assertTrue(all(b.verdict==2 for b in join_bins))
        self.assertFalse(rclpy.ok())


    def test_no_ros_context_needed_and_laser_is_local(self):
        self.assertFalse(rclpy.ok())
        result=self.frames();self.assertEqual(result.frames,3)
        self.assertTrue(all(b.verdict==b.UNKNOWN for b in result.bins))
        results,out,_=self.call('laser',self.laser,enabled=TOPICS)
        self.assertEqual(results[-1].identification,'KERF')
        self.assertAlmostEqual(results[-1].gap_weight,.5)
        self.assertEqual(self.core.engine.voltage_policy,'above_idle')
        self.assertTrue(all(b.verdict==b.KERF for b in results[-1].bins))
        self.assertIn('/inspect_cut_server/diagnostics/pixel_overlay/compressed',out)
        self.laser.bins[10].cell_valid_readings=[0,0,0]
        self.laser.bins[10].cell_no_edge_readings=[5,5,5]
        self.laser.bins[10].cell_median_width_m=[float('nan')]*3
        results,_,_=self.call('laser',self.laser)
        self.assertEqual(results[-1].bins[10].verdict,2)
        self.assertEqual(results[-1].bins[9].verdict,1)
        self.assertFalse(rclpy.ok())
    def test_legacy_backcut_partial_process_does_not_veto_complete_laser_gap(self):
        self.core.engine.support_policy="gap_weighted"
        self.core.engine.gap_weight=.8
        self.core.engine.score_formula="S=0.80G+0.20P"
        self.h.motion_finished=False;self.h.samples=self.h.samples[:6]
        for i,sample in enumerate(self.h.samples):sample.tcp_position.x=-.04+.003-i*.0005
        self.frames()
        results,out,logs=self.call('laser',self.laser,enabled=TOPICS)
        result=results[-1]
        green=[b for b in result.bins if b.verdict==b.KERF]
        self.assertGreater(len(green),0)
        self.assertAlmostEqual(sum(b.s1-b.s0 for b in green),1.)
        self.assertAlmostEqual(sum((b.s1-b.s0)*b.process_support for b in green if math.isfinite(b.process_support))*.08,.0025)
        self.assertEqual(result.support_policy,'gap_weighted');self.assertAlmostEqual(result.gap_weight,.8)
        self.assertEqual(result.identification,'KERF')
        self.assertTrue(all(abs(a.s1-b.s0)<1e-8 for a,b in zip(result.bins,result.bins[1:])))
        self.assertIn('/inspect_cut_server/diagnostics/pixel_overlay/compressed',out)
        self.assertTrue(any('KERF SPATIAL SUPPORT' in text for _,text in logs))
        self.assertFalse(any(level=='warning' for level,_ in logs))
        self.assertFalse(rclpy.ok())
    def test_legacy_complete_laser_missing_process_tail_passes_without_filling_p(self):
        self.core.engine.support_policy="gap_weighted"
        self.core.engine.gap_weight=.8
        self.core.engine.score_formula="S=0.80G+0.20P"
        self.h.motion_finished=False
        self.h.samples=self.h.samples[:76] # 75 mm observed process, last 5 mm missing.
        self.frames()
        results,out,logs=self.call('laser',self.laser,enabled=TOPICS)
        result=results[-1]
        self.assertEqual(result.identification,'KERF')
        unassessed=[b for b in result.bins if b.process_coverage==0]
        self.assertTrue(unassessed)
        self.assertGreater(sum(b.s1-b.s0 for b in unassessed),0.)
        self.assertTrue(all(b.verdict==b.KERF and math.isnan(b.process_support) and
                            b.gap_support==1 and abs(b.combined_support-.8)<1e-8 for b in unassessed))
        self.assertIn('/inspect_cut_server/diagnostics/pixel_overlay/compressed',out)
        self.assertFalse(any(level=='warning' for level,_ in logs))
    def test_no_image_trace_and_known_no_process_recut_full_line(self):
        self.h.arm_cut_requested=False;self.h.samples=[]
        self.ob.rgb.data=bytes([180])*(320*240*3)
        self.ob.depth.data=np.full((240,320),.314,dtype=np.float32).tobytes()
        result=self.frames()
        self.assertTrue(all(not b.trace_located for b in result.bins))
        for b in result.bins:
            self.assertEqual(b.verdict,b.UNKNOWN)  # Gap-led verdict waits for assessed laser cells.
            self.assertNotEqual(b.reason,'extremity_10pct_unknown_unassessed')
        self.assertEqual(result.bins[0].s0,0.);self.assertEqual(result.bins[-1].s1,1.)
        self.assertTrue(all(b.process_coverage>.999 and b.process_support==0 for b in result.bins))
        for b in self.laser.bins:
            b.cell_valid_readings=[0,0,0];b.cell_no_edge_readings=[5,5,5];b.cell_median_width_m=[float('nan')]*3
        result=self.call('laser',self.laser)[0][-1]
        self.assertTrue(all(b.verdict==b.NO_SUPPORT for b in result.bins))
    def test_shared_inboard_override_is_recorded_in_original_feature_coordinates(self):
        from kerf_operational_support import edge_fraction
        self.core=InProcessKerf(str(Path(__file__).resolve().parents[1]/'config/kerf_identification.yaml'),.009)
        self.ob.feature_name=self.h.feature_id=self.laser.feature_id='top_flange'
        for message in (self.ob,self.h):
            for interval in message.attempted_intervals: interval.segment_id='top_flange'
        for b in self.laser.bins:b.interval.segment_id='top_flange'
        result=self.frames()
        self.assertAlmostEqual(edge_fraction(result.support_policy),.009/.08)
        result=self.call('laser',self.laser)[0][-1]
        self.assertEqual(result.identification,'KERF')
        self.assertAlmostEqual(result.feature_length_m,.08)
        self.assertTrue(any(abs(b.s1-.1125)<1e-10 for b in result.bins))
        self.assertTrue(any(abs(b.s0-.8875)<1e-10 for b in result.bins))
        self.assertFalse(rclpy.ok())
    def test_sparse_laser_counts_accumulate_on_rescan_without_duplicate_votes(self):
        self.frames()
        for b in self.laser.bins:
            b.cell_valid_readings=[2,2,2];b.cell_no_edge_readings=[1,1,1]
        result=self.call('laser',self.laser)[0][-1]
        self.assertTrue(all(b.gap_coverage==0 for b in result.bins))
        result=self.call('laser',self.laser)[0][-1]
        self.assertTrue(all(b.gap_coverage==0 for b in result.bins))
        self.ob.inspection_id=43;self.ob.header.stamp=stamp(30)
        self.call('observation',self.ob)
        self.ob.header.stamp=stamp(31);self.call('observation',self.ob)
        self.ob.header.stamp=stamp(32);self.call('observation',self.ob)
        self.laser.inspection_id=43
        for b in self.laser.bins:b.cell_no_edge_readings=[0,0,0]
        result=self.call('laser',self.laser)[0][-1]
        self.assertTrue(all(b.gap_coverage==1 and b.gap_support==1 for b in result.bins))
        self.assertEqual(result.identification,'KERF')
        self.assertFalse(rclpy.ok())
    def test_missing_history_is_unknown_not_measured_zero(self):
        result=self.call('observation',self.ob)[0][-1]
        self.assertTrue(all(b.verdict==b.UNKNOWN for b in result.bins))
    def test_depth_location_survives_compaction_and_does_not_change_p_g(self):
        self.ob.rgb.data=bytes([180])*(320*240*3)
        result=self.frames()
        located=[b for b in result.bins if b.trace_located]
        self.assertGreater(len(located),len(result.bins)*.8)
        self.assertTrue(all(b.classification==4 for b in located))
        self.assertTrue(all(b.rgb_support_fraction==0 for b in result.bins))
        self.assertTrue(all(b.verdict==b.UNKNOWN for b in result.bins))
        self.ob.header.stamp=stamp(24)
        _,out,logs=self.call('observation',self.ob,enabled=TOPICS)
        self.assertIn('/inspect_cut_server/diagnostics/depth_residual/compressed',out)
        self.assertFalse(any(level=='warning' for level,_ in logs))
        result=self.call('laser',self.laser)[0][-1]
        self.assertEqual(result.identification,'KERF')
        self.assertTrue(all(b.verdict==b.KERF for b in result.bins))
    def test_late_rviz_can_receive_markers_without_image_subscribers(self):
        _,out,_=self.call('observation',self.ob)
        self.assertIn('/inspect_cut_server/diagnostics/bins',out)
        self.assertNotIn('/kerf_identification/pixel_overlay/compressed',out)
    def test_exact_exposure_is_counted_once_and_errors_are_synchronous(self):
        self.call('observation',self.ob)
        result=self.call('observation',self.ob)[0][-1];self.assertEqual(result.frames,1)
        self.ob.header.stamp=stamp(21);self.ob.depth.width=319
        with self.assertRaises(ValueError):self.call('observation',self.ob)
    def test_old_feature_update_cannot_replace_current_overlay(self):
        self.frames();old=copy.deepcopy(self.laser)
        self.ob.inspection_id=43;self.ob.feature_name='next_flange';self.ob.header.stamp=stamp(30)
        self.call('observation',self.ob,enabled=TOPICS)
        _,out,_=self.call('laser',old,enabled=TOPICS)
        from visualization_msgs.msg import MarkerArray
        markers=deserialize_message(out['/inspect_cut_server/diagnostics/bins'],MarkerArray)
        self.assertTrue(all(not m.ns or m.ns.startswith('next_flange/') for m in markers.markers))

if __name__=='__main__':unittest.main()
