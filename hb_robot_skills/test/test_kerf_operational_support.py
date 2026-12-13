import sys
import unittest
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as O
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from kerf_operational_support import decide, process_coverage, laser_coverage, label, color, aligned_process_samples, ns, refine_partial_support
from kerf_surface_support import Config, rgb_trace

def point(x=0.,y=0.,z=0.): return O(x=x,y=y,z=z)
def stamp(t): return O(sec=int(t),nanosec=int((t-int(t))*1e9))
def fixtures():
    ob=O(cut_id='c',feature_name='web',source_plan_id='plan',source_execution_version=5,
        geometry_version=2,pose_version=3,inspection_id=17,local_context=O(context_id='local'),
        header=O(frame_id='world',stamp=stamp(100)))
    h=O(cut_id='c',feature_id='web',plan_id='plan',execution_version=5,geometry_version=2,pose_version=3,
        header=O(frame_id='world',stamp=stamp(1)),feature_geometry_valid=True,
        attempt_finished=True,motion_finished=True,truncated=False,arm_cut_requested=True,
        cut_pose=O(position=point(),orientation=O(x=0.,y=0.,z=0.,w=1.)),
        feature_start=point(),feature_end=point(.08),feature_inward=point(0.,0.,1.),
        attempted_intervals=[O(segment_id='web',s0=0.,s1=1.)],samples=[])
    for i,x in enumerate(np.linspace(0,.08,81)):
        t=2+i*.1
        h.samples.append(O(stamp=stamp(t),joint_stamp=stamp(t-.01),io_stamp=stamp(t-.01),
            position_valid=True,io_valid=True,tcp_position=point(x,0.,-.01),torch_axis=point(0.,0.,1.),
            output_on=True,transfer=True,cutting_state=True,analog_valid=True,analog_domain=1,analog_input_value=3.5))
    return ob,h

class OperationalTests(unittest.TestCase):
    def test_gap_weighted_support_is_not_voltage_veto_or_missing_sensor_normalization(self):
        gap=dict(g=1.,g_coverage=1.)
        for p,pc,score in [(0.,1.,.8),(.81,1.,.962),(.98,1.,.996),(0.,0.,.8)]:
            result=decide(dict(p=p,p_coverage=pc),gap,policy='gap_weighted')
            self.assertEqual(result['verdict'],1)
            self.assertAlmostEqual(result['score'],score)
        good_process=dict(p=1.,p_coverage=1.)
        self.assertEqual(decide(good_process,dict(g=0.,g_coverage=1.),policy='gap_weighted')['verdict'],2)
        missing=decide(good_process,dict(g=0.,g_coverage=0.),policy='gap_weighted')
        self.assertEqual(missing['verdict'],0)
        self.assertAlmostEqual(missing['score'],.2)
        self.assertAlmostEqual(missing['score_upper'],1.)

    def test_out_of_band_measured_cut_passes_with_laser_and_metadata_preserves_low_p(self):
        ob,h=fixtures()
        for sample in h.samples: sample.analog_input_value=6.8
        p,complete=process_coverage([h],ob,1)
        self.assertTrue(complete)
        base=[dict(s0=0.,s1=1.)]
        g=[dict(g=1.,g_coverage=1.,_good=[(0.,1.)],_known=[(0.,1.)])]
        out=refine_partial_support(base,p,g,policy='gap_weighted')
        self.assertEqual(out[0]['verdict'],1)
        self.assertAlmostEqual(out[0]['p'],0.)
        self.assertAlmostEqual(out[0]['score'],.8)
        self.assertEqual(out[0]['_process_good'],[])

    def test_gap_weighted_cell_holes_are_not_averaged_into_good_neighbors(self):
        ob,_=fixtures()
        base=[dict(s0=0.,s1=1.)]
        p=[dict(p=1.,p_coverage=1.,_good=[(0.,1.)],_known=[(0.,1.)])]
        profile=O(inspection_id=17,cut_id='c',feature_id='web',source_plan_id='plan',source_execution_version=5,
            geometry_version=2,pose_version=3,local_context_id='local',sweep_completed=True,registration_valid=True,
            bins=[O(interval=O(segment_id='web',s0=0.,s1=1.),sample_cells=3,
                cell_valid_readings=[3,0,3],cell_no_edge_readings=[0,3,0],cell_median_width_m=[.002,float('nan'),.002])])
        g,_=laser_coverage(profile,ob,1)
        out=refine_partial_support(base,p,g,policy='gap_weighted')
        self.assertEqual([b['verdict'] for b in out],[1,2,1])
        self.assertAlmostEqual(out[1]['s0'],1/3);self.assertAlmostEqual(out[1]['s1'],2/3)
        profile.bins[0].cell_no_edge_readings[1]=0
        g,_=laser_coverage(profile,ob,1)
        self.assertEqual([b['verdict'] for b in refine_partial_support(base,p,g,policy='gap_weighted')],[1,0,1])
        # Even a 10% gap hole that would pass a full-bin mean must remain red.
        g=[dict(g=.9,g_coverage=1.,_good=[(0.,.45),(.55,1.)],_known=[(0.,1.)])]
        out=refine_partial_support(base,p,g,policy='gap_weighted')
        self.assertEqual([b['verdict'] for b in out],[1,2,1])

    def test_weighted_prior_retains_only_measured_spans_without_inventing_process(self):
        base=[dict(s0=0.,s1=1.)]
        p=[dict(p=0.,p_coverage=0.)]
        g=[dict(g=1.,g_coverage=1.,_good=[(0.,1.)],_known=[(0.,1.)])]
        prior=refine_partial_support(base,p,g,policy='gap_weighted')
        out=refine_partial_support(base,p,[dict(g=0.,g_coverage=0.)],prior=prior,
                                   attempted=[(.2,.3)],policy='gap_weighted')
        self.assertEqual([b['verdict'] for b in out],[1,0,1])
        self.assertTrue(all(b['p_coverage']==0 and np.isnan(b['p']) for b in out))
        self.assertAlmostEqual(out[0]['score'],.8)
        self.assertAlmostEqual(out[1]['s0'],.2);self.assertAlmostEqual(out[1]['s1'],.3)

    def test_weight_and_threshold_are_configurable_and_invalid_policies_rejected(self):
        args=(dict(p=0.,p_coverage=1.),dict(g=1.,g_coverage=1.))
        self.assertEqual(decide(*args,policy='gap_weighted',gap_weight=.7)['verdict'],2)
        self.assertEqual(decide(*args,policy='minimum')['verdict'],2)
        for kwargs in (dict(policy='typo'),dict(gap_weight=float('nan')),dict(gap_weight=.4),dict(threshold=0.)):
            with self.assertRaises(ValueError): decide(*args,**kwargs)

    def test_partial_backcut_keeps_measured_portion_without_filling_the_bridge(self):
        ob,h=fixtures();h.motion_finished=False
        # 3 mm inboard -> 0.5 mm near the edge, then loss of transfer. At the
        # original 2 mm bins, neither bin reaches the unchanged 80% threshold.
        h.samples=h.samples[:6]
        for i,s in enumerate(h.samples): s.tcp_position.x=.003-i*.0005
        p,_=process_coverage([h],ob,40)
        base=[dict(s0=i/40,s1=(i+1)/40) for i in range(40)]
        g=[dict(g=1.,g_coverage=1.,_good=[(b['s0'],b['s1'])],_known=[(b['s0'],b['s1'])]) for b in base]
        out=refine_partial_support(base,p,g)
        good=[(b['s0']*.08,b['s1']*.08) for b in out if b['verdict']==1]
        self.assertAlmostEqual(sum(b-a for a,b in good),.0025)
        self.assertAlmostEqual(min(a for a,b in good),.0005)
        self.assertAlmostEqual(max(b for a,b in good),.003)
        self.assertNotEqual(out[0]['verdict'],1) # The unobserved edge is not invented.
        self.assertAlmostEqual(out[0]['s1']*.08,.0005)
        self.assertAlmostEqual(out[-1]['s1'],1.)
        for a,b in zip(out,out[1:]): self.assertAlmostEqual(a['s1'],b['s0'])

    def test_canned_entry_keeps_both_passes_but_does_not_invent_support_during_reentry(self):
        ob,h=fixtures();template=deepcopy(h.samples[0]);h.samples=[]
        positions=[(.003,True),(.002,True),(.001,True),(.001,False),(.002,False),(.004,False)]
        positions += [(float(x),True) for x in np.linspace(.004,.080,77)]
        for i,(x,on) in enumerate(positions):
            sample=deepcopy(template);t=2+i*.1
            sample.stamp=stamp(t);sample.joint_stamp=sample.io_stamp=stamp(t-.01)
            sample.tcp_position.x=x
            sample.output_on=sample.transfer=sample.cutting_state=on
            h.samples.append(sample)
        p,complete=process_coverage([h],ob,40)
        self.assertTrue(complete)
        self.assertAlmostEqual(sum(b['p'] for b in p)/40*.08,.078)
        # A millimetre between first pierce and re-entry has only OFF evidence;
        # successful forward cutting does not certify that bridge or the edge.
        good=[span for b in p for span in b['_good']]
        self.assertFalse(any(a<.004/.08 and b>.003/.08 for a,b in good))
        self.assertFalse(any(a<.001/.08 for a,b in good))

    def test_partial_process_without_local_gap_support_never_turns_green(self):
        base=[dict(s0=0.,s1=1.)]
        p=[dict(p=.78,p_coverage=1.,_good=[(0.,.78)],_known=[(0.,1.)])]
        g=[dict(g=.2,g_coverage=1.,_good=[(.8,1.)],_known=[(0.,1.)])]
        self.assertFalse(any(b['verdict']==1 for b in refine_partial_support(base,p,g)))
        g[0]=dict(g=1.,g_coverage=1.,_good=[(0.,1.)],_known=[(0.,1.)])
        out=refine_partial_support(base,p,g)
        self.assertEqual([b['verdict'] for b in out],[1,2])
        self.assertAlmostEqual(out[0]['s1'],.78)

    def test_refined_prior_support_survives_only_outside_attempted_interval(self):
        base=[dict(s0=0.,s1=1.)]
        p=[dict(p=0.,p_coverage=0.)];g=[dict(g=0.,g_coverage=0.)]
        prior=[dict(s0=.1,s1=.4,verdict=1)]
        out=refine_partial_support(base,p,g,prior=prior,attempted=[(.2,.3)])
        self.assertAlmostEqual(sum(b['s1']-b['s0'] for b in out if b['verdict']==1),.2)
        self.assertTrue(all(b['verdict']!=1 for b in out if b['s0']>=.2 and b['s1']<=.3))

    def test_good_spatial_coverage_not_dwell(self):
        ob,h=fixtures();bins,complete=process_coverage([h],ob,40)
        self.assertTrue(complete);self.assertTrue(all(abs(b['p']-1)<1e-8 for b in bins))
        for x in h.samples:x.tcp_position.x=.04
        bins,_=process_coverage([h],ob,40);self.assertEqual(sum(b['p'] for b in bins),0)

    def test_no_dispatch_is_negative_only_for_complete_attempt(self):
        ob,h=fixtures();h.arm_cut_requested=False;h.samples=[]
        bins,_=process_coverage([h],ob,40);self.assertTrue(all(b['p']==0 and abs(b['p_coverage']-1)<1e-8 for b in bins))
        h.truncated=True
        bins,_=process_coverage([h],ob,40);self.assertTrue(all(b['p_coverage']==0 for b in bins))

    def test_missing_telemetry_is_not_bad_voltage(self):
        ob,h=fixtures()
        for x in h.samples:x.analog_valid=False
        bins,_=process_coverage([h],ob,40);self.assertTrue(all(b['p_coverage']==0 for b in bins))
        for x in h.samples:x.analog_valid=True;x.analog_input_value=6.01
        bins,_=process_coverage([h],ob,40);self.assertTrue(all(b['p']<1e-8 and b['p_coverage']>.99 for b in bins))

    def test_two_to_six_volts_inclusive_and_outside_band_is_negative(self):
        ob,h=fixtures()
        for voltage,expected in [(2.,1),(4.,1),(6.,1),(1.99,0),(6.01,0)]:
            for x in h.samples:x.analog_input_value=voltage
            bins,_=process_coverage([h],ob,40)
            self.assertTrue(all(abs(b['p']-expected)<1e-8 for b in bins),str(voltage))
            self.assertTrue(all(b['p_coverage']>.99 for b in bins))

    def test_decisions_are_per_bin_even_when_neighboring_bins_are_good(self):
        ob,h=fixtures()
        for x in h.samples:
            x.analog_input_value=7. if .03<=x.tcp_position.x<=.05 else 4.
        bins,_=process_coverage([h],ob,40)
        verdicts=[decide(b,dict(g=1,g_coverage=1))['verdict'] for b in bins]
        self.assertEqual(verdicts[5],1)
        self.assertEqual(verdicts[20],2)
        self.assertEqual(verdicts[35],1)

    def test_recuts_preserve_s_and_prior_positive_process(self):
        ob,h=fixtures();old=deepcopy(h);old.plan_id='original';old.execution_version=4
        h.arm_cut_requested=False;h.attempted_intervals=[O(segment_id='web',s0=.2,s1=.4)]
        bins,_=process_coverage([h],ob,10)
        self.assertAlmostEqual(sum(b['p_coverage'] for b in bins),2)
        bins,_=process_coverage([old,h],ob,10);self.assertTrue(all(b['p']>.99 for b in bins))

    def test_timestamp_gap_does_not_interpolate_good_voltage(self):
        ob,h=fixtures();h.samples=h.samples[:30]+h.samples[50:]
        bins,_=process_coverage([h],ob,40)
        self.assertEqual(bins[20]['p_coverage'],0)

    def test_pose_and_io_are_joined_at_source_time_with_200ms_delivery_skew(self):
        ob,h=fixtures()
        # Measured pose is 200 ms behind the independently fresh IO snapshot.
        # Keep actual joint_stamp/FK, shift only collection and IO timestamps.
        for s in h.samples:
            t=ns(s.joint_stamp)/1e9
            s.stamp=stamp(t+.21);s.io_stamp=stamp(t+.20)
        bins,_=process_coverage([h],ob,40)
        self.assertTrue(all(b['p']>.99 for b in bins[2:-1]))
        self.assertEqual(bins[0]['p_coverage'],0) # No IO extrapolation before first reading.

    def test_alignment_interpolates_voltage_not_joint_configuration(self):
        ob,h=fixtures();h.samples=h.samples[:3]
        for i,s in enumerate(h.samples):
            s.io_stamp=stamp(2+i*.1);s.joint_stamp=stamp(2.05+i*.1)
            s.stamp=stamp(2.06+i*.1);s.analog_input_value=2.+2*i
        joined=list(aligned_process_samples(h,ns(ob.header.stamp)))
        self.assertEqual([round(x[2].analog_input_value,5) for x in joined if x[2]],[3.,5.])
        self.assertIs(joined[0][1],h.samples[0]);self.assertIsNone(joined[-1][2])

    def test_alignment_never_crosses_transfer_transition_or_invalid_pose(self):
        ob,h=fixtures();h.samples=h.samples[:3]
        h.samples[1].transfer=False
        h.samples[0].joint_stamp=stamp(2.04)
        h.samples[0].stamp=stamp(2.05)
        joined=list(aligned_process_samples(h,ns(ob.header.stamp)))
        self.assertIsNone(joined[0][2])
        ob,h=fixtures();h.samples[40].position_valid=False
        bins,_=process_coverage([h],ob,40)
        self.assertLess(bins[19]['p_coverage'],.6)
        self.assertLess(bins[20]['p_coverage'],.6)

    def test_duplicate_pose_timestamps_and_future_samples_do_not_inflate_coverage(self):
        ob,h=fixtures();baseline,_=process_coverage([h],ob,40)
        h.samples+=deepcopy(h.samples)
        future=deepcopy(h.samples[0]);future.stamp=stamp(101);future.analog_input_value=7.
        h.samples.append(future)
        bins,_=process_coverage([h],ob,40)
        self.assertEqual(bins,baseline)

    def test_io_bracket_over_250ms_and_stale_individual_streams_are_rejected(self):
        ob,h=fixtures();h.samples=h.samples[:3]
        h.samples[0].io_stamp=stamp(2.);h.samples[0].joint_stamp=stamp(2.05);h.samples[0].stamp=stamp(2.06)
        h.samples[1].io_stamp=stamp(2.30);h.samples[1].joint_stamp=stamp(2.31);h.samples[1].stamp=stamp(2.32)
        h.samples=h.samples[:2]
        self.assertTrue(all(x[2] is None for x in aligned_process_samples(h,ns(ob.header.stamp))))
        ob,h=fixtures()
        for s in h.samples:s.stamp=stamp(ns(s.stamp)/1e9+.3)
        bins,_=process_coverage([h],ob,40)
        self.assertEqual(sum(b['p_coverage'] for b in bins),0)

    def test_arc_or_voltage_dropout_between_pose_samples_is_not_hidden(self):
        for field,value in [('transfer',False),('analog_input_value',7.)]:
            ob,h=fixtures();h.samples=h.samples[:3]
            # Middle IO reading carries a repeated pose timestamp. It must
            # still participate in the interval between two unique FK poses.
            h.samples[1].joint_stamp=deepcopy(h.samples[0].joint_stamp)
            h.samples[1].tcp_position=deepcopy(h.samples[0].tcp_position)
            setattr(h.samples[1],field,value)
            bins,_=process_coverage([h],ob,40)
            self.assertEqual(sum(b['p'] for b in bins),0,field)

    def test_axis_intersection_instead_of_tcp_projection(self):
        ob,h=fixtures()
        for x in h.samples:x.tcp_position.x-=.01;x.torch_axis=point(1/np.sqrt(2),0,1/np.sqrt(2))
        bins,_=process_coverage([h],ob,40);self.assertTrue(all(b['p']>.99 for b in bins))

    def test_wrong_geometry_excluded(self):
        ob,h=fixtures();h.pose_version=999
        bins,_=process_coverage([h],ob,40);self.assertEqual(sum(b['p_coverage'] for b in bins),0)

    def test_rules_colors_and_missing_are_explicit(self):
        green=decide(dict(p=1,p_coverage=1),dict(g=1,g_coverage=1))
        red=decide(dict(p=0,p_coverage=1),dict(g=1,g_coverage=1))
        grey=decide(dict(p=0,p_coverage=0),dict(g=1,g_coverage=1))
        self.assertEqual([green['verdict'],red['verdict'],grey['verdict']],[1,2,0])
        self.assertIn('P=?',label(grey));self.assertGreater(color(1)[1],color(1)[0])
        self.assertGreater(color(2)[0],color(2)[1]);self.assertEqual(len(set(color(0))),1)
        self.assertEqual(decide(dict(p=1,p_coverage=1),dict(g=2/3,g_coverage=2/3))['verdict'],0)
        self.assertEqual(decide(dict(p=1,p_coverage=1),dict(g=2/3,g_coverage=1))['verdict'],2)

    def test_serialized_fraction_roundoff_stays_inside_unit_interval(self):
        b=decide(dict(p=1+1e-15,p_coverage=1+1e-15),dict(g=1+1e-15,g_coverage=1+1e-15))
        self.assertTrue(all(0<=b[k]<=1 for k in ('p','g','score','p_coverage','g_coverage')))

    def test_laser_no_edge_and_no_signal_differ(self):
        ob,_=fixtures()
        p=O(inspection_id=17,cut_id='c',feature_id='web',source_plan_id='plan',source_execution_version=5,
            geometry_version=2,pose_version=3,local_context_id='local',sweep_completed=True,registration_valid=True,
            bins=[O(interval=O(segment_id='web',s0=0.,s1=1.),sample_cells=3,
                cell_valid_readings=[3,3,0],cell_no_edge_readings=[0,0,3],cell_median_width_m=[.03,.05,float('nan')])])
        bins,valid=laser_coverage(p,ob,1);self.assertTrue(valid);self.assertAlmostEqual(bins[0]['g'],2/3)
        self.assertEqual(bins[0]['g_coverage'],1)
        p.bins[0].cell_no_edge_readings[2]=0
        self.assertAlmostEqual(laser_coverage(p,ob,1)[0][0]['g_coverage'],2/3)
        p.inspection_id=16;self.assertFalse(laser_coverage(p,ob,1)[1])

    def test_twelve_mm_shift_and_partial_endpoint_not_stretched(self):
        cfg=Config(search_half_width_mm=20.)
        ss=np.linspace(0,1,161);zz=np.arange(-30,30.1,.5)
        strip=np.ones((len(zz),len(ss),3))*.8
        for j,s in enumerate(ss):
            if .1<s<.9:strip[abs(zz-(12+2*s))<.9,j]=.1
        trace=rgb_trace(strip,ss,zz,40,cfg)
        self.assertGreater(np.median(trace['axial_mm'][5:35]),11.)
        self.assertFalse(trace['observed'][0]);self.assertFalse(trace['observed'][-1])
        self.assertTrue(trace['observed'][20])


class ProcessAccountingTests(unittest.TestCase):
    def test_off_recovery_is_neither_good_nor_known_process(self):
        ob,h=fixtures()
        for s in h.samples:s.output_on=s.transfer=s.cutting_state=False
        bins,complete=process_coverage([h],ob,40)
        self.assertTrue(complete)
        self.assertTrue(all(b['p']==0 and b['p_coverage']==0 for b in bins))

    def test_stale_cut_then_off_return_keeps_hole_missing(self):
        ob,h=fixtures()
        for s in h.samples:
            if .03<=s.tcp_position.x<=.05:s.position_valid=False
        recovery=deepcopy(h.samples[::-1])
        for i,s in enumerate(recovery):
            t=20+i*.1;s.stamp=stamp(t);s.io_stamp=s.joint_stamp=stamp(t-.01)
            s.position_valid=True;s.output_on=s.transfer=s.cutting_state=False
            s.analog_input_value=.02
        h.samples+=recovery
        bins,_=process_coverage([h],ob,40)
        self.assertEqual(bins[20]['p_coverage'],0)
        self.assertEqual(bins[20]['p'],0)
        self.assertGreater(bins[5]['p'],.99)
        result=decide(bins[20],dict(g=1.,g_coverage=1.),policy='gap_weighted',gap_weight=.5)
        self.assertEqual(result['verdict'],0)
        self.assertTrue(np.isnan(result['p']))

    def test_recut_supersedes_old_negative_only_inside_attempted_interval(self):
        ob,h=fixtures();old=deepcopy(h);old.plan_id='old';old.execution_version=4
        old.arm_cut_requested=False;old.samples=[]
        h.attempted_intervals=[O(segment_id='web',s0=.2,s1=.8)]
        for s in h.samples:s.position_valid=False
        forward,_=process_coverage([old,h],ob,10)
        reverse,_=process_coverage([h,old],ob,10)
        self.assertEqual(forward,reverse)
        self.assertEqual(forward[4]['p_coverage'],0)
        self.assertAlmostEqual(forward[0]['p_coverage'],1)
        self.assertAlmostEqual(forward[9]['p_coverage'],1)

    def test_prior_positive_is_preserved_across_stale_recut(self):
        ob,h=fixtures();old=deepcopy(h);old.plan_id='old';old.execution_version=4
        for s in h.samples:s.position_valid=False
        bins,_=process_coverage([h,old],ob,40)
        self.assertTrue(all(b['p']>.99 and b['p_coverage']>.99 for b in bins))

    def test_output_on_transfer_failure_is_still_measured_negative(self):
        ob,h=fixtures()
        for s in h.samples:s.transfer=False
        bins,_=process_coverage([h],ob,40)
        self.assertTrue(all(b['p']==0 and b['p_coverage']>.99 for b in bins))

    def test_output_on_below_floor_remains_measured_negative(self):
        ob,h=fixtures()
        for s in h.samples:s.analog_input_value=.2
        bins,_=process_coverage([h],ob,40,voltage_policy='above_idle',noise_floor=.2,max_voltage=10.)
        self.assertTrue(all(b['p']==0 and b['p_coverage']>.99 for b in bins))

    def test_short_stale_pose_hole_is_not_skipped_during_interpolation(self):
        ob,h=fixtures();h.samples=h.samples[:3]
        for i,s in enumerate(h.samples):
            s.joint_stamp=stamp(2+i*.1);s.io_stamp=stamp(2.3+i*.1)
            s.stamp=stamp(2.31+i*.1);s.tcp_position.x=i*.001
        # Fresh source samples on either side, one stale middle position.
        h.samples[0].stamp=stamp(2.01);h.samples[0].io_stamp=stamp(2.)
        h.samples[2].stamp=stamp(2.21);h.samples[2].io_stamp=stamp(2.2)
        joined=list(aligned_process_samples(h,ns(ob.header.stamp)))
        self.assertEqual(len(joined),3)
        self.assertIsNone(joined[1][1]);self.assertIsNone(joined[1][2])
        bins,_=process_coverage([h],ob,40)
        self.assertEqual(sum(b['p_coverage'] for b in bins),0)

if __name__=='__main__': unittest.main()
