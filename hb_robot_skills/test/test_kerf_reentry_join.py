import unittest,math
from copy import deepcopy
from test_kerf_operational_support import fixtures,stamp,point
from kerf_retrospective_evidence import measured_reentry_join
from kerf_operational_support import (process_coverage,refine_partial_support,resolve_region_policy,
    with_reentry_join,reentry_join,validate_policy,exclude_extremity_unknowns,endpoint_excluded)

def history():
    ob,h=fixtures();ob.feature_name=h.feature_id='top_flange';h.attempted_intervals[0].segment_id='top_flange'
    source=deepcopy(h.samples[0]);h.samples=[];t=2.
    for positions,on in [([.008,.007,.006,.005,.004],True),([.004,.006,.008,.009],False),([.009,.010,.011,.012,.020,.028,.036,.044,.052,.060,.068,.076,.080],True)]:
        for x in positions:
            s=deepcopy(source);s.stamp=s.io_stamp=s.joint_stamp=stamp(t);t+=.1
            s.tcp_position=point(x,0.,-.01);s.output_on=s.transfer=s.cutting_state=on;s.analog_input_value=4.5 if on else 0.
            h.samples.append(s)
    return ob,h

class ReentryJoinTests(unittest.TestCase):
    def test_measured_recipe_and_parameterized_offsets(self):
        ob,h=history();join=measured_reentry_join([h],ob,.008,.001)
        self.assertAlmostEqual(join[0],.1);self.assertAlmostEqual(join[1],.1125)
        self.assertIsNone(measured_reentry_join([h],ob,.010,.001))
        self.assertIsNone(measured_reentry_join([h],ob,.008,0.))
        self.assertIsNone(measured_reentry_join([h],ob,.008,.001,retrospective=False))

    def test_no_nominal_only_web_partial_or_incomplete_exemption(self):
        for kind in ('web','partial','truncated','unfinished','no_samples','no_cut','wrong_plan','wrong_epoch'):
            ob,h=history()
            if kind=='web':ob.feature_name=h.feature_id='right_web';h.attempted_intervals[0].segment_id='right_web'
            if kind=='partial':h.attempted_intervals[0].s0=.05
            if kind=='truncated':h.truncated=True
            if kind=='unfinished':h.attempt_finished=False
            if kind=='no_samples':h.samples=[];h.motion_finished=False
            if kind=='no_cut':h.arm_cut_requested=False
            if kind=='wrong_plan':h.plan_id='old'
            if kind=='wrong_epoch':h.execution_version-=1
            with self.subTest(kind=kind):self.assertIsNone(measured_reentry_join([h],ob,.008,.001))

    def test_requires_backwards_leg_off_and_forward_good_process(self):
        for kind in ('back','off','forward','voltage'):
            ob,h=history()
            if kind=='back':
                for s in h.samples[:5]:s.tcp_position.x=.008
            if kind=='off':
                for s in h.samples[5:9]:s.output_on=True
            if kind=='forward':h.samples=h.samples[:10]
            if kind=='voltage':
                for s in h.samples[9:]:s.analog_input_value=0.
            with self.subTest(kind=kind):self.assertIsNone(measured_reentry_join([h],ob,.008,.001))

    def test_join_acceptance_preserves_raw_p_and_does_not_hide_other_holes(self):
        ob,h=history();p,_=process_coverage([h],ob,40,voltage_policy='above_idle',retrospective=True)
        baseline=resolve_region_policy('extremity_inboard',ob.feature_name,.08,.008)
        policy=with_reentry_join(baseline,measured_reentry_join([h],ob,.008,.001))
        b=[dict(s0=i/40,s1=(i+1)/40,trace_located=True) for i in range(40)]
        g=[dict(g=1.,g_coverage=1.,_good=[(i/40,(i+1)/40)],_known=[(i/40,(i+1)/40)]) for i in range(40)]
        old=refine_partial_support(b,p,g,policy=baseline,gap_weight=.5)
        new=refine_partial_support(b,p,g,policy=policy,gap_weight=.5)
        self.assertTrue(any(x['verdict']==0 and x['s0']>=.1 for x in old))
        join=[x for x in new if x.get('reentry_join')];self.assertTrue(join)
        self.assertTrue(all(x['verdict']==1 and x['g']==1 and x['p_coverage']==0 and math.isnan(x['p']) for x in join))
        self.assertTrue(all(x['verdict']==1 or endpoint_excluded(x) for x in exclude_extremity_unknowns(new,True,policy)))
        # Separate unknown and measured no-gap cells remain actionable.
        p[20]=dict(p=0.,p_coverage=0.,_good=[],_known=[])
        g[25]=dict(g=0.,g_coverage=1.,_good=[],_known=[(.625,.65)])
        out=refine_partial_support(b,p,g,policy=policy,gap_weight=.5)
        self.assertTrue(any(x['s0']==.5 and x['verdict']==0 for x in out))
        self.assertTrue(any(x['s0']==.625 and x['verdict']==2 for x in out))

    def test_gap_must_be_one_and_measured_bad_process_is_not_exempt(self):
        policy=with_reentry_join('extremity_fraction_v1:0.1',(.1,.1125));b=[dict(s0=.1,s1=.1125)]
        missing=dict(p=0.,p_coverage=0.,_good=[],_known=[])
        bad=dict(p=0.,p_coverage=1.,_good=[],_known=[(.1,.1125)])
        for g,known,verdict in [(0.,1.,2),(0.,0.,0),(1.,1.,1)]:
            gap=dict(g=g,g_coverage=known,_good=[(.1,.1125)] if g else [],_known=[(.1,.1125)] if known else [])
            out=refine_partial_support(b,[missing],[gap],policy=policy,gap_weight=.5)
            self.assertEqual(out[0]['verdict'],verdict)
        gap=dict(g=1.,g_coverage=1.,_good=[(.1,.1125)],_known=[(.1,.1125)])
        self.assertEqual(refine_partial_support(b,[bad],[gap],policy=policy,gap_weight=.5)[0]['verdict'],2)


    def test_later_faults_do_not_revoke_measured_local_join(self):
        # Same measured prefix; later failure status and extra torch episodes
        # cannot change it. No successful whole-cut completion is claimed.
        for kind in ('arc_loss','torch_off','process_fault','invalid_io','invalid_voltage',
                     'missing_position','later_active_episode','later_reverse'):
            ob,h=history();h.samples=h.samples[:11];h.motion_finished=False
            expected=measured_reentry_join([h],ob,.008,.001)
            self.assertIsNotNone(expected)
            t=3.2
            for j in range(4):
                s=deepcopy(h.samples[-1]);s.stamp=s.io_stamp=s.joint_stamp=stamp(t);t+=.1
                s.tcp_position.x=.020+j*.001
                if kind=='arc_loss':s.transfer=False
                if kind=='torch_off':s.output_on=False
                if kind=='process_fault':s.cutting_state=False
                if kind=='invalid_io':s.io_valid=False
                if kind=='invalid_voltage':s.analog_valid=False
                if kind=='missing_position':s.position_valid=False
                if kind=='later_active_episode':s.output_on=s.transfer=s.cutting_state=j>0
                if kind=='later_reverse':s.tcp_position.x=.007-j*.001
                h.samples.append(s)
            detail={}
            with self.subTest(kind=kind):
                self.assertEqual(measured_reentry_join([h],ob,.008,.001,provenance=detail),expected)
                self.assertFalse(detail['source_motion_finished'])

    def test_interruption_before_measured_forward_progress_is_not_a_join(self):
        for end in (5,9,10):
            ob,h=history();h.samples=h.samples[:end];h.motion_finished=False
            with self.subTest(samples=end):self.assertIsNone(measured_reentry_join([h],ob,.008,.001))

    def test_later_fault_preserves_process_support_without_filling_uncut_length(self):
        ob,h=history();h.samples=h.samples[:13]
        prior,complete=process_coverage([h],ob,40,voltage_policy='above_idle',retrospective=True)
        self.assertTrue(complete);h.motion_finished=False
        for j in range(3):
            s=deepcopy(h.samples[-1]);s.stamp=s.io_stamp=s.joint_stamp=stamp(4.+j*.1)
            s.tcp_position.x=.025+j*.001;s.transfer=False;h.samples.append(s)
        after,complete=process_coverage([h],ob,40,voltage_policy='above_idle',retrospective=True)
        self.assertTrue(complete)
        self.assertEqual([b['_good'] for b in after],[b['_good'] for b in prior])
        self.assertTrue(all(b['p_coverage']==0 for b in after[20:]))

    def test_interrupted_join_still_requires_fully_observed_positive_gap(self):
        ob,h=history();h.motion_finished=False
        join=measured_reentry_join([h],ob,.008,.001);self.assertIsNotNone(join)
        policy=with_reentry_join('gap_weighted',join)
        missing=dict(p=0.,p_coverage=0.,_good=[],_known=[])
        for g,gc,expected in ((1.,1.,1),(0.,1.,2),(0.,0.,0),(.9,1.,2)):
            a,z=join;gap=dict(g=g,g_coverage=gc,_good=[(a,a+(z-a)*g)] if g else [],
                              _known=[(a,a+(z-a)*gc)] if gc else [])
            out=refine_partial_support([dict(s0=a,s1=z)],[missing],[gap],policy=policy,gap_weight=.5)
            if expected==1:self.assertTrue(all(b['verdict']==1 for b in out))
            else:self.assertTrue(any(b['verdict']==expected for b in out))

    def test_strict_policy_bounds(self):
        for suffix in ('nan:.2','.1:inf','.2:.1','.1:.5','.1:.2:3','.1:.2;extra',' .1:.2'):
            with self.assertRaises(ValueError):validate_policy('gap_weighted;reentry_join_v1:'+suffix,.5)
        with self.assertRaises(ValueError):validate_policy('minimum;reentry_join_v1:.1:.2',.5)
        validate_policy('gap_weighted;reentry_join_v1:.1:.2',.5)


class ReentryPersistenceTests(unittest.TestCase):
    def attempts(self):
        ob,original=history();current=deepcopy(original)
        current.plan_id='partial';current.execution_version+=1
        current.header.stamp=stamp(8.)
        current.attempted_intervals[0].s0=.35;current.attempted_intervals[0].s1=.375
        current.samples=[]
        ob.source_plan_id=current.plan_id;ob.source_execution_version=current.execution_version
        return ob,original,current

    def test_unrelated_recut_retains_measured_join_with_provenance(self):
        ob,original,current=self.attempts();detail={}
        join=measured_reentry_join([current,original],ob,.008,.001,provenance=detail)
        self.assertAlmostEqual(join[0],.1);self.assertAlmostEqual(join[1],.1125)
        self.assertTrue(detail['retained'])
        self.assertEqual(detail['source_plan_id'],original.plan_id)
        self.assertEqual(detail['source_execution_version'],original.execution_version)
        self.assertEqual(detail['current_plan_id'],'partial')
        # Multiple subsequent inspections and unrelated recuts retain origin.
        third=deepcopy(current);third.execution_version+=1;third.plan_id='partial2';third.header.stamp=stamp(9.)
        third.attempted_intervals[0].s0=.6;third.attempted_intervals[0].s1=.7
        ob.source_plan_id=third.plan_id;ob.source_execution_version=third.execution_version
        for histories in ([third,original,current],[original,current,third]):
            self.assertEqual(measured_reentry_join(histories,ob,.008,.001,provenance=detail),join)
            self.assertEqual(detail['later_attempts'],2)


    def test_faulted_origin_survives_unrelated_faulted_recut_and_reinspection(self):
        ob,original,current=self.attempts();original.motion_finished=False;current.motion_finished=False
        detail={};join=measured_reentry_join([original,current],ob,.008,.001,provenance=detail)
        self.assertIsNotNone(join);self.assertTrue(detail['retained'])
        self.assertFalse(detail['source_motion_finished'])
        ob.header.stamp=stamp(110.)
        self.assertEqual(measured_reentry_join([original,current],ob,.008,.001),join)

    def test_overlapping_or_unlocated_dispatched_attempt_invalidates(self):
        for bounds in ((.105,.12),(0.,1.),None):
            ob,original,current=self.attempts();detail={}
            if bounds is None:current.attempted_intervals=[]
            else:current.attempted_intervals[0].s0,current.attempted_intervals[0].s1=bounds
            with self.subTest(bounds=bounds):
                self.assertIsNone(measured_reentry_join([original,current],ob,.008,.001,provenance=detail))
                self.assertIn(detail['reason'],('later_cut_overlaps_join','later_attempt_geometry_or_interval_unknown'))

    def test_mismatched_corrected_geometry_or_identity_cannot_reuse(self):
        for kind in ('cut','feature','frame','geometry','pose_version','cut_pose','feature_start','inward'):
            ob,original,current=self.attempts()
            if kind=='cut':original.cut_id='other'
            if kind=='feature':original.feature_id='other'
            if kind=='frame':original.header.frame_id='other'
            if kind=='geometry':original.geometry_version+=1
            if kind=='pose_version':original.pose_version+=1
            if kind=='cut_pose':current.cut_pose.position.x+=.001
            if kind=='feature_start':current.feature_start.x+=.001
            if kind=='inward':current.feature_inward.x+=.01
            with self.subTest(kind=kind):self.assertIsNone(measured_reentry_join([original,current],ob,.008,.001))

    def test_missing_incomplete_or_truncated_current_history_cannot_reuse(self):
        for kind in ('missing','unfinished','truncated'):
            ob,original,current=self.attempts()
            if kind=='unfinished':current.attempt_finished=False
            if kind=='truncated':current.truncated=True
            histories=[original] if kind=='missing' else [original,current]
            with self.subTest(kind=kind):self.assertIsNone(measured_reentry_join(histories,ob,.008,.001))

    def test_non_dispatched_attempt_does_not_erase_measured_join(self):
        ob,original,current=self.attempts();current.arm_cut_requested=False
        current.attempted_intervals[0].s0=0.;current.attempted_intervals[0].s1=1.
        self.assertIsNotNone(measured_reentry_join([original,current],ob,.008,.001))

    def test_latest_attempt_snapshot_wins_over_stale_history(self):
        ob,original,current=self.attempts();incomplete=deepcopy(current)
        incomplete.header.stamp=stamp(9.);incomplete.truncated=True
        self.assertIsNone(measured_reentry_join([incomplete,original,current],ob,.008,.001))

    def test_retained_join_does_not_preserve_cached_positive_gap(self):
        ob,original,current=self.attempts()
        join=measured_reentry_join([original,current],ob,.008,.001)
        policy=with_reentry_join('extremity_fraction_v1:0.1',join)
        b=[dict(s0=join[0],s1=join[1])]
        missing=dict(p=0.,p_coverage=0.,_good=[],_known=[])
        good=dict(g=1.,g_coverage=1.,_good=[join],_known=[join])
        prior=refine_partial_support(b,[missing],[good],policy=policy,gap_weight=.5)
        self.assertEqual(prior[0]['verdict'],1)
        no_gap=dict(g=0.,g_coverage=1.,_good=[],_known=[join])
        result=refine_partial_support(b,[missing],[no_gap],prior=prior,policy=policy,gap_weight=.5)
        self.assertEqual(result[0]['verdict'],2)

if __name__=='__main__':unittest.main()
