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
        for kind in ('web','partial','truncated','unfinished','no_motion','no_cut','wrong_plan','wrong_epoch'):
            ob,h=history()
            if kind=='web':ob.feature_name=h.feature_id='right_web';h.attempted_intervals[0].segment_id='right_web'
            if kind=='partial':h.attempted_intervals[0].s0=.05
            if kind=='truncated':h.truncated=True
            if kind=='unfinished':h.attempt_finished=False
            if kind=='no_motion':h.motion_finished=False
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

    def test_strict_policy_bounds(self):
        for suffix in ('nan:.2','.1:inf','.2:.1','.1:.5','.1:.2:3','.1:.2;extra',' .1:.2'):
            with self.assertRaises(ValueError):validate_policy('gap_weighted;reentry_join_v1:'+suffix,.5)
        with self.assertRaises(ValueError):validate_policy('minimum;reentry_join_v1:.1:.2',.5)
        validate_policy('gap_weighted;reentry_join_v1:.1:.2',.5)

if __name__=='__main__':unittest.main()
