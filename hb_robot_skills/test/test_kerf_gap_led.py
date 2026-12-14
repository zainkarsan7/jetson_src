"""Operational gap acceptance, missing-evidence disposition and welded cells."""
import sys,math,unittest,copy
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from kerf_operational_support import (refine_partial_support,resolve_region_policy,
    exclude_extremity_unknowns,endpoint_excluded,merged,validate_policy)

def spans(good=(),known=()):return {'_good':list(good),'_known':list(known)}
def policy(feature='bottom_flange'):return resolve_region_policy('gap_led_inboard',feature,.074,.008)
def evaluate(p,g,feature='bottom_flange',prior=(),attempted=()):
    pp=policy(feature)
    bins=refine_partial_support([dict(s0=0.,s1=1.,trace_located=False)],[p],[g],policy=pp,gap_weight=.5,prior=prior,attempted=attempted)
    return exclude_extremity_unknowns(bins,True,pp)

class GapLedTests(unittest.TestCase):
    def test_qualified_gap_accepts_missing_and_bad_process_without_inventing_P(self):
        for p in (spans(),spans(known=[(0,1)]),spans([(0,1)],[(0,1)])):
            out=evaluate(p,spans([(0,1)],[(0,1)]))
            self.assertTrue(all(b['verdict']==1 and b['g']==1 for b in out))
            if not p['_known']:self.assertTrue(all(math.isnan(b['p']) and b['p_coverage']==0 for b in out))
            if not p['_good']:self.assertAlmostEqual(out[1]['score'],.5)

    def test_measured_no_gap_is_residual_even_with_good_P_and_at_edges(self):
        out=evaluate(spans([(0,1)],[(0,1)]),spans(known=[(0,1)]))
        self.assertTrue(all(b['verdict']==2 and not endpoint_excluded(b) for b in out))

    def test_unassessed_8mm_ends_remain_grey_without_missing_process_veto(self):
        f=8/74;out=evaluate(spans(),spans([(f,1-f)],[(f,1-f)]))
        self.assertEqual([b['verdict'] for b in out],[0,1,0])
        self.assertEqual([endpoint_excluded(b) for b in out],[True,False,True])
        self.assertTrue(math.isnan(out[0]['g']))
        self.assertEqual(out[0]['score'],0)
        self.assertAlmostEqual(out[0]['s1'],f)

    def test_wholly_unobserved_feature_and_web_do_not_get_end_exemption(self):
        out=evaluate(spans(),spans())
        self.assertTrue(all(b['verdict']==0 and not endpoint_excluded(b) for b in out))
        out=evaluate(spans(),spans([(.2,.8)],[ (.2,.8)]),'left_web')
        self.assertFalse(any(endpoint_excluded(b) for b in out))

    def test_interior_weld_and_missing_cell_are_kept_separate(self):
        out=evaluate(spans([(0,1)],[(0,1)]),spans([(0,.6),(.62,.7),(.72,1)],[(0,.7),(.72,1)]))
        self.assertEqual(merged((b['s0'],b['s1']) for b in out if b['verdict']==2),[(.6,.62)])
        self.assertEqual(merged((b['s0'],b['s1']) for b in out if b['verdict']==0),[(.7,.72)])

    def test_new_no_gap_overrides_previously_accepted_kerf(self):
        prior=evaluate(spans(),spans([(0,1)],[(0,1)]))
        out=evaluate(spans(),spans([(0,.6),(.62,1)],[(0,1)]),prior=prior)
        self.assertEqual(merged((b['s0'],b['s1']) for b in out if b['verdict']==2),[(.6,.62)])

    def test_legacy_policy_remains_available(self):
        old=resolve_region_policy('extremity_inboard','bottom_flange',.074,.008)
        out=refine_partial_support([dict(s0=0.,s1=1.)],[spans()],[spans([(0,1)],[(0,1)])],policy=old,gap_weight=.5)
        self.assertEqual([b['verdict'] for b in out],[1,0,1])
        for text in ('gap_led_fraction_v1:nan','gap_led_fraction_v1:.5'):
            with self.assertRaises(ValueError):validate_policy(text,.5)

class GapLedInProcessTests(unittest.TestCase):
    def test_default_engine_accepts_pierce_gap_without_forward_motion_or_process_history(self):
        from test_kerf_inprocess import fixture,stamp
        from kerf_inprocess import InProcessKerf
        from rclpy.serialization import serialize_message,deserialize_message
        from hb_robot_interfaces.msg import KerfIdentification
        import rclpy
        core=InProcessKerf(str(Path(__file__).resolve().parents[1]/'config/kerf_identification.yaml'))
        self.assertEqual(core.engine.support_policy,'gap_led_inboard')
        self.assertFalse(any('[KERF ENDPOINT POLICY]' in text or '[KERF FLANGE EDGE POLICY]' in text for _,text in core.logs))
        ob,h,laser=fixture();ob.feature_name=h.feature_id=laser.feature_id='bottom_flange'
        for m in (ob,h):
            for x in m.attempted_intervals:x.segment_id='bottom_flange'
        for b in laser.bins:
            b.interval.segment_id='bottom_flange'
            if b.interval.s1<=.1:
                b.cell_valid_readings=[0]*3;b.cell_no_edge_readings=[0]*3;b.cell_median_width_m=[float('nan')]*3
            elif b.interval.s0>=.25:
                b.cell_valid_readings=[0]*3;b.cell_no_edge_readings=[5]*3;b.cell_median_width_m=[float('nan')]*3
        for i in range(3):
            ob.header.stamp=stamp(20+i)
            core.call('observation',serialize_message(ob),[],[])
        results,_,logs=core.call('laser',serialize_message(laser),[],[])
        result=deserialize_message(results[-1],KerfIdentification)
        self.assertFalse(result.process_complete)
        self.assertTrue(all(math.isnan(b.process_support) for b in result.bins))
        self.assertEqual(merged((b.s0,b.s1) for b in result.bins if b.verdict==1),[(.1,.25)])
        self.assertEqual(merged((b.s0,b.s1) for b in result.bins if b.verdict==2),[(.25,1.)])
        ends=[b for b in result.bins if b.s1<=.1+1e-9]
        self.assertTrue(ends)
        self.assertTrue(all(b.reason=='extremity_unknown_unassessed' and b.verdict==0 for b in ends))
        self.assertTrue(any('decision=qualified_gap_S_diagnostic' in text for _,text in logs))
        self.assertFalse(rclpy.ok())
