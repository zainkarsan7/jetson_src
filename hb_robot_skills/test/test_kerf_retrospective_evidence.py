import unittest
from copy import deepcopy
from types import SimpleNamespace as O
from test_kerf_operational_support import fixtures, stamp, point
from kerf_operational_support import process_coverage, laser_coverage, ns
from kerf_retrospective_evidence import retrospective_samples


def profile(ob, positives=(2,2,2), negatives=(1,1,1), inspection=None, execution=None):
    return O(inspection_id=ob.inspection_id if inspection is None else inspection,
        cut_id=ob.cut_id, feature_id=ob.feature_name, source_plan_id=ob.source_plan_id,
        source_execution_version=ob.source_execution_version if execution is None else execution,
        geometry_version=ob.geometry_version, pose_version=ob.pose_version,
        local_context_id=ob.local_context.context_id, sweep_completed=True, registration_valid=True,
        bins=[O(interval=O(segment_id=ob.feature_name,s0=0.,s1=1.),sample_cells=3,
                cell_valid_readings=list(positives),cell_no_edge_readings=list(negatives),
                cell_median_width_m=[.002 if p else float('nan') for p in positives])])


class RetrospectiveTests(unittest.TestCase):
    def coverage(self,h,ob,**kwargs):
        return process_coverage([h],ob,40,voltage_policy='above_idle',retrospective=True,**kwargs)[0]

    def test_delayed_fk_recovers_same_measured_coverage(self):
        ob,h=fixtures()
        for sample in h.samples:
            sample.stamp=stamp(ns(sample.stamp)/1e9+.4)
            sample.io_stamp=stamp(ns(sample.io_stamp)/1e9+.4)
        base=self.coverage(h,ob)
        for sample in h.samples:sample.position_valid=False
        recovered=self.coverage(h,ob)
        self.assertEqual([b['p'] for b in base],[b['p'] for b in recovered])
        self.assertGreater(sum(b['p'] for b in recovered),37.)
        self.assertEqual(sum(b['p'] for b in process_coverage([h],ob,40)[0]),0.)

    def test_io_voltage_is_mapped_between_measured_poses_at_io_time(self):
        ob,h=fixtures();h.samples=h.samples[:3]
        for i,s in enumerate(h.samples):
            s.stamp=s.io_stamp=stamp(2+i*.1)
            s.joint_stamp=stamp(1.95+i*.1);s.tcp_position.x=i*.002
        values=[x for x in retrospective_samples(h,ns(ob.header.stamp)) if x[2] is not None]
        self.assertEqual(len(values),2)
        self.assertAlmostEqual(values[0][1].tcp_position.x,.001)
        self.assertAlmostEqual(values[1][1].tcp_position.x,.003)

    def test_one_voltage_dropout_filtered_but_sustained_idle_is_negative(self):
        ob,h=fixtures();h.samples[20].analog_input_value=0.
        self.assertGreater(sum(b['p'] for b in self.coverage(h,ob)),39.9)
        for s in h.samples[20:31]:s.analog_input_value=0.
        bins=self.coverage(h,ob)
        self.assertLess(sum(b['p'] for b in bins),36.)
        self.assertGreater(sum(b['p_coverage'] for b in bins),39.9)
        self.assertEqual(h.samples[20].analog_input_value,0.) # raw evidence unchanged

    def test_isolated_positive_does_not_manufacture_process(self):
        ob,h=fixtures()
        for s in h.samples:s.analog_input_value=0.
        h.samples[20].analog_input_value=1.
        self.assertEqual(sum(b['p'] for b in self.coverage(h,ob)),0.)

    def test_transfer_loss_and_off_recovery_are_not_filtered(self):
        ob,h=fixtures();h.samples[20].transfer=False
        self.assertLess(sum(b['p'] for b in self.coverage(h,ob)),39.9)
        for s in h.samples:s.output_on=s.transfer=s.cutting_state=False
        bins=self.coverage(h,ob)
        self.assertEqual(sum(b['p_coverage'] for b in bins),0.)

    def test_bad_pose_and_large_source_gap_remain_missing(self):
        ob,h=fixtures()
        for s in h.samples[10:30]:s.position_valid=False # fresh but rejected, not a late flag
        self.assertLess(sum(b['p_coverage'] for b in self.coverage(h,ob)),32.)
        ob,h=fixtures();h.samples=h.samples[:10]+h.samples[30:]
        self.assertLess(sum(b['p_coverage'] for b in self.coverage(h,ob)),32.)

    def test_unbracketed_end_and_repeated_stamp_do_not_extrapolate(self):
        ob,h=fixtures();baseline=self.coverage(h,ob)
        h.samples.extend(deepcopy(h.samples))
        self.assertEqual([b['p'] for b in baseline],[b['p'] for b in self.coverage(h,ob)])
        for s in h.samples:s.joint_stamp=stamp(1.5)
        self.assertEqual(sum(b['p_coverage'] for b in self.coverage(h,ob)),0.)

    def test_diagnostics_report_age_recovery_without_changing_flags(self):
        ob,h=fixtures();s=h.samples[20];s.stamp=stamp(4.4);s.position_valid=False
        d={};list(retrospective_samples(h,ns(ob.header.stamp),diagnostics=d))
        self.assertGreater(d['late_pose_anchors_recovered'],0)
        self.assertFalse(s.position_valid)


class AccumulationTests(unittest.TestCase):
    def coverage(self,p,ob,profiles=(),histories=()):
        diagnostics=[]
        bins,complete=laser_coverage(p,ob,3,diagnostics=diagnostics,profiles=profiles,
            histories=histories,accumulate=True,min_assessed=5)
        return bins,complete,diagnostics

    def test_two_sparse_scans_accumulate_to_sufficient_counts(self):
        ob,h=fixtures();old=profile(ob,inspection=16);new=profile(ob,negatives=(0,0,0))
        bins,_,d=self.coverage(new,ob,[old,new])
        self.assertTrue(all(x['g']==1. for x in bins))
        self.assertTrue(all(x['positive']==4 and x['no_edge']==1 and x['scans']==2 for x in d))

    def test_republication_does_not_count_twice(self):
        ob,h=fixtures();p=profile(ob)
        bins,_,d=self.coverage(p,ob,[p,p,p])
        self.assertTrue(all(x['g_coverage']==0. for x in bins))
        self.assertTrue(all(x['positive']==2 and x['scans']==1 for x in d))

    def test_no_edge_votes_not_discarded(self):
        ob,h=fixtures();old=profile(ob,positives=(0,0,0),negatives=(8,8,8),inspection=16)
        new=profile(ob,positives=(3,3,3),negatives=(0,0,0))
        bins,_,_=self.coverage(new,ob,[old])
        self.assertTrue(all(x['g']==0. and x['g_coverage']>.99 for x in bins))

    def test_changed_material_resets_only_intersected_cells(self):
        ob,h=fixtures();old=profile(ob,inspection=16,execution=4)
        h.attempted_intervals=[O(segment_id=ob.feature_name,s0=1/3,s1=2/3)]
        new=profile(ob,negatives=(0,0,0))
        bins,_,d=self.coverage(new,ob,[old],[h])
        self.assertEqual([x['scans'] for x in d],[2,1,2])
        self.assertEqual([round(x['g']) for x in bins],[1,0,1])

    def test_unknown_execution_or_wrong_geometry_not_reused(self):
        ob,h=fixtures();old=profile(ob,inspection=16,execution=4);new=profile(ob,negatives=(0,0,0))
        self.assertTrue(all(x['g_coverage']==0 for x in self.coverage(new,ob,[old])[0]))
        old=profile(ob,inspection=16);old.pose_version+=1
        self.assertTrue(all(x['g_coverage']==0 for x in self.coverage(new,ob,[old])[0]))

    def test_invalid_current_registration_never_uses_cache(self):
        ob,h=fixtures();p=profile(ob,positives=(10,10,10),negatives=(0,0,0));p.registration_valid=False
        self.assertFalse(self.coverage(p,ob,[profile(ob,inspection=16)])[1])


if __name__=='__main__':unittest.main()
