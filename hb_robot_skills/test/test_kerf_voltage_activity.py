import math
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from test_kerf_operational_support import fixtures
from kerf_operational_support import process_coverage,decide
from kerf_surface_support import process_voltage_supported,process_support

class VoltageActivityTests(unittest.TestCase):
    def test_noise_floor_and_input_range(self):
        for value,expected in [(-.01,False),(0.,False),(.072,False),(.2,False),
                               (.201,True),(.75,True),(1.9946,True),(6.8,True),
                               (10.,True),(10.01,False),(math.nan,False)]:
            self.assertEqual(process_voltage_supported(value,policy='above_idle'),expected,str(value))

    def test_spatial_activity_covers_recorded_cutting_levels_but_not_idle(self):
        ob,h=fixtures()
        for value,expected in [(.072,0.),(.75,1.),(1.99,1.),(6.8,1.)]:
            for s in h.samples:s.analog_input_value=value
            bins,complete=process_coverage([h],ob,40,voltage_policy='above_idle')
            self.assertTrue(complete)
            self.assertTrue(all(abs(b['p']-expected)<1e-8 for b in bins))

    def test_activity_voltage_cannot_replace_transfer_or_enable(self):
        for flag in ('output_on','transfer','cutting_state'):
            ob,h=fixtures()
            for s in h.samples:s.analog_input_value=.75;setattr(s,flag,False)
            bins,_=process_coverage([h],ob,40,voltage_policy='above_idle')
            self.assertTrue(all(b['p']==0 for b in bins),flag)

    def test_invalid_voltage_and_telemetry_remain_unavailable(self):
        ob,h=fixtures()
        for s in h.samples:s.analog_valid=False
        bins,_=process_coverage([h],ob,40,voltage_policy='above_idle')
        self.assertTrue(all(b['p_coverage']==0 for b in bins))

    def test_brief_zero_reading_is_local_not_whole_cut_failure(self):
        ob,h=fixtures()
        for s in h.samples:s.analog_input_value=.75
        h.samples[40].analog_input_value=0.
        bins,_=process_coverage([h],ob,40,voltage_policy='above_idle')
        self.assertGreater(sum(b['p'] for b in bins)/40,.9)
        self.assertLess(bins[19]['p'],1.)
        self.assertAlmostEqual(bins[5]['p'],1.)
        self.assertAlmostEqual(bins[35]['p'],1.)

    def test_equal_weight_is_not_missing_sensor_normalization(self):
        for p,g,expected,score in [(1.,1.,1,1.),(.6,1.,1,.8),(.59,1.,2,.795),
                                    (1.,0.,2,.5),(0.,1.,2,.5)]:
            result=decide(dict(p=p,p_coverage=1.),dict(g=g,g_coverage=1.),policy='gap_weighted',gap_weight=.5)
            self.assertEqual(result['verdict'],expected)
            self.assertAlmostEqual(result['score'],score)
        unknown=decide(dict(p=1.,p_coverage=1.),dict(g=0.,g_coverage=0.),policy='gap_weighted',gap_weight=.5)
        self.assertEqual(unknown['verdict'],0)
        self.assertAlmostEqual(unknown['score'],.5)
        self.assertAlmostEqual(unknown['score_upper'],1.)

    def test_legacy_band_retained_for_replay(self):
        self.assertFalse(process_voltage_supported(.75,policy='band'))
        self.assertTrue(process_voltage_supported(4.,policy='band'))
        with self.assertRaises(ValueError):process_voltage_supported(1.,policy='typo')

if __name__=='__main__':unittest.main()
