import json
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as O

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from kerf_operational_support import (laser_cell_support, laser_coverage,
    validate_laser_consensus, refine_partial_support, merged)


def profile_fixture():
    ob = O(inspection_id=1, cut_id='cut', feature_name='top_flange', source_plan_id='plan',
           source_execution_version=2, geometry_version=3, pose_version=4,
           local_context=O(context_id='local'))
    profile = O(inspection_id=1, cut_id='cut', feature_id='top_flange', source_plan_id='plan',
                source_execution_version=2, geometry_version=3, pose_version=4,
                local_context_id='local', sweep_completed=True, registration_valid=True, bins=[])
    return ob, profile


class LaserConsensusTests(unittest.TestCase):
    def test_recorded_isolated_positive_cannot_override_no_edge_majority(self):
        for positive, no_edge, width in ((1, 7, .00068), (1, 8, .00085), (3, 11, .00105)):
            gap, known, reason = laser_cell_support(positive, no_edge, width)
            self.assertFalse(gap)
            self.assertTrue(known)
            self.assertEqual(reason, 'insufficient_gap_agreement')

    def test_sustained_gap_survives_some_no_edge_readings(self):
        for positive, no_edge in ((3, 2), (10, 0), (9, 1), (6, 2)):
            self.assertEqual(laser_cell_support(positive, no_edge, .002)[:2], (True, True))
        self.assertEqual(laser_cell_support(3, 3, .002)[:2], (False, True))

    def test_sparse_or_invalid_data_is_unassessed_not_zero_width(self):
        for positive, no_edge, width in ((0, 0, math.nan), (1, 0, .002),
                                       (2, 0, .002), (2, 1, .002), (0, 2, math.nan),
                                       (3, 0, math.nan), (3, 0, 0.)):
            self.assertEqual(laser_cell_support(positive, no_edge, width)[:2], (False, False))
        self.assertEqual(laser_cell_support(0, 3, math.nan)[:2], (False, True))

    def test_parameters_validate_and_control_consensus(self):
        self.assertFalse(laser_cell_support(3, 2, .002, min_fraction=.8)[0])
        self.assertFalse(laser_cell_support(3, 0, .002, min_readings=4)[0])
        for value in (0, -1, 1.5, True):
            with self.assertRaises(ValueError): validate_laser_consensus(value, .6)
        for value in (.5, 0., 1.01, math.nan):
            with self.assertRaises(ValueError): validate_laser_consensus(3, value)

    def test_votes_remain_local_and_invalid_replies_do_not_vote_negative(self):
        ob, profile = profile_fixture()
        profile.bins = [O(interval=O(segment_id='top_flange', s0=0., s1=1.), sample_cells=3,
            cell_valid_readings=[3, 1, 3], cell_no_edge_readings=[0, 8, 0],
            cell_median_width_m=[.002, .00068, .002], rejected_readings=1000)]
        cells = []
        gaps, complete = laser_coverage(profile, ob, 1, diagnostics=cells)
        self.assertTrue(complete)
        result = refine_partial_support([dict(s0=0., s1=1.)], [dict(p=0., p_coverage=0.)],
                                        gaps, policy='gap_weighted')
        self.assertEqual([b['verdict'] for b in result], [1, 2, 1])
        self.assertEqual([c['positive'] for c in cells], [3, 1, 3])
        self.assertEqual(profile.bins[0].cell_valid_readings, [3, 1, 3])

    def test_recorded_first_sweep_removes_distant_low_agreement_support(self):
        data = json.loads((Path(__file__).parent / 'data/laser_consensus_20261212.json').read_text())
        ob, profile = profile_fixture()
        for b in data['bins']:
            profile.bins.append(O(interval=O(segment_id='top_flange', s0=b['s0'], s1=b['s1']),
                sample_cells=3, cell_valid_readings=b['valid'], cell_no_edge_readings=b['no_edge'],
                cell_median_width_m=[math.nan if x is None else x / 1000 for x in b['width_mm']]))
        cells = []
        gaps, complete = laser_coverage(profile, ob, 38, diagnostics=cells)
        self.assertTrue(complete)
        # First-sweep isolated 0.68/0.85 mm returns were previously green.
        for target in (.6447368421, .7236842105):
            cell = next(c for c in cells if c['s0'] <= target < c['s1'])
            self.assertFalse(cell['gap'])
            self.assertTrue(cell['assessed'])
        # The repeated returns around the actual pierce still qualify.
        pierce = next(c for c in cells if c['s0'] <= .118 < c['s1'])
        self.assertTrue(pierce['gap'])
        before = sum(c['positive'] > 0 for c in cells)
        after = sum(c['gap'] for c in cells)
        self.assertLess(after, before)
        self.assertTrue(all(g['g'] <= g['g_coverage'] + 1e-9 for g in gaps))

    def test_new_no_gap_supersedes_cached_green_outside_latest_attempt(self):
        base = [dict(s0=0., s1=1.)]
        p = [dict(p=0., p_coverage=0.)]
        old = [dict(s0=0., s1=1., verdict=1,
            _gap_good=[(0., 1.)], _gap_known=[(0., 1.)],
            _process_good=[(0., 1.)], _process_known=[(0., 1.)])]
        # Current sweep sees a 2 mm bridge on a 74 mm flange, away from the
        # latest attempted interval. Cached green must not fill that bridge.
        a, z = .8, .8 + .002/.074
        g = [dict(g=0., g_coverage=z-a, _good=[], _known=[(a, z)])]
        result = refine_partial_support(base, p, g, prior=old, attempted=[(.3, .5)],
                                        policy='gap_weighted')
        bridge = next(b for b in result if abs(b['s0']-a)<1e-9)
        self.assertEqual(bridge['verdict'], 2)
        self.assertEqual(bridge['g'], 0.)
        self.assertAlmostEqual(bridge['s1'], z)
        # Missing fresh evidence can retain prior support, but not within the
        # interval just attempted. This is not a wholesale history reset.
        self.assertEqual(result[0]['verdict'], 1)
        self.assertTrue(all(b['verdict']!=1 for b in result if .3<=b['s0']<.5))


if __name__ == '__main__':
    unittest.main()
