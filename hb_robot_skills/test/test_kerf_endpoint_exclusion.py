import sys
import json
import math
import unittest
from copy import deepcopy
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from kerf_operational_support import (exclude_unknown_endpoints, endpoint_excluded, label,
                                     ENDPOINT_PROCESS_UNASSESSED)

def bins():
    return [dict(s0=i/40,s1=(i+1)/40,verdict=1,trace_located=True,
                 reason='process_and_gap_supported',p=1.,g=1.,score=1.) for i in range(40)]

def unknown(b):
    b.update(verdict=0,trace_located=False,reason='unavailable_process_or_gap_coverage',g=.67,score=.67)

class Endpoints(unittest.TestCase):
    def test_recorded_complete_gap_missing_process_tail_is_unassessed_not_recut(self):
        record=json.loads((Path(__file__).parent/'data/kerf_endpoint_20261210.json').read_text())
        original=record['bins']
        for b in original:
            for key in ('p','g','score'):
                if b[key] is None: b[key]=float('nan')
        legacy=exclude_unknown_endpoints(original,record['length_m'],process_gap_max_m=0)
        self.assertEqual(sum(b['verdict']==0 and not endpoint_excluded(b) for b in legacy),3)
        result=exclude_unknown_endpoints(original,record['length_m'])
        excluded=[b for b in result if endpoint_excluded(b)]
        self.assertEqual(len(excluded),3)
        self.assertTrue(excluded[0]['trace_located'])
        self.assertAlmostEqual(sum(b['s1']-b['s0'] for b in excluded)*record['length_m'],.004475289786)
        self.assertTrue(all(b['reason']==ENDPOINT_PROCESS_UNASSESSED for b in excluded))
        self.assertTrue(all(math.isnan(b['p']) and b['p_coverage']==0 and b['g']==1 for b in excluded))
        self.assertFalse(any(b['verdict']!=1 and not endpoint_excluded(b) for b in result))
        self.assertEqual(sum(b['verdict']==1 for b in result),36)
        self.assertFalse(any(endpoint_excluded(b) for b in original))

    def test_gap_confirmed_exception_is_bounded_terminal_and_complete(self):
        original=bins()
        for i in (0,1,20,37,38,39):
            original[i].update(verdict=0,p=float('nan'),p_coverage=0.,g=1.,g_coverage=1.,score=float('nan'))
        result=exclude_unknown_endpoints(original,.08)
        self.assertEqual([i for i,b in enumerate(result) if endpoint_excluded(b)],[0,1,37,38,39])
        for options in (dict(ready=False),dict(process_gap_max_m=0)):
            self.assertFalse(any(endpoint_excluded(b) for b in exclude_unknown_endpoints(original,.08,**options)))
        result=exclude_unknown_endpoints(original,.1)
        self.assertEqual([i for i,b in enumerate(result) if endpoint_excluded(b)],[0,1])
        for b in original:
            b.update(verdict=0,p=float('nan'),p_coverage=0.,g=1.,g_coverage=1.,score=float('nan'))
        self.assertFalse(any(endpoint_excluded(b) for b in exclude_unknown_endpoints(original,.004)))

    def test_process_gap_exception_never_hides_negative_or_partial_evidence(self):
        for change in (dict(p=0.,p_coverage=1.,verdict=2),dict(p=0.,p_coverage=.1),
                       dict(g=0.,verdict=2),dict(g=.67,g_coverage=.67),dict(g=.9),
                       dict(g=float('nan')),dict(p=float('inf')),dict(p_coverage=float('nan'))):
            original=bins()
            original[-1].update(verdict=0,p=float('nan'),p_coverage=0.,g=1.,g_coverage=1.,score=float('nan'))
            original[-1].update(change)
            result=exclude_unknown_endpoints(original,.08)
            self.assertFalse(endpoint_excluded(result[-1]),str(change))

    def test_two_unlocated_endpoint_bins_excluded_but_not_painted_green(self):
        original=bins()
        for i in (0,1,38,39): unknown(original[i])
        result=exclude_unknown_endpoints(original,.08)
        self.assertEqual([i for i,b in enumerate(result) if endpoint_excluded(b)],[0,1,38,39])
        self.assertEqual(result[0]['verdict'],0);self.assertEqual(result[0]['g'],.67)
        self.assertIn('UNASSESSED',label(result[0]))
        self.assertFalse(endpoint_excluded(original[0]))

    def test_interior_unknown_negative_and_located_unknown_are_kept(self):
        original=bins()
        for i in (0,20,39): unknown(original[i])
        original[0]['trace_located']=True;original[39]['verdict']=2
        self.assertFalse(any(endpoint_excluded(b) for b in exclude_unknown_endpoints(original,.08)))

    def test_no_cut_incomplete_or_long_unknown_end_never_disappears(self):
        original=bins()
        for b in original: unknown(b)
        self.assertFalse(any(endpoint_excluded(b) for b in exclude_unknown_endpoints(original,.08)))
        original=bins()
        for i in (0,1,2): unknown(original[i])
        self.assertFalse(any(endpoint_excluded(b) for b in exclude_unknown_endpoints(original,.08)))
        original=bins();unknown(original[0])
        for options in (dict(ready=False),dict(max_m=0)):
            self.assertFalse(any(endpoint_excluded(b) for b in exclude_unknown_endpoints(original,.08,**options)))

if __name__=='__main__': unittest.main()
