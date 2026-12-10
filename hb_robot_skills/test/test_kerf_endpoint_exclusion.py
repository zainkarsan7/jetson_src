import sys
import unittest
from copy import deepcopy
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from kerf_operational_support import exclude_unknown_endpoints, endpoint_excluded, label

def bins():
    return [dict(s0=i/40,s1=(i+1)/40,verdict=1,trace_located=True,
                 reason='process_and_gap_supported',p=1.,g=1.,score=1.) for i in range(40)]

def unknown(b):
    b.update(verdict=0,trace_located=False,reason='unavailable_process_or_gap_coverage',g=.67,score=.67)

class Endpoints(unittest.TestCase):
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
