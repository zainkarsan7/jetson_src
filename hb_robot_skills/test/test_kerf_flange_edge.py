import sys,json,math,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from kerf_operational_support import exclude_unlocated_flange_edges,endpoint_excluded,merged

def sample():
    b=[dict(s0=i/40,s1=(i+1)/40,verdict=1,trace_located=True,
        p=1.,g=1.,score=1.,reason='process_and_gap_supported') for i in range(40)]
    for i in (0,1,2,38,39):
        b[i].update(verdict=2,trace_located=False,p=0.,score=0.,reason='insufficient_process_support')
    return b

class FlangeEdge(unittest.TestCase):
    def test_recorded_flange_preserves_interior_recut_and_raw_evidence(self):
        record=json.loads((Path(__file__).parent/'data/kerf_flange_edge_20261210.json').read_text())
        raw=record['bins'];result=exclude_unlocated_flange_edges(raw,'top_flange',record['length_m'])
        residual=merged((b['s0'],b['s1']) for b in result if b['verdict']!=1 and not endpoint_excluded(b))
        self.assertEqual(len(residual),1)
        self.assertAlmostEqual(residual[0][0],.292395168)
        self.assertAlmostEqual(residual[0][1],.313017407)
        self.assertEqual(sum(endpoint_excluded(b) for b in result),5)
        for before,after in zip(raw,result):
            self.assertEqual({k:v for k,v in before.items() if k!='reason'},
                             {k:v for k,v in after.items() if k!='reason'})
        self.assertFalse(any(endpoint_excluded(b) for b in raw))

    def test_only_complete_flange_and_bounded_ends(self):
        for feature,opts in [('left_web',{}),('top_flange',{'ready':False}),('top_flange',{'max_m':0})]:
            self.assertFalse(any(endpoint_excluded(b) for b in exclude_unlocated_flange_edges(sample(),feature,.08,**opts)))
        result=exclude_unlocated_flange_edges(sample(),'top_flange',.08,max_m=.004)
        # Three leading negatives exceed 4 mm, so the whole unanchored prefix remains.
        self.assertEqual([i for i,b in enumerate(result) if endpoint_excluded(b)],[38,39])
        raw=sample()
        for i in range(9): raw[i].update(verdict=2,trace_located=False)
        self.assertFalse(any(endpoint_excluded(b) for b in exclude_unlocated_flange_edges(raw,'top_flange',.001)[:9]))

    def test_interior_or_located_negative_and_no_anchor_are_not_hidden(self):
        raw=sample();raw[20].update(verdict=2,trace_located=False)
        result=exclude_unlocated_flange_edges(raw,'top_flange',.08)
        self.assertFalse(endpoint_excluded(result[20]))
        raw[2]['trace_located']=True
        result=exclude_unlocated_flange_edges(raw,'top_flange',.08)
        self.assertFalse(any(endpoint_excluded(b) for b in result[:3]))
        for b in raw:b['trace_located']=False
        self.assertFalse(any(endpoint_excluded(b) for b in exclude_unlocated_flange_edges(raw,'top_flange',.08)))

if __name__=='__main__':unittest.main()
