import sys,unittest,math
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from kerf_operational_support import (refine_partial_support,exclude_extremity_unknowns,
    endpoint_excluded,decide)

def evidence(good,known=1.,key='p'):
    return {key:good,key+'_coverage':known,'_good':[(0.,good)] if good else [],'_known':[(0.,known)] if known else []}
def regional(p,g):
    return refine_partial_support([dict(s0=0.,s1=1.,trace_located=True)],
        [p],[g],policy='extremity_10_80_10',gap_weight=.5)

class ExtremityPolicyTests(unittest.TestCase):
    def test_exact_boundaries_and_independent_weighting(self):
        bins=regional(evidence(0.),evidence(1.,key='g'))
        self.assertEqual([(b['s0'],b['s1']) for b in bins],[(0.,.1),(.1,.9),(.9,1.)])
        self.assertEqual([b['verdict'] for b in bins],[1,2,1])
        self.assertEqual([round(b['score'],5) for b in bins],[.8,.5,.8])
        self.assertTrue(all(b['p']==0 and b['g']==1 for b in bins))

    def test_measured_no_gap_remains_negative_even_at_both_ends(self):
        bins=regional(evidence(1.),evidence(0.,key='g'))
        self.assertTrue(all(b['verdict']==2 for b in bins))
        self.assertFalse(any(endpoint_excluded(b) for b in exclude_extremity_unknowns(bins,True)))

    def test_unknown_end_disposition_is_not_green_or_location_dependent(self):
        p=evidence(1.)
        g=dict(g=.8,g_coverage=.8,_good=[(.1,.9)],_known=[(.1,.9)])
        bins=regional(p,g)
        self.assertEqual([b['verdict'] for b in bins],[0,1,0])
        out=exclude_extremity_unknowns(bins,True)
        self.assertEqual([endpoint_excluded(b) for b in out],[True,False,True])
        self.assertTrue(math.isnan(out[0]['g']))
        self.assertEqual(out[0]['score'],bins[0]['score'])
        self.assertFalse(any(endpoint_excluded(b) for b in exclude_extremity_unknowns(bins,False)))

    def test_interior_unknown_and_no_gap_are_not_hidden_by_edge_policy(self):
        p=evidence(1.)
        g=dict(g=.98,g_coverage=.98,_good=[(0.,.6),(.62,1.)],_known=[(0.,.6),(.62,1.)])
        bins=exclude_extremity_unknowns(regional(p,g),True)
        hole=next(b for b in bins if b['s0']==.6)
        self.assertEqual(hole['verdict'],0);self.assertFalse(endpoint_excluded(hole))
        g['_known']=[(0.,1.)];g['g_coverage']=1.
        hole=next(b for b in regional(p,g) if b['s0']==.6)
        self.assertEqual(hole['verdict'],2)

    def test_no_interior_anchor_means_no_endpoint_exemptions(self):
        bins=regional(evidence(0.,0.),evidence(0.,0.,key='g'))
        self.assertFalse(any(endpoint_excluded(b) for b in exclude_extremity_unknowns(bins,True)))

    def test_recut_limits_do_not_redefine_original_feature_extremities(self):
        b=refine_partial_support([dict(s0=.3,s1=.4)],
            [dict(p=0.,p_coverage=1.,_good=[],_known=[(.3,.4)])],
            [dict(g=1.,g_coverage=1.,_good=[(.3,.4)],_known=[(.3,.4)])],
            attempted=[(.3,.4)],policy='extremity_10_80_10',gap_weight=.5)[0]
        self.assertEqual(b['region'],'middle');self.assertEqual(b['verdict'],2)
        self.assertAlmostEqual(b['score'],.5)

    def test_region_policy_cannot_be_applied_without_spatial_interval(self):
        with self.assertRaises(ValueError):
            decide(evidence(1.),evidence(1.,key='g'),policy='extremity_10_80_10',gap_weight=.5)

if __name__=='__main__':unittest.main()

class InboardRegions(unittest.TestCase):
    def test_original_length_drives_both_boundaries(self):
        from kerf_operational_support import resolve_region_policy, edge_fraction
        policy=resolve_region_policy('extremity_inboard','top_flange',.074,.008)
        self.assertAlmostEqual(edge_fraction(policy),8/74)
        p={'p':0.,'p_coverage':1.,'_good':[],'_known':[(0.,1.)]}
        g={'g':1.,'g_coverage':1.,'_good':[(0.,1.)],'_known':[(0.,1.)]}
        out=refine_partial_support([{'s0':0.,'s1':1.}],[p],[g],policy=policy,gap_weight=.5)
        self.assertEqual([b['verdict'] for b in out],[1,2,1])
        self.assertAlmostEqual(out[0]['s1'],8/74)
        self.assertAlmostEqual(out[1]['s1'],1-8/74)
        # A recut-only input remains in original coordinates, not [0,1].
        out=refine_partial_support([{'s0':.105,'s1':.12}],[p],[g],policy=policy,gap_weight=.5)
        self.assertEqual([b['verdict'] for b in out],[1,2])
        self.assertAlmostEqual(out[0]['s1'],8/74)

    def test_unknowns_middle_and_negatives(self):
        from kerf_operational_support import resolve_region_policy
        policy=resolve_region_policy('extremity_inboard','bottom_flange',.074,.008)
        f=8/74
        bins=[{'s0':0.,'s1':f,'verdict':0},{'s0':f,'s1':1-f,'verdict':1},
              {'s0':1-f,'s1':1.,'verdict':2}]
        out=exclude_extremity_unknowns(bins,True,policy)
        self.assertTrue(endpoint_excluded(out[0]))
        self.assertFalse(endpoint_excluded(out[-1]))
        bins[1]['verdict']=0
        self.assertFalse(any(endpoint_excluded(b) for b in exclude_extremity_unknowns(bins,True,policy)))

    def test_disabled_web_overlap_and_malformed(self):
        from kerf_operational_support import resolve_region_policy, edge_fraction, validate_policy
        for feature,length,offset in [('left_web',.131,.008),('top_flange',.074,0.),('top_flange',.012,.008)]:
            self.assertEqual(edge_fraction(resolve_region_policy('extremity_inboard',feature,length,offset)),0.)
        for value in ('nan','inf','-0.1','0.5','0.6','0.1junk',' 0.1',''):
            with self.assertRaises(ValueError):validate_policy('extremity_fraction_v1:'+value,.5)
        for length in (0.,float('nan')):
            with self.assertRaises(ValueError):resolve_region_policy('extremity_inboard','top_flange',length,.008)
