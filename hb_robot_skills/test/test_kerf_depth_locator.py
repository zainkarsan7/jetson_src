import unittest
from pathlib import Path
import sys
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from kerf_depth_locator import depth_trace
from kerf_surface_support import Config,analyse_observation,aggregate


class DepthLocatorTests(unittest.TestCase):
    def setUp(self):
        self.cfg=Config(search_half_width_mm=20.)
        self.s,self.z=np.meshgrid(np.linspace(0,1,152),np.arange(-30,30.01,.5))
        self.plane=.08*self.z+1.3*self.s
    def locate(self,d):
        return depth_trace(self.s.ravel(),self.z.ravel(),d.ravel(),38,self.cfg)
    def test_flat_sloped_plane_single_edge_and_missing_frame_are_not_traces(self):
        for d in [self.plane,self.plane+4*(self.z>0),np.full_like(self.plane,np.nan)]:
            self.assertFalse(self.locate(d)['observed'].any())
    def test_recess_location_and_deeper_web_return(self):
        d=self.plane+4*(abs(self.z+2)<=1)
        for extra in [False,True]:
            if extra:d[(abs(self.z+2)<=1)&(self.s>.45)&(self.s<.58)]+=20
            r=self.locate(d)
            self.assertEqual((r['kind']==1).sum(),38)
            self.assertLessEqual(max(abs(r['axial_mm']+2)),.5)
    def test_bounded_missing_corridor_remains_unmeasured(self):
        d=self.plane.copy();d[abs(self.z+2)<=1]=np.nan
        r=self.locate(d)
        self.assertEqual((r['kind']==2).sum(),38)
        self.assertFalse((r['kind']==1).any())
    def test_pixels_outside_image_footprint_cannot_manufacture_a_corridor(self):
        keep=abs(self.z+2)>1
        r=depth_trace(self.s[keep],self.z[keep],self.plane[keep],38,self.cfg)
        self.assertFalse(r['observed'].any())
    def test_too_few_native_pixels_cannot_gain_support_by_ribbon_resampling(self):
        r=depth_trace([.5],[0.],[5.],38,self.cfg)
        self.assertFalse(r['observed'].any());self.assertEqual(r['valid_pixels'].sum(),1)
    def frame(self,shade=180,groove=True):
        u,v=np.meshgrid(np.arange(320),np.arange(240))
        rgb=np.full((240,320,3),shade,dtype=np.uint8)
        depth=.314+(.004*np.exp(-.5*((v-122.5)/1.3)**2) if groove else np.zeros(v.shape))
        k=np.array([[300.,0,160],[0,300,120],[0,0,1]])
        transform=np.array([[1.,0,0,0],[0,0,1,0],[0,-1,0,.3],[0,0,0,1]])
        return analyse_observation(rgb,depth,k,np.zeros(8),transform,[-.04,0,0],[.04,0,0],[0,-1,0],self.cfg)
    def test_uniform_rgb_cannot_veto_depth_geometry_and_temporal_gate_remains(self):
        frames=[self.frame(shade=x) for x in [20,70,150,240]]
        self.assertTrue(all(not f['rgb']['observed'].any() for f in frames))
        a=aggregate(frames,self.cfg)
        self.assertGreater(sum(b['label']=='DEPTH_TRACE' for b in a['bins']),.8*len(a['bins']))
        self.assertEqual(a['through_thickness'],'NOT_ASSESSED')
        a=aggregate([frames[0]]+[self.frame(groove=False)]*7,self.cfg)
        self.assertFalse(any(b['label']=='DEPTH_TRACE' for b in a['bins']))
    def test_inconsistent_frame_locations_do_not_create_a_repeatable_trace(self):
        frames=[self.frame() for _ in range(4)]
        for f,offset in zip(frames,[-9,-3,3,9]):f['trace']['axial_mm'][:]=offset
        a=aggregate(frames,self.cfg)
        self.assertFalse(any(b['label']=='DEPTH_TRACE' for b in a['bins']))


if __name__=='__main__':unittest.main()
