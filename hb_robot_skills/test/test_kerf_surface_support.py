"""Synthetic failure cases for the experimental readout; no robot dependencies."""
import unittest
import numpy as np
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"scripts"))
from kerf_surface_support import Config, rgb_trace, local_depth, aggregate


class SurfaceTrialTests(unittest.TestCase):
    def setUp(self):
        self.cfg = Config()
        self.s = np.linspace(0, 1, 161)
        self.z = np.linspace(-15, 15, 121)
        self.sg, self.zg = np.meshgrid(self.s, self.z)

    def strip(self, center=2.5, paint_edge=False):
        if paint_edge: shade = np.where(self.zg < center, .15, .8)
        else: shade = .8-.65*np.exp(-.5*((self.zg-center)/.9)**2)
        return np.repeat(shade[..., None], 3, axis=2)

    def trial(self, image=None, depth=None):
        rgb = rgb_trace(self.strip() if image is None else image, self.s, self.z, 40, self.cfg)
        if depth is None: depth = np.zeros(self.sg.shape)
        local = local_depth(self.sg.ravel(), self.zg.ravel(), depth.ravel(), rgb, 80., self.cfg)
        return dict(rgb=rgb, depth=local)

    def test_bounded_shifted_trace(self):
        r = self.trial()['rgb']
        self.assertTrue(np.all(r['observed']))
        self.assertLess(np.max(np.abs(r['axial_mm']-2.5)), .6)
        distant = self.trial(image=self.strip(center=12.))['rgb']
        self.assertFalse(np.any(distant['observed']))

    def test_flat_and_single_paint_edge(self):
        for image in [np.full((len(self.z), len(self.s), 3), .7), self.strip(paint_edge=True)]:
            f = self.trial(image=image)
            self.assertFalse(np.any(f['rgb']['observed']))

    def test_dark_paint_line_does_not_gain_depth_support(self):
        f = self.trial()
        a = aggregate([f]*8, self.cfg)
        self.assertEqual({b['label'] for b in a['bins']}, {'RGB_TRACE_ONLY'})
        self.assertEqual(a['through_thickness'], 'NOT_ASSESSED')
        self.assertFalse(a['recut_authorized'])

    def test_surface_offset_and_tilt_invariant(self):
        groove = 2*np.exp(-.5*((self.zg-2.5)/.8)**2)
        a = self.trial(depth=groove)
        b = self.trial(depth=groove + 14 + .06*self.zg + 3*(self.sg-.5))
        np.testing.assert_allclose(a['depth']['bin_median_mm'], b['depth']['bin_median_mm'], atol=1e-7)
        self.assertTrue(np.all(a['depth']['bin_supported']))

    def test_groove_is_not_through_thickness_proof(self):
        f = self.trial(depth=2*np.exp(-.5*((self.zg-2.5)/.8)**2))
        a = aggregate([f]*8, self.cfg)
        self.assertEqual({b['label'] for b in a['bins']}, {'TRACE_WITH_DEPTH_SUPPORT'})
        self.assertEqual(a['through_thickness'], 'NOT_ASSESSED')
        self.assertEqual(a['residual_intervals'], [])

    def test_missing_depth_is_not_open(self):
        depth = np.zeros(self.sg.shape)
        # Cover the full searched trace corridor, including subpixel center
        # selection and the 1.5 mm measurement half-width.
        depth[np.abs(self.zg-2.5) <= 3] = np.nan
        f = self.trial(depth=depth)
        self.assertFalse(np.any(f['depth']['bin_supported']))
        self.assertTrue(np.all(f['depth']['bin_missing_fraction'] == 1))
        a = aggregate([f]*8, self.cfg)
        self.assertEqual({b['label'] for b in a['bins']}, {'RGB_TRACE_ONLY'})
        self.assertEqual(a['through_thickness'], 'NOT_ASSESSED')

    def test_one_frame_cannot_latch_depth_evidence(self):
        flat = self.trial()
        groove = self.trial(depth=2*np.exp(-.5*((self.zg-2.5)/.8)**2))
        a = aggregate([groove]+[flat]*7, self.cfg)
        self.assertEqual({b['label'] for b in a['bins']}, {'RGB_TRACE_ONLY'})

    def test_no_data_stays_insufficient(self):
        f = self.trial(image=np.full((len(self.z), len(self.s), 3), np.nan),
                       depth=np.full(self.sg.shape, np.nan))
        a = aggregate([f]*8, self.cfg)
        self.assertEqual({b['label'] for b in a['bins']}, {'INSUFFICIENT_DATA'})
        self.assertFalse(f['depth']['plane_valid'])


if __name__ == '__main__': unittest.main()
