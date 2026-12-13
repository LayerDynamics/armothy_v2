"""Independent pinhole fixture for the H4 tabletop diagnostic."""
import unittest

import numpy as np

from vial_stereo import vial_stereo


class VialStereo(unittest.TestCase):
    def test_blur_recovery_respects_local_contrast(self):
        from vial_stereo import _view
        def observed(background):
            image = np.full((39, 39), background, np.uint8)
            image[10:29, 10:29] = 78
            image[11:28, 11:28] = 70 + (np.indices((17, 17)).sum(0)%3 - 1)
            return _view(image, 70, np.array([19.,19.]), np.array(self.cal['K_left']),
                         self.cal['base_from_left'])[2]
        assert observed(130)[10, 19]
        assert not observed(82)[10, 19]
        assert not observed(130)[9, 19]

    def test_independent_first_return(self):
        from vial_stereo import check_vial_ranges
        centers = np.array([[0.,0.,25.],[30.,0.,25.]])
        origin = np.array([-100.,0.,25.])
        obs = np.array([[[-14.,0.,25.],[-24.,0.,25.],[np.nan]*3]])
        r = check_vial_ranges(centers,origin,obs)
        np.testing.assert_array_equal(r['scene_vial_range_index'],[[0,0,-1]])
        np.testing.assert_allclose(r['scene_vial_range_error_mm'],[[0.,-10.,np.nan]])
        top = check_vial_ranges(centers,np.array([0.,0.,120.]),np.array([[[0.,0.,50.]]]))
        self.assertEqual(top['scene_vial_expected_mm'].item(),70.)
        duplicate = check_vial_ranges(np.repeat(centers[:1],2,axis=0),origin,obs)
        self.assertTrue((duplicate['scene_vial_range_index']==-1).all())

    def setUp(self):
        K = [[500, 0, 319.5], [0, 500, 239.5], [0, 0, 1]]
        rel = np.eye(4)
        rel[0, 3] = -42
        pose = np.diag([1., -1., -1., 1.])
        pose[2, 3] = 1000
        self.cal = dict(K_left=K, K_right=K, D_left=[0]*5, D_right=[0]*5,
                        base_from_left=pose, right_from_left=rel)
        self.mask = np.zeros((480, 640), bool)
        self.left = self.render(0)
        self.right = self.render(42)

    @staticmethod
    def render(camera_x):
        v, u = np.indices((480, 640))
        image = np.zeros((480, 640), np.uint8)
        for z in range(0, 51, 2):
            x = camera_x + (u-319.5)*(1000-z)/500
            y = -(v-239.5)*(1000-z)/500
            image[(x-93)**2 + (y+71)**2 <= 14**2] = 159
        return image

    def test_visible_surface(self):
        out = vial_stereo(self.left, self.right, self.mask, self.cal)
        np.testing.assert_allclose(out['scene_vial_centers_base_mm'], [[93,-71,25]], atol=.6)
        self.assertGreater(len(out['scene_vial_pixel']), 100)

    def test_perturbed_intensity_preserves_geometry_but_blank_eye_rejected(self):
        rng = np.random.default_rng(71)
        for n in (1, 2):
            def perturb(im):
                return np.clip(im.astype(int)+rng.integers(-n,n+1,im.shape),0,255).astype('u1')
            left, right = perturb(self.left), perturb(self.right)
            out = vial_stereo(left, right, self.mask, self.cal)
            np.testing.assert_allclose(out['scene_vial_centers_base_mm'], [[93,-71,25]], atol=.6)
            blank = perturb(np.zeros_like(right))
            self.assertFalse(vial_stereo(left, blank, self.mask, self.cal)['scene_vial_centers_base_mm'].size)
        self.assertTrue((self.left.ravel()[out['scene_vial_pixel']] == 159).all())

    def test_rejections(self):
        for right in [self.left, np.zeros_like(self.right), np.roll(self.right, 5, 0),
                      np.roll(self.right, 6, 1)]:
            self.assertFalse(vial_stereo(self.left, right, self.mask, self.cal)['scene_vial_pixel'].size)
        self.mask[:] = True
        self.assertFalse(vial_stereo(self.left, self.right, self.mask, self.cal)['scene_vial_pixel'].size)
        self.mask[:] = False
        self.cal['D_right'][0] = .1
        self.assertFalse(vial_stereo(self.left, self.right, self.mask, self.cal)['scene_vial_pixel'].size)
