from __future__ import division
import os
import sys
import unittest

import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from limo_maze_ros1.can_projection import can_surface, depth_rays, register_depth


class ProjectionTest(unittest.TestCase):
    def test_different_resolutions_and_translated_camera(self):
        kd = np.array([[50., 0, 20], [0, 50, 15], [0, 0, 1]])
        kc = np.array([[100., 0, 60], [0, 100, 50], [0, 0, 1]])
        depth = np.ones((30, 40), np.float32)
        depth[:10] = np.nan
        pixels, xyz = register_depth(depth, depth_rays(depth.shape, (kd, None)),
                                     np.eye(3), np.array([.1, 0, 0]),
                                     (kc, None), (100, 120))
        idx = np.where((pixels == [70, 52]).all(axis=1))[0]
        self.assertEqual(len(idx), 1)
        np.testing.assert_allclose(xyz[idx[0]], [.1, .02, 1], atol=1e-6)

    def test_mixed_depth_or_missing_red_is_rejected(self):
        rows, cols = np.mgrid[:32,:32]
        pix = np.column_stack((cols.ravel(), rows.ravel()))
        xyz = np.zeros((len(pix), 3))
        image = np.zeros((32, 32, 3), np.uint8)
        box = [0, 0, 32, 32]
        xyz[:, 2] = .4
        self.assertIsNone(can_surface(box, image, pix, xyz))
        image[:, :, 2] = 200
        np.testing.assert_allclose(can_surface(box, image, pix, xyz), [0, 0, .4])
        xyz[::2, 2] = 2
        self.assertIsNone(can_surface(box, image, pix, xyz))
