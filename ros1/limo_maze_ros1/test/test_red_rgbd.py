from __future__ import division
import os
import sys
import unittest
from collections import namedtuple

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from limo_maze_ros1.red_rgbd import red_points


class Stamp(int):
    def to_nsec(self):
        return int(self)


Header = namedtuple("Header", "stamp frame_id")
Image = namedtuple("Image", "header encoding width height step is_bigendian data")
Info = namedtuple("Info", "header width height P R K binning_x binning_y roi")
Roi = namedtuple("Roi", "x_offset y_offset width height")


def image(array, header, encoding, pad=0):
    height, width = array.shape[:2]
    step = len(array[0].tobytes()) + pad
    data = b"".join(row.tobytes() + b"\x00" * pad for row in array)
    return Image(header, encoding, width, height, step, array.dtype.byteorder == ">", data)


class RedRGBDTests(unittest.TestCase):
    def setUp(self):
        self.header = Header(Stamp(3000000000), "rgb_optical")
        self.color = np.zeros((20, 32, 3), np.uint8)
        self.color[4:14, 1:11, 0] = 255
        self.color[8:18, 20:30, 0] = 255
        self.depth = np.full((20, 32), 1000, np.uint16)
        self.depth[:, 16:] = 2000
        self.info = Info(self.header, 32, 20,
                         [100, 0, 15.5, 0, 0, 200, 9.5, 0, 0, 0, 1, 0],
                         np.eye(3).ravel(), [99, 0, 14, 0, 198, 9, 0, 0, 1],
                         0, 0, Roi(0, 0, 0, 0))

    def test_two_points_optical_projection_and_wire_layouts(self):
        expected = [(-0.1, -0.005, 1), (0.18, 0.03, 2)]
        for encoding, color in [("rgb8", self.color), ("bgr8", self.color[:, :, ::-1])]:
            rgb = image(color, self.header, encoding, pad=3)
            for depth_encoding, depth in [("16UC1", self.depth.astype(">u2")),
                                          ("32FC1", self.depth.astype("float32") * 0.001)]:
                points = red_points(rgb, image(depth, self.header, depth_encoding, pad=8), self.info)
                np.testing.assert_allclose(sorted(points), expected, rtol=1e-5, atol=1e-6)

    def test_invalid_and_mixed_surface_candidates(self):
        rgb = image(self.color, self.header, "rgb8")
        self.depth[4:14, 1:11] = 0
        self.depth[:, 25:] = 500
        self.assertEqual(red_points(rgb, image(self.depth, self.header, "16UC1"), self.info), [])

    def test_empty_valid_frame_and_unusable_depth_frame(self):
        rgb = image(self.color * 0, self.header, "rgb8")
        self.assertEqual(red_points(rgb, image(self.depth, self.header, "16UC1"), self.info), [])
        bad = np.full(self.depth.shape, np.nan, np.float32)
        with self.assertRaises(ValueError):
            red_points(rgb, image(bad, self.header, "32FC1"), self.info)

    def test_rejects_mismatched_headers_calibration_or_buffers(self):
        rgb = image(self.color, self.header, "rgb8")
        depth = image(self.depth, self.header, "16UC1")
        for bad_depth in [
                depth._replace(header=Header(Stamp(3200000000), "rgb_optical")),
                depth._replace(header=Header(self.header.stamp, "depth_optical")),
                depth._replace(header=Header(Stamp(0), "rgb_optical")),
                depth._replace(width=20), depth._replace(data=depth.data[:-2])]:
            with self.assertRaises(ValueError):
                red_points(rgb, bad_depth, self.info)
        for bad_info in [self.info._replace(header=Header(Stamp(9000000000), "rgb_optical")),
                         self.info._replace(P=[0] * 12), self.info._replace(K=[0] * 9),
                         self.info._replace(roi=Roi(1, 1, 31, 19))]:
            with self.assertRaises(ValueError):
                red_points(rgb, depth, bad_info)


if __name__ == "__main__":
    unittest.main()
