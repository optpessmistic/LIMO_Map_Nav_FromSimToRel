# -*- coding: utf-8 -*-
from __future__ import division

import base64
import glob
import json
import math
import os
import shutil
import struct
import tempfile
import unittest
import xml.etree.ElementTree as ET
import zlib

from limo_maze_ros1.annotations import TargetTracker, planar_yaw, recent, save_bundle


class AssociationTest(unittest.TestCase):
    def test_distinct_frames_and_separate_targets(self):
        tracks = TargetTracker(.25, 3, 1)
        for n in (10, 10, 9, 11):
            tracks.observe((1., 2., .5), n)
        self.assertEqual(tracks.confirmed(), [])
        for n in (12, 13, 14):
            tracks.observe((1.08, 2., .5), n)
            tracks.observe((1.8, 2., .4), n)
        targets = tracks.confirmed()
        self.assertEqual([(t['uid'], t['hits']) for t in targets], [(1, 5), (2, 3)])
        self.assertAlmostEqual(targets[0]['x'], (2 + 3 * 1.08) / 5)

    def test_confirmation_deadline_and_freshness(self):
        tracks = TargetTracker(.2, 2, .5)
        tracks.observe((1, 2, 3), 100)
        self.assertFalse(tracks.observe((1, 2, 3), 500000101))
        self.assertFalse(tracks.observe((1, float('nan'), 3), 500000102))
        self.assertTrue(tracks.observe((1, 2, 3), 500000103))
        self.assertFalse(recent(0, 10, 1))
        self.assertFalse(recent(11, 10, 1))
        self.assertFalse(recent(1, 1000000002, 1))
        self.assertTrue(recent(1, 1000000001, 1))


class MapExportTest(unittest.TestCase):
    def setUp(self):
        self.parent = tempfile.mkdtemp()
        # 3 x 2 grid, rotated 90 degrees. The point falls at cell centre (1.5, .5).
        self.target = dict(uid=1, confirmed=True, x=9.75, y=20.75, z=.3,
                           first_stamp_ns=10, last_stamp_ns=12, hits=3)

    def tearDown(self):
        shutil.rmtree(self.parent)

    def export(self, targets, data=(0, -1, 100, 19, 20, 65)):
        return save_bundle(self.parent, 3, 2, .5, (10., 20., math.pi / 2), data,
                           targets, 'map', 13, 'session-a', u'object & <A>')

    def test_overlay_and_map_coordinates(self):
        path = self.export([self.target])
        with open(os.path.join(path, 'map.pgm'), 'rb') as stream:
            self.assertEqual(stream.read(), b'P5\n3 2\n255\n' + b'\xfe\xcd\x00\xfe\xcd\x00')
        with open(os.path.join(path, 'targets.json')) as stream:
            record = json.load(stream)
        self.assertEqual(record['targets'][0], self.target)
        self.assertEqual(record['map_stamp_ns'], 13)
        self.assertEqual(record['origin'], [10., 20., math.pi / 2])
        self.assertIsNone(record['all_targets_found'])
        with open(os.path.join(path, 'map.yaml')) as stream:
            self.assertIn('image: map.pgm', stream.read())
        svg = ET.parse(os.path.join(path, 'annotated.svg')).getroot()
        ns = '{http://www.w3.org/2000/svg}'
        point = svg.find(ns + 'circle')
        self.assertAlmostEqual(float(point.get('cx')), 1.5)
        self.assertAlmostEqual(float(point.get('cy')), 1.5)
        self.assertEqual(svg.find(ns + 'text').text, '#1 object & <A>')
        encoded = svg.find(ns + 'image').get('{http://www.w3.org/1999/xlink}href')
        png = base64.b64decode(encoded.split(',', 1)[1])
        self.assertTrue(png.startswith(b'\x89PNG'))
        self.assertEqual(struct.unpack('>II', png[16:24]), (3, 2))
        offset = png.index(b'IDAT')
        size = struct.unpack('>I', png[offset - 4:offset])[0]
        pixels = zlib.decompress(png[offset + 4:offset + 4 + size])
        self.assertEqual(pixels, b'\x00\xfe\xcd\x00\x00\xfe\xcd\x00')
        self.assertNotEqual(path, self.export([]))

    def test_row_order_and_atomic_rejection(self):
        path = self.export([], (0, 0, 0, -1, -1, 100))
        with open(os.path.join(path, 'map.pgm'), 'rb') as stream:
            self.assertTrue(stream.read().endswith(b'\xcd\xcd\x00\xfe\xfe\xfe'))
        before = os.listdir(self.parent)
        self.assertRaises(ValueError, self.export, [dict(self.target, x=11.)])
        self.assertRaises(ValueError, self.export, [], (0, 0, 0, -2, -1, 100))
        self.assertEqual(os.listdir(self.parent), before)
        self.assertEqual(glob.glob(os.path.join(self.parent, '.partial-*')), [])
        self.assertAlmostEqual(planar_yaw((0, 0, math.sqrt(.5), math.sqrt(.5))), math.pi / 2)
        self.assertRaises(ValueError, planar_yaw, (0, 0, 0, 0))


if __name__ == '__main__':
    unittest.main()
