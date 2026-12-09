#!/usr/bin/env python
"""Run against an isolated ROS 1 master, using synthetic map, TF and detections."""
from __future__ import division

import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

import rospy
import tf
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray


class AnnotationGraphTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.mkdtemp()
        script = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'annotate_map.py')
        self.node = subprocess.Popen([sys.executable, script, '_output_dir:=' + self.directory])
        self.maps = rospy.Publisher('/map', OccupancyGrid, queue_size=1, latch=True)
        self.targets = rospy.Publisher('/limo_maze/target_observation', PointStamped, queue_size=10)
        self.broadcaster = tf.TransformBroadcaster()
        self.addCleanup(self.cleanup)
        rospy.wait_for_service('/limo_maze/save_annotated_map', timeout=10)
        self.save = rospy.ServiceProxy('/limo_maze/save_annotated_map', Trigger)
        timeout = time.time() + 5
        while not (self.maps.get_num_connections() and self.targets.get_num_connections()):
            self.assertLess(time.time(), timeout)
            time.sleep(.05)

    def cleanup(self):
        self.node.terminate()
        self.node.wait()
        self.maps.unregister()
        self.targets.unregister()
        shutil.rmtree(self.directory)

    def send_map(self, stamp):
        m = OccupancyGrid()
        m.header.frame_id, m.header.stamp = 'map', stamp
        m.info.width, m.info.height, m.info.resolution = 10, 10, 1.
        m.info.origin.orientation.w = 1.
        m.data = [0] * 100
        self.maps.publish(m)
        time.sleep(.15)

    def point(self, stamp):
        msg = PointStamped()
        msg.header.frame_id, msg.header.stamp = 'camera', stamp
        msg.point.x, msg.point.y, msg.point.z = .25, .5, .2
        self.targets.publish(msg)
        time.sleep(.08)

    def read_saved(self):
        result = self.save()
        self.assertTrue(result.success, result.message)
        with open(os.path.join(result.message, 'targets.json')) as stream:
            return json.load(stream)

    def test_stamped_tf_markers_export_and_map_restart(self):
        self.assertFalse(self.save().success)
        first = rospy.Time.now()
        self.send_map(first)
        measured = []
        # Send a later, different camera pose before delivering the detections.
        for x in (1., 1., 1., 3.):
            stamp = rospy.Time.now()
            self.broadcaster.sendTransform((x, 2., 0.), (0., 0., 0., 1.), stamp, 'camera', 'map')
            measured.append(stamp)
            time.sleep(.04)
        self.point(rospy.Time(0))
        self.point(measured[0])
        self.point(measured[0])
        self.point(measured[1])
        self.assertEqual(self.read_saved()['confirmed_target_count'], 0)
        self.point(measured[2])
        record = self.read_saved()
        self.assertEqual(record['confirmed_target_count'], 1)
        target = record['targets'][0]
        self.assertAlmostEqual(target['x'], 1.25)
        self.assertAlmostEqual(target['y'], 2.50)
        self.assertEqual(target['hits'], 3)
        markers = rospy.wait_for_message('/limo_maze/target_markers', MarkerArray, timeout=5)
        self.assertEqual([m.type for m in markers.markers if m.action == Marker.ADD],
                         [Marker.SPHERE, Marker.TEXT_VIEW_FACING])
        self.send_map(first - rospy.Duration(.01))
        restarted = self.read_saved()
        self.assertNotEqual(record['map_session'], restarted['map_session'])
        self.assertEqual(restarted['confirmed_target_count'], 0)


if __name__ == '__main__':
    rospy.init_node('annotation_integration_fixture', anonymous=True)
    unittest.main()
