#!/usr/bin/env python
"""Run with an isolated, empty ROS master and a sourced Melodic workspace.

This sensor fixture drives the normal launch entry point. GMapping builds the
occupancy grid from synthetic scans. No map, frontier, or target coordinate
is supplied to the mission. The square room is fully visible from the origin.
"""
from __future__ import division

import glob
import json
import math
import os
import shutil
import tempfile
import time
import unittest

import numpy as np
import roslaunch
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, LaserScan


def transform(parent, child, rotation):
    message = TransformStamped()
    message.header.frame_id, message.child_frame_id = parent, child
    q = message.transform.rotation
    q.x, q.y, q.z, q.w = rotation
    return message


class ClosedRoom(unittest.TestCase):
    def test_mapping_detection_stop_and_export(self):
        rospy.init_node('closed_room_fixture', anonymous=True)
        directory = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, directory)
        launch = roslaunch.rlutil.resolve_launch_arguments(['limo_maze_ros1', 'melodic_maze.launch'])[0]
        args = ['autonomous:=true', 'red_detector:=true', 'output_dir:='+directory,
                'scan_topic:=/fixture/laser', 'odom_topic:=/fixture/odometry',
                'cmd_vel_topic:=/fixture/velocity', 'rgb_topic:=/fixture/color',
                'aligned_depth_topic:=/fixture/depth', 'camera_info_topic:=/fixture/info']
        launcher = roslaunch.parent.ROSLaunchParent(rospy.get_param('/run_id'), [(launch, args)])
        launcher.start()
        self.addCleanup(launcher.shutdown)

        scan = LaserScan()
        scan.header.frame_id = 'laser'
        scan.angle_min, scan.angle_increment = -math.pi, 2*math.pi/720
        scan.angle_max = scan.angle_min + 719*scan.angle_increment
        scan.range_min, scan.range_max = .05, 8.0
        for i in range(720):
            theta = scan.angle_min + i*scan.angle_increment
            scan.ranges.append(1.20/max(abs(math.cos(theta)), abs(math.sin(theta))))
        odom = Odometry()
        odom.header.frame_id, odom.child_frame_id = 'odom', 'base_link'
        odom.pose.pose.orientation.w = 1
        pose = transform('odom', 'base_link', (0, 0, 0, 1))
        base = tf2_ros.TransformBroadcaster()
        static = tf2_ros.StaticTransformBroadcaster()
        static.sendTransform([transform('base_link', 'laser', (0, 0, 0, 1)),
                              transform('base_link', 'camera_optical', (-.5, .5, -.5, .5))])
        w = h = 48
        info = CameraInfo(width=w, height=h)
        info.K = [50, 0, 23.5, 0, 50, 23.5, 0, 0, 1]
        info.R = [1, 0, 0, 0, 1, 0, 0, 0, 1]
        info.P = [50, 0, 23.5, 0, 0, 50, 23.5, 0, 0, 0, 1, 0]
        pixels = np.zeros((h, w, 3), dtype=np.uint8)
        pixels[19:29, 19:29, 0] = 255
        rgb = Image(width=w, height=h, encoding='rgb8', step=w*3, data=pixels.tostring())
        depths = np.full((h, w), 800, dtype='<u2')
        depth = Image(width=w, height=h, encoding='16UC1', step=w*2, data=depths.tostring())
        for msg in (info, rgb, depth):
            msg.header.frame_id = 'camera_optical'
        streams = [(rospy.Publisher('/fixture/'+topic, type(msg), queue_size=1), msg)
                   for topic, msg in [('info', info), ('color', rgb), ('depth', depth),
                                      ('laser', scan), ('odometry', odom)]]
        moving = []
        def record_velocity(twist):
            if abs(twist.linear.x) + abs(twist.angular.z) > 1e-6:
                moving.append(True)
        velocity_sub = rospy.Subscriber('/fixture/velocity', Twist, record_velocity)
        self.addCleanup(velocity_sub.unregister)
        start = time.time()
        reports = []
        while not reports and time.time()-start < 65:
            now = rospy.Time.now()
            pose.header.stamp = now
            base.sendTransform(pose)
            for pub, msg in streams:
                msg.header.stamp = now
                pub.publish(msg)
            time.sleep(.09)
            reports = glob.glob(os.path.join(directory, 'mission-*.json'))
        self.assertTrue(reports, 'mission did not write a report')
        with open(reports[0]) as stream:
            result = json.load(stream)
        self.assertTrue(result['geometry_and_export_success'], result)
        self.assertTrue(result['stop_confirmed'] and result['perception_required'])
        self.assertFalse(moving)
        self.assertEqual(result['goals'], [])
        folder = result['bundle_directory']
        for filename in ('map.yaml', 'map.pgm', 'targets.json', 'annotated.svg'):
            self.assertTrue(os.path.getsize(os.path.join(folder, filename)) > 0)
        with open(os.path.join(folder, 'targets.json')) as stream:
            catalog = json.load(stream)
        self.assertEqual(catalog['class_id'], 'red_surrogate')
        targets = catalog['targets']
        self.assertEqual(len(targets), 1, targets)
        self.assertAlmostEqual(targets[0]['x'], .8, delta=.12)
        self.assertAlmostEqual(targets[0]['y'], 0, delta=.12)


if __name__ == '__main__':
    unittest.main()
