#!/usr/bin/env python
"""Exercise the actual Melodic node against a private master and synthetic robot."""
from __future__ import division

import glob
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

import actionlib
import rospy
import tf
from move_base_msgs.msg import MoveBaseAction, MoveBaseResult
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header


class ExplorerGraphTest(unittest.TestCase):
    def run_case(self, drop_camera):
        directory = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, directory)
        scripts = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts')
        args = ['_output_dir:='+directory]
        annotator = subprocess.Popen([sys.executable, os.path.join(scripts, 'annotate_map.py')]+args)
        self.addCleanup(self.stop, annotator)
        rospy.wait_for_service('/limo_maze/save_annotated_map', 10.0)
        prefix = '/test_' + self._testMethodName
        maps = rospy.Publisher('/map', OccupancyGrid, queue_size=1)
        odometry = rospy.Publisher(prefix+'/odom', Odometry, queue_size=1)
        scans = rospy.Publisher(prefix+'/scan', LaserScan, queue_size=1)
        camera = rospy.Publisher(prefix+'/frame', Header, queue_size=1)
        for publisher in (maps, odometry, scans, camera):
            self.addCleanup(publisher.unregister)
        broadcaster = tf.TransformBroadcaster()
        position = [.35, .55]
        state = {'goals': 0, 'closed': False, 'publish_frames': True, 'cancelled': False}

        def handle(goal):
            state['goals'] += 1
            if drop_camera:
                state['publish_frames'] = False
                deadline = time.time()+8.
                while not server.is_preempt_requested() and time.time() < deadline:
                    time.sleep(.02)
                state['cancelled'] = server.is_preempt_requested()
                server.set_preempted()
                return
            position[:] = [goal.target_pose.pose.position.x, goal.target_pose.pose.position.y]
            # Let the client's latest real tf subscription observe the arrival.
            time.sleep(.3)
            state['closed'] = True
            server.set_succeeded(MoveBaseResult())
        server = actionlib.SimpleActionServer(prefix+'/move_base', MoveBaseAction,
                                              execute_cb=handle, auto_start=False)
        server.start()
        explorer = subprocess.Popen([sys.executable, os.path.join(scripts, 'explore_maze.py')]+args+[
            '_autonomous:=true', '_require_perception:=true', '_perception_timeout_s:=0.6',
            '_odom_topic:='+prefix+'/odom', '_scan_topic:='+prefix+'/scan',
            '_processed_frame_topic:='+prefix+'/frame', '_move_base_action:='+prefix+'/move_base',
            '_startup_timeout_s:=12', '_mission_timeout_s:=20', '_stop_timeout_s:=3'])
        self.addCleanup(self.stop, explorer)
        next_map, deadline = 0, time.time()+24.
        while explorer.poll() is None and time.time() < deadline:
            stamp = rospy.Time.now()
            if time.time() >= next_map:
                msg = OccupancyGrid()
                msg.header.frame_id, msg.header.stamp = 'map', stamp
                msg.info.width, msg.info.height, msg.info.resolution = 17, 15, .1
                msg.info.origin.orientation.w = 1
                row = [100]+([0]*15 if state['closed'] else [0]*11+[-1]*4)+[100]
                msg.data = [100]*17+row*13+[100]*17
                maps.publish(msg)
                next_map = time.time()+.4
            broadcaster.sendTransform((position[0], position[1], 0), (0,0,0,1),
                                      stamp, 'base_link', 'map')
            odom = Odometry()
            odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'odom', 'base_link'
            odometry.publish(odom)
            scan = LaserScan()
            scan.header.stamp, scan.header.frame_id = stamp, 'laser'
            scan.range_min, scan.range_max, scan.ranges = .05, 12., [1.]*10
            scans.publish(scan)
            if state['publish_frames']:
                camera.publish(Header(stamp=stamp, frame_id='camera_optical'))
            time.sleep(.04)
        self.assertEqual(explorer.poll(), 0)
        reports = glob.glob(os.path.join(directory, 'mission-*.json'))
        self.assertEqual(len(reports), 1)
        with open(reports[0]) as handle:
            report = json.load(handle)
        self.assertEqual(state['goals'], 1)
        self.assertTrue(report['stop_confirmed'])
        self.assertFalse(report['full_visual_coverage_verified'])
        if drop_camera:
            self.assertTrue(state['cancelled'])
            self.assertTrue(report['cancel_confirmed'])
            self.assertEqual(report['reason'], 'processed_frames_stale_or_unavailable')
            self.assertFalse(report['bundle_saved'])
            self.assertFalse(report['navigation_complete'])
        else:
            self.assertTrue(report['geometry_and_export_success'], report)
            self.assertTrue(report['navigation_complete'])
            self.assertTrue(os.path.isfile(os.path.join(report['bundle_directory'], 'annotated.svg')))

    @staticmethod
    def stop(process):
        if process.poll() is None:
            process.terminate()
            process.wait()

    def test_frontier_closed_stop_and_export(self):
        self.run_case(False)

    def test_expired_frames_cancel_owned_navigation(self):
        self.run_case(True)

    def test_terminal_recheck_rejects_reopened_map(self):
        # Trigger exactly at the start of final stop verification. This unit path
        # uses the actual Melodic adapter and a ROS OccupancyGrid.
        import imp
        adapter = imp.load_source('explorer_test_adapter', os.path.join(
            os.path.dirname(__file__), '..', 'scripts', 'explore_maze.py'))
        explorer = object.__new__(adapter.Explorer)
        explorer.dir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, explorer.dir)
        explorer.active = False
        explorer.attempted = []
        explorer.radius, explorer.standoff, explorer.min_area = .15, .65, 1.
        explorer.checkpoint = lambda: None
        explorer.report = {'last_map_stamp_ns': 1, 'navigation_complete': True}
        msg = OccupancyGrid()
        msg.header.stamp = rospy.Time(2)
        msg.info.width, msg.info.height, msg.info.resolution = 17, 15, .1
        msg.info.origin.orientation.w = 1.
        msg.data = [100]*17+([100]+[0]*11+[-1]*4+[100])*13+[100]*17
        explorer.inputs = lambda: (msg, (.35, .55))
        explorer.stop_confirmed = lambda: True
        explorer.finish(None)
        self.assertEqual(explorer.report['reason'], 'map_reopened_before_export')
        self.assertFalse(explorer.report['geometry_and_export_success'])
        self.assertFalse(explorer.report['navigation_complete'])


if __name__ == '__main__':
    rospy.init_node('explorer_integration_fixture', anonymous=True)
    try:
        unittest.main()
    finally:
        rospy.signal_shutdown('exploration tests complete')
