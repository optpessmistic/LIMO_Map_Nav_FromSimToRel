#!/usr/bin/env python
"""Fuse timestamped same-class detections and export a ROS 1 map snapshot."""
from __future__ import division

import threading
import time
import uuid

import rospy
import tf
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid
from std_srvs.srv import Trigger, TriggerResponse
from visualization_msgs.msg import Marker, MarkerArray

from limo_maze_ros1.annotations import TargetTracker, finite, planar_yaw, recent, save_bundle


class AnnotationNode(object):
    def __init__(self):
        self.frame = rospy.get_param('~map_frame', 'map')
        self.class_id = rospy.get_param('~target_class', 'target')
        if isinstance(self.class_id, bytes):
            self.class_id = self.class_id.decode('utf-8')
        if not self.class_id.strip():
            raise ValueError('target_class must have a label')
        self.output = rospy.get_param('~output_dir', '~/limo_runs/ros1')
        self.max_map_age = float(rospy.get_param('~max_map_age_s', 30.0))
        self.max_observation_age = float(rospy.get_param('~max_observation_age_s', 1.5))
        if not all(finite(v) and v > 0 for v in (self.max_map_age, self.max_observation_age)):
            raise ValueError('Map and observation freshness limits must be positive')
        self.tracker_args = (float(rospy.get_param('~merge_radius_m', .25)),
                             rospy.get_param('~min_hits', 3),
                             float(rospy.get_param('~confirmation_window_s', 3.0)))
        self.lock = threading.RLock()
        self.reset()
        self.listener = tf.TransformListener()
        self.markers = rospy.Publisher('/limo_maze/target_markers', MarkerArray,
                                       queue_size=1, latch=True)
        self.publish_markers()
        self.map_sub = rospy.Subscriber(rospy.get_param('~map_topic', '/map'),
                                        OccupancyGrid, self.on_map, queue_size=1)
        self.observations = rospy.Subscriber(
            rospy.get_param('~observation_topic', '/limo_maze/target_observation'),
            PointStamped, self.on_point, queue_size=25)
        self.save_service = rospy.Service('/limo_maze/save_annotated_map', Trigger, self.save)

    def reset(self):
        self.map = None
        self.session = str(uuid.uuid4())
        self.tracker = TargetTracker(*self.tracker_args)
        self.first_map_stamp = 0
        self.accepted = 0

    def on_map(self, message):
        with self.lock:
            if message.header.frame_id != self.frame or not message.header.stamp.to_nsec():
                self.reset()
                self.publish_markers()
                rospy.logwarn_throttle(5, 'Ignoring an unstamped map or unexpected map frame')
                return
            previous = self.map
            if previous is not None:
                # GMapping can legitimately enlarge the map and change its lower-left origin.
                # A clock rewind, fresh load id or replacement publisher starts a new session.
                old_load = previous.info.map_load_time.to_nsec()
                new_load = message.info.map_load_time.to_nsec()
                old_caller = (previous._connection_header or {}).get('callerid')
                new_caller = (message._connection_header or {}).get('callerid')
                if (message.header.stamp < previous.header.stamp or
                        message.header.seq < previous.header.seq or
                        (old_load and new_load and old_load != new_load) or
                        old_caller != new_caller):
                    self.reset()
                    self.publish_markers()
                    rospy.logwarn('Map session changed; cleared the previous target coordinates')
            if self.map is None:
                self.first_map_stamp = message.header.stamp.to_nsec()
            self.map = message

    def on_point(self, message):
        stamp = message.header.stamp.to_nsec()
        if (not message.header.frame_id or
                not recent(stamp, rospy.Time.now().to_nsec(), self.max_observation_age)):
            rospy.logwarn_throttle(5, 'Ignoring stale, future or unstamped target observation')
            return
        with self.lock:
            if self.map is None or stamp < self.first_map_stamp:
                return
            session = self.session
        # Retry the same acquisition time across a short TF publication lag. Wall
        # sleeps and a fixed attempt count keep this bounded even with a paused clock.
        for attempt in range(4):
            try:
                mapped = self.listener.transformPoint(self.frame, message).point
                break
            except tf.Exception as exc:
                if attempt == 3:
                    rospy.logwarn_throttle(5, 'No transform at target acquisition time: %s' % exc)
                    return
                time.sleep(.05)
        point = (mapped.x, mapped.y, mapped.z)
        with self.lock:
            now = rospy.Time.now().to_nsec()
            if (session != self.session or not all(finite(v) for v in point) or
                    not recent(stamp, now, self.max_observation_age) or
                    not recent(self.map.header.stamp.to_nsec(), now, self.max_map_age)):
                return
            self.accepted += 1
            if self.tracker.observe(point, stamp):
                self.publish_markers()

    def publish_markers(self):
        array = MarkerArray()
        clear = Marker()
        clear.header.frame_id = self.frame
        clear.action = Marker.DELETEALL
        array.markers.append(clear)
        for t in self.tracker.confirmed():
            for symbol in ('position', 'label'):
                m = Marker()
                m.header.frame_id = self.frame
                m.ns, m.id, m.action = symbol, t['uid'], Marker.ADD
                m.pose.orientation.w = 1.0
                m.pose.position.x, m.pose.position.y, m.pose.position.z = t['x'], t['y'], t['z']
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, .30, .06, 1.0
                if symbol == 'position':
                    m.type = Marker.SPHERE
                    m.scale.x = m.scale.y = m.scale.z = .10
                else:
                    m.type = Marker.TEXT_VIEW_FACING
                    m.pose.position.z += .15
                    m.scale.z = .10
                    m.text = '%s #%d' % (self.class_id, t['uid'])
                array.markers.append(m)
        self.markers.publish(array)

    def save(self, _request):
        with self.lock:
            grid = self.map
            if grid is None or not recent(grid.header.stamp.to_nsec(), rospy.Time.now().to_nsec(),
                                          self.max_map_age):
                return TriggerResponse(False, 'A fresh occupancy grid is required')
            targets = self.tracker.confirmed()
            session = self.session
            stats = {'valid_transformed_observations': self.accepted,
                     'observation_publishers_at_export': self.observations.get_num_connections()}
        try:
            q = grid.info.origin.orientation
            yaw = planar_yaw((q.x, q.y, q.z, q.w))
            origin = (grid.info.origin.position.x, grid.info.origin.position.y, yaw)
            destination = save_bundle(self.output, grid.info.width, grid.info.height,
                                      grid.info.resolution, origin, grid.data, targets,
                                      self.frame, grid.header.stamp.to_nsec(), session,
                                      self.class_id, stats)
        except (ValueError, OSError, IOError, OverflowError) as exc:
            rospy.logerr('Map snapshot failed: %s', exc)
            return TriggerResponse(False, str(exc))
        with self.lock:
            if session != self.session:
                return TriggerResponse(False, 'Map session changed during export; old snapshot at ' +
                                       destination)
        return TriggerResponse(True, destination)


if __name__ == '__main__':
    rospy.init_node('limo_map_annotations')
    AnnotationNode()
    rospy.spin()
