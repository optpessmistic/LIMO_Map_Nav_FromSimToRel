#!/usr/bin/env python
"""Fuse stamped coke-can detections with the corresponding native RGB-D images."""
from collections import deque
import json
import threading
import time

import cv2
import numpy as np
import rospy
import tf
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header, String

from limo_maze_ros1.can_projection import calibration, depth_rays, register_depth, can_surface
from limo_maze_ros1.red_rgbd import image_array


class CanMapper(object):
    def __init__(self):
        self.lock = threading.Condition()
        self.streams = {}
        self.subs = []
        for key, name, cls in [('rgb', '/camera/color/image_raw', Image),
                               ('depth', '/camera/depth/image_raw', Image),
                               ('color_info', '/camera/color/camera_info', CameraInfo),
                               ('depth_info', '/camera/depth/camera_info', CameraInfo)]:
            self.streams[key] = deque(maxlen=40)
            self.subs.append(rospy.Subscriber(rospy.get_param('~'+key+'_topic', name), cls,
                             self.cache, callback_args=key, queue_size=2, buff_size=2**22))
        self.tf = tf.TransformListener()
        self.ray_key = None
        self.point = rospy.Publisher('~observation', PointStamped, queue_size=10)
        self.processed = rospy.Publisher('~processed_frame', Header, queue_size=2)
        self.dets = rospy.Subscriber(rospy.get_param('~detections_topic', '/coke_can/detections'),
                                     String, self.detected, queue_size=1)

    def cache(self, msg, key):
        with self.lock:
            self.streams[key].append(msg)
            self.lock.notify_all()

    def pair(self, ns):
        # The HTTP detector echoes the exact acquisition stamp from its RGB input.
        end = time.time() + .16
        with self.lock:
            while not rospy.is_shutdown():
                rgb = next((m for m in reversed(self.streams['rgb'])
                            if m.header.stamp.to_nsec() == ns), None)
                def nearest(key, stamp):
                    seq = self.streams[key]
                    return min(seq, key=lambda m: abs(m.header.stamp.to_nsec()-stamp)) if seq else None
                dep = nearest('depth', ns)
                ci = nearest('color_info', ns)
                di = nearest('depth_info', dep.header.stamp.to_nsec()) if dep else None
                if (rgb and dep and ci and di and abs(dep.header.stamp.to_nsec()-ns) <= 35000000
                        and abs(ci.header.stamp.to_nsec()-ns) <= 35000000
                        and di.header.stamp == dep.header.stamp):
                    return rgb, dep, ci, di
                remaining = end-time.time()
                if remaining <= 0:
                    break
                self.lock.wait(remaining)
        raise ValueError("No matching RGB frame, depth or camera calibration")

    def detected(self, message):
        try:
            self.process(json.loads(message.data))
        except (ValueError, KeyError, IndexError, TypeError, cv2.error, tf.Exception) as exc:
            rospy.logwarn_throttle(4, "Can mapping skipped: %s", exc)

    def process(self, result):
        ns = result['stamp_ns']
        if result['schema'] != 1 or not 0 <= rospy.Time.now().to_nsec()-ns < 1500000000:
            raise ValueError("Unexpected schema or stale detection")
        rgb, dep, ci, di = self.pair(ns)
        frame = rgb.header.frame_id
        if (not frame or result['frame_id'] != frame or not dep.header.frame_id or
                dep.header.frame_id == frame or rgb.encoding not in ('rgb8', 'bgr8') or
                dep.encoding not in ('16UC1', '32FC1') or
                (result['width'], result['height']) != (rgb.width, rgb.height)):
            raise ValueError("Expected raw RGB and native depth in distinct optical frames")
        cm, dm = calibration(ci, rgb), calibration(di, dep)
        depth = image_array(dep)
        depth_m = depth.astype(np.float32) * (.001 if dep.encoding == '16UC1' else 1.)
        if not np.any((depth_m >= .15) & (depth_m <= 6.)):
            raise ValueError("No valid depth samples")
        trans, quat = self.tf.lookupTransform(frame, dep.header.frame_id, dep.header.stamp)
        detections = [d for d in result['detections'] if d['class'] == 'coke_can']
        if detections:
            key = (depth.shape, tuple(di.K), tuple(di.D))
            if self.ray_key != key:
                self.rays = depth_rays(depth.shape, dm)
                self.ray_key = key
            rot = tf.transformations.quaternion_matrix(quat)[:3,:3]
            pixels, xyz = register_depth(depth_m, self.rays, rot, np.asarray(trans), cm, (rgb.height, rgb.width))
            color = image_array(rgb)
            bgr = cv2.cvtColor(color, cv2.COLOR_RGB2BGR) if rgb.encoding == 'rgb8' else color
            found = 0
            for d in detections:
                coords = can_surface(d['bbox_xyxy'], bgr, pixels, xyz)
                if coords is None:
                    continue
                point = PointStamped()
                point.header = rgb.header
                point.point.x, point.point.y, point.point.z = coords
                self.point.publish(point)
                found += 1
            if not found:
                rospy.logwarn_throttle(5, "Can detected, but no consistent red-surface depth in its box")
        self.processed.publish(rgb.header)


if __name__ == '__main__':
    rospy.init_node('can_mapper')
    mapper = CanMapper()
    rospy.spin()
