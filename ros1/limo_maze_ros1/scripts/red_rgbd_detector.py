#!/usr/bin/env python
"""Publish red surrogate observations using registered, rectified RGB-D input."""
import cv2
import message_filters
import rospy
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header

from limo_maze_ros1.red_rgbd import red_points


class RedDetector(object):
    def __init__(self):
        topics = [rospy.get_param("~" + name).strip() for name in
                  ("rgb_topic", "aligned_depth_topic", "camera_info_topic")]
        if not all(topics) or len(set(rospy.resolve_name(topic) for topic in topics)) != 3:
            raise ValueError("Set three distinct rectified RGB, registered depth and CameraInfo topics")
        self.min_area = int(rospy.get_param("~min_area_pixels", 30))
        if self.min_area < 1:
            raise ValueError("min_area_pixels must be positive")
        self.output = rospy.Publisher(rospy.get_param("~observation_topic", "/limo_maze/target_observation"),
                                      PointStamped, queue_size=20)
        self.processed = rospy.Publisher(rospy.get_param("~processed_frame_topic", "/limo_maze/processed_frame"),
                                         Header, queue_size=5)
        self.info = None
        self.info_sub = rospy.Subscriber(topics[2], CameraInfo, self.on_info, queue_size=1)
        self.images = [message_filters.Subscriber(topic, Image, queue_size=1, buff_size=2**24)
                       for topic in topics[:2]]
        self.sync = message_filters.ApproximateTimeSynchronizer(self.images, queue_size=5, slop=0.05)
        self.sync.registerCallback(self.on_images)

    def on_info(self, info):
        self.info = info

    def on_images(self, rgb, depth):
        info = self.info
        if info is None:
            rospy.logwarn_throttle(5, "Waiting for RGB CameraInfo")
            return
        try:
            points = red_points(rgb, depth, info, self.min_area)
        except (ValueError, TypeError, cv2.error) as exc:
            rospy.logwarn_throttle(5, "Rejected RGB-D pair: %s", exc)
            return
        for x, y, z in points:
            msg = PointStamped()
            msg.header = rgb.header
            msg.point.x, msg.point.y, msg.point.z = x, y, z
            self.output.publish(msg)
        self.processed.publish(rgb.header)


if __name__ == "__main__":
    rospy.init_node("red_rgbd_detector")
    try:
        detector = RedDetector()
    except (KeyError, ValueError) as exc:
        rospy.logfatal("RGB-D detector configuration: %s", exc)
        raise SystemExit(1)
    rospy.spin()
