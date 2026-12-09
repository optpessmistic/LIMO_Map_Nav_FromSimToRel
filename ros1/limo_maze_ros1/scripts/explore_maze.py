#!/usr/bin/env python
"""Opt-in ROS 1 frontier exploration. move_base owns the velocity output."""
from __future__ import division, print_function

import errno
import json
import math
import os
import tempfile
import threading
import time

import actionlib
import rospy
import tf2_ros
from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from limo_maze_ros1.frontier import Grid, choose_frontier, finite, yaw


# Linux elapsed real time since a fixed point, also available on Python 2.7.
wall_time = getattr(time, 'monotonic', lambda: os.times()[4])
TERMINAL = (GoalStatus.PREEMPTED, GoalStatus.SUCCEEDED, GoalStatus.ABORTED,
            GoalStatus.REJECTED, GoalStatus.RECALLED)


class Blocked(Exception):
    pass


def positive(name, default):
    value = float(rospy.get_param('~'+name, default))
    if not finite(value) or value <= 0:
        raise ValueError(name+' must be positive and finite')
    return value


def fresh(stamp, received, age):
    ros_age = (rospy.Time.now() - stamp).to_sec()
    return stamp.to_sec() > 0 and -0.25 <= ros_age <= age and wall_time()-received <= age


def bounded(function, timeout, reason):
    """Bound blocking action discovery and service RPCs in real time."""
    done = threading.Event()
    result = []

    def call():
        try:
            result.append(function())
        except Exception as error:
            result.append(error)
        finally:
            done.set()
    worker = threading.Thread(target=call)
    worker.daemon = True
    worker.start()
    deadline = wall_time()+timeout
    while not done.is_set():
        if rospy.is_shutdown() or wall_time() >= deadline:
            raise Blocked(reason+'_timeout')
        done.wait(0.1)
    if isinstance(result[0], Exception):
        raise Blocked(reason+'_failed: '+str(result[0]))
    return result[0]


class Explorer(object):
    def __init__(self):
        self.frame = rospy.get_param('~map_frame', 'map')
        self.base = rospy.get_param('~base_frame', 'base_link')
        self.odom_frame = rospy.get_param('~odom_frame', 'odom')
        self.radius = positive('robot_radius_m', 0.224)
        self.standoff = positive('frontier_standoff_m', 0.65)
        self.map_age = positive('max_map_age_s', 30.0)
        self.sensor_age = positive('sensor_timeout_s', 2.0)
        self.tf_age = positive('tf_max_age_s', 2.0)
        self.perception_age = positive('perception_timeout_s', 3.0)
        self.goal_timeout = positive('goal_timeout_s', 90.0)
        self.startup_wait = positive('startup_timeout_s', 40.0)
        self.mission_timeout = positive('mission_timeout_s', 900.0)
        self.stop_timeout = positive('stop_timeout_s', 8.0)
        self.save_timeout = positive('save_timeout_s', 15.0)
        self.min_area = positive('min_mapped_area_m2', 1.0)
        self.save_service = rospy.get_param('~save_service', '/limo_maze/save_annotated_map')
        self.require_perception = rospy.get_param('~require_perception', False)
        self.dir = os.path.expanduser(rospy.get_param('~output_dir', '~/limo_runs/ros1'))
        try:
            os.makedirs(self.dir)
        except OSError as error:
            if error.errno != errno.EEXIST or not os.path.isdir(self.dir):
                raise
        self.active = False
        self.lock = threading.Lock()
        self.latest_map = self.odom = self.scan = self.image = None
        self.stationary_since = None
        self.stationary_count = 0
        self.attempted = []
        self.map_changed = False
        self.report = {"navigation_complete": False, "stop_confirmed": False,
                       "bundle_saved": False, "bundle_directory": None,
                       "perception_required": self.require_perception,
                       "full_visual_coverage_verified": False, "goals": []}
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.client = actionlib.SimpleActionClient(rospy.get_param('~move_base_action', '/move_base'),
                                                   MoveBaseAction)
        rospy.Subscriber(rospy.get_param('~map_topic', '/map'), OccupancyGrid, self.map_cb,
                         queue_size=1, buff_size=16*1024*1024)
        rospy.Subscriber(rospy.get_param('~odom_topic', '/odom'), Odometry, self.odom_cb, queue_size=1)
        rospy.Subscriber(rospy.get_param('~scan_topic', '/scan'), LaserScan, self.scan_cb, queue_size=1)
        if self.require_perception:
            rospy.Subscriber(rospy.get_param('~processed_frame_topic', '/limo_maze/processed_frame'),
                             Header, self.image_cb, queue_size=1)
        rospy.on_shutdown(self.cancel_own_goal)

    def cancel_own_goal(self):
        if self.active:
            self.client.cancel_goal()

    def map_cb(self, msg):
        with self.lock:
            if self.latest_map is not None:
                old = self.latest_map[0]
                old_load, new_load = old.info.map_load_time, msg.info.map_load_time
                if (msg.header.stamp < old.header.stamp or
                        (old_load.to_nsec() and new_load.to_nsec() and old_load != new_load) or
                        (old._connection_header or {}).get('callerid') !=
                        (msg._connection_header or {}).get('callerid')):
                    self.map_changed = True
            self.latest_map = (msg, wall_time())

    def scan_cb(self, msg):
        with self.lock:
            # A fresh header alone cannot validate an empty scan.
            self.scan = ((msg.header.stamp, wall_time()) if msg.header.frame_id and any(
                msg.range_min <= r <= msg.range_max or r == float('inf') for r in msg.ranges) else None)

    def image_cb(self, header):
        with self.lock:
            self.image = (header.stamp, wall_time()) if header.frame_id else None

    def odom_cb(self, msg):
        stamp, now = msg.header.stamp, wall_time()
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        valid = (msg.header.frame_id.lstrip('/') == self.odom_frame.lstrip('/') and
                 msg.child_frame_id.lstrip('/') == self.base.lstrip('/') and
                 all(finite(n) for n in (v.x, v.y, w.z)))
        with self.lock:
            previous = self.odom
            self.odom = (stamp, now) if valid else None
            if (not valid or not fresh(stamp, now, self.sensor_age) or
                    math.hypot(v.x, v.y) > 0.015 or abs(w.z) > 0.04):
                self.stationary_since, self.stationary_count = None, 0
            elif previous is None or stamp != previous[0]:
                if (self.stationary_since is None or previous is None or
                        stamp < previous[0] or now-previous[1] > self.sensor_age):
                    self.stationary_since, self.stationary_count = now, 0
                self.stationary_count += 1

    def inputs(self):
        with self.lock:
            latest_map, odom, scan, image = self.latest_map, self.odom, self.scan, self.image
            if self.map_changed:
                raise Blocked("map_session_changed")
        if latest_map is None:
            raise Blocked("map_unavailable")
        msg, received = latest_map
        if (msg.header.frame_id.lstrip('/') != self.frame.lstrip('/') or
                not fresh(msg.header.stamp, received, self.map_age)):
            raise Blocked("map_stale_or_wrong_frame")
        for name, sample in (("scan", scan), ("odometry", odom)):
            if sample is None or not fresh(sample[0], sample[1], self.sensor_age):
                raise Blocked(name+"_stale_or_unavailable")
        if self.require_perception and (image is None or not fresh(image[0], image[1], self.perception_age)):
            raise Blocked("processed_frames_stale_or_unavailable")
        try:
            transform = self.buffer.lookup_transform(self.frame, self.base, rospy.Time(0))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            raise Blocked("base_tf_unavailable")
        if not fresh(transform.header.stamp, wall_time(), self.tf_age):
            raise Blocked("base_tf_stale")
        p = transform.transform.translation
        if not finite(p.x) or not finite(p.y):
            raise Blocked("base_tf_invalid")
        return msg, (p.x, p.y, yaw(transform.transform.rotation))

    def checkpoint(self):
        if rospy.is_shutdown():
            raise Blocked("shutdown")
        if wall_time() > self.deadline:
            raise Blocked("mission_timeout")

    def stop_confirmed(self):
        # Require a new interval of odometry after navigation releases the goal.
        with self.lock:
            self.stationary_since, self.stationary_count = None, 0
        deadline = wall_time()+self.stop_timeout
        while not rospy.is_shutdown() and wall_time() <= deadline:
            with self.lock:
                if (self.odom and fresh(self.odom[0], self.odom[1], self.sensor_age) and
                        self.stationary_count >= 3 and self.stationary_since is not None and
                        self.odom[1]-self.stationary_since >= 0.5):
                    return True
            time.sleep(0.05)
        return False

    def navigate(self, selection):
        x, y, theta, ax, ay = selection
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id, goal.target_pose.header.stamp = self.frame, rospy.Time.now()
        pose = goal.target_pose.pose
        pose.position.x, pose.position.y = x, y
        pose.orientation.z, pose.orientation.w = math.sin(theta/2), math.cos(theta/2)
        record = {"x": x, "y": y, "yaw": theta, "frontier": [ax, ay]}
        self.report["goals"].append(record)
        self.active = True
        self.client.send_goal(goal)
        rospy.loginfo("Sent move_base frontier goal (%.2f, %.2f)", x, y)
        end = wall_time()+self.goal_timeout
        while True:
            self.checkpoint()
            self.inputs()
            state = self.client.get_state()
            if state in TERMINAL:
                self.active = False
                record["action_status"] = state
                if state in (GoalStatus.PREEMPTED, GoalStatus.RECALLED):
                    raise Blocked("goal_preempted")
                if state == GoalStatus.SUCCEEDED:
                    _, actual = self.inputs()
                    if math.hypot(actual[0]-x, actual[1]-y) > 0.30:
                        raise Blocked("goal_arrival_pose_mismatch")
                break
            if state == GoalStatus.LOST or wall_time() >= end:
                raise Blocked("goal_lost_or_timed_out")
            time.sleep(0.10)
        self.attempted.append((ax, ay))
        if not self.stop_confirmed():
            raise Blocked("goal_stop_unverified")

    def explore(self):
        self.deadline = wall_time()+self.mission_timeout
        ready_by = min(self.deadline, wall_time()+self.startup_wait)
        if not bounded(lambda: self.client.wait_for_server(rospy.Duration(self.startup_wait)),
                       ready_by-wall_time(), "move_base_unavailable"):
            raise Blocked("move_base_unavailable")
        while True:
            self.checkpoint()
            try:
                self.inputs()
                break
            except Blocked:
                if wall_time() >= ready_by:
                    raise
                time.sleep(0.1)
        if not self.stop_confirmed():
            raise Blocked("startup_stop_unverified")
        last_stamp, closed_updates = None, 0
        while True:
            self.checkpoint()
            msg, start = self.inputs()
            stamp = msg.header.stamp.to_nsec()
            if stamp == last_stamp:
                time.sleep(0.1)
                continue
            if last_stamp is not None and stamp < last_stamp:
                raise Blocked("map_stamp_moved_backwards")
            last_stamp = stamp
            info = msg.info
            origin = info.origin.position.x, info.origin.position.y, yaw(info.origin.orientation)
            grid = Grid(info.width, info.height, info.resolution, origin, msg.data)
            decision, stats, goal = choose_frontier(grid, start, self.attempted, self.radius,
                                                     self.standoff, checkpoint=self.checkpoint, heading=start[2])
            self.report["last_geometry"] = stats
            self.report["last_map_stamp_ns"] = stamp
            self.checkpoint()
            current, actual = self.inputs()
            if current.header.stamp != msg.header.stamp or math.hypot(actual[0]-start[0], actual[1]-start[1]) > 0.10:
                closed_updates = 0
                continue
            if decision == "closed":
                if stats["free_area_m2"] < self.min_area:
                    raise Blocked("closed_area_below_minimum")
                closed_updates += 1
                if closed_updates >= 3:
                    self.report["navigation_complete"] = True
                    return
            elif decision == "goal":
                closed_updates = 0
                self.navigate(goal)
                # Require a map sampled after the end of this movement.
                last_stamp = self.inputs()[0].header.stamp.to_nsec()
            else:
                raise Blocked(decision)

    def verify_closure(self, current, position):
        stamp = current.header.stamp.to_nsec()
        if stamp == self.report["last_map_stamp_ns"]:
            return
        if stamp < self.report["last_map_stamp_ns"]:
            raise Blocked("map_stamp_moved_backwards")
        info = current.info
        origin = info.origin.position.x, info.origin.position.y, yaw(info.origin.orientation)
        grid = Grid(info.width, info.height, info.resolution, origin, current.data)
        decision, stats, _ = choose_frontier(grid, position, self.attempted, self.radius,
                                             self.standoff, checkpoint=self.checkpoint)
        if decision != 'closed' or stats["free_area_m2"] < self.min_area:
            self.report["navigation_complete"] = False
            raise Blocked("map_reopened_before_export")
        self.report.update(last_map_stamp_ns=stamp, last_geometry=stats)

    def verify_export(self, directory):
        """Bind the exported map to the closed geometry actually inspected."""
        with open(os.path.join(directory, 'targets.json'), 'r') as handle:
            exported = json.load(handle)
        stamp = exported['map_stamp_ns']
        if exported['frame_id'] != self.frame:
            raise Blocked("export_wrong_frame")
        if stamp != self.report["last_map_stamp_ns"]:
            # GMapping may send another revision between the final stop and RPC.
            current, position = self.inputs()
            if current.header.stamp.to_nsec() != stamp:
                raise Blocked("export_map_revision_unverified")
            self.verify_closure(current, position)

    def finish(self, reason):
        if self.active:
            self.cancel_own_goal()
            deadline = wall_time()+self.stop_timeout
            while not rospy.is_shutdown() and wall_time() < deadline:
                if self.client.get_state() in TERMINAL:
                    self.active = False
                    break
                time.sleep(0.05)
            self.report["cancel_confirmed"] = not self.active
        self.report["stop_confirmed"] = self.stop_confirmed()
        if reason is None and not self.report["stop_confirmed"]:
            reason = "terminal_stop_unverified"
        if reason is None:
            try:
                self.verify_closure(*self.inputs())
                save = rospy.ServiceProxy(self.save_service, Trigger)
                response = bounded(save, self.save_timeout, "save_annotated_map")
                if not response.success or not response.message:
                    raise Blocked("map_export_failed: "+response.message)
                self.report.update(bundle_saved=True, bundle_directory=response.message)
                self.inputs()
                self.verify_export(response.message)
            except (Blocked, rospy.ROSException, ValueError, IOError, KeyError) as error:
                reason = str(error)
        self.report["geometry_and_export_success"] = reason is None
        self.report["reason"] = reason or "mapped_stopped_and_saved"
        # Publish the final report atomically within the results filesystem.
        with tempfile.NamedTemporaryFile(mode='w', dir=self.dir, prefix='.mission-', delete=False) as handle:
            json.dump(self.report, handle, indent=2, allow_nan=False)
            handle.write('\n')
        path = os.path.join(self.dir, 'mission-'+os.path.basename(handle.name)[len('.mission-'):]+'.json')
        os.rename(handle.name, path)
        rospy.loginfo("Exploration %s. Mission report %s", self.report["reason"], path)


def main():
    rospy.init_node('limo_maze_explorer')
    if rospy.get_param('~autonomous', False) is not True:
        rospy.loginfo('Explorer idle. Enable autonomous explicitly to send navigation goals.')
        return
    explorer = Explorer()
    reason = None
    try:
        explorer.explore()
    except (Blocked, ValueError, rospy.ROSException) as error:
        reason = str(error)
    except Exception:
        reason = "unexpected_mission_error"
        raise
    finally:
        explorer.finish(reason)


if __name__ == '__main__':
    main()
