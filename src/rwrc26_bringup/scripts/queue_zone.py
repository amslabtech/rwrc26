#!/usr/bin/env python3
"""Drive inside the white-line queue sections: recorded headings and a gap, never overtake.

The stop_line_stop node (road_edge_stop.py with white_line queue_sections) turns
the queue mode on when the robot enters a section ([start node, stop line node]
in placenav.yaml) and off when the operator releases it at the white line. While
it is on, stop_line_stop forwards this node's command (~output, by default
/placenav_teb_bridge/queue_cmd_vel) instead of TEB's. This node drives forward,
turning toward the recorded heading of the current subgoal node (heading_align's
image heading), and stops behind whatever is in its lane. After stuck_time s
without moving forward it sets ~yield, so stop_line_stop passes TEB's command
(the normal navigation) again until the subgoal advances.
Parameters: config/queue_zone.yaml. See placenav/queue_zone.py for the method.
"""
import json
import math
import os
from pathlib import Path
import sys
import threading

# Multi-threaded BLAS spins against the rest of the navigation on a loaded PC: one gap measurement
# took 415 ms instead of 6 ms (12/02 robot test), so the gap went stale. Must be set before numpy.
for _name in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_name, '1')

import numpy as np  # noqa: E402
import rospy
import tf2_ros
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Float32, String


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rotation_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def cloud_xyz(message):
    """x, y, z float32 fields of a PointCloud2 as an (N, 3) array."""
    offsets = {f.name: f.offset for f in message.fields}
    if not {'x', 'y', 'z'} <= offsets.keys() or message.is_bigendian:
        raise ValueError('cloud needs little-endian x, y, z fields')
    count = message.width * message.height
    raw = np.frombuffer(message.data, dtype=np.uint8, count=count * message.point_step)
    raw = raw.reshape(count, message.point_step)
    return np.column_stack([raw[:, offsets[k]:offsets[k] + 4].copy().view(np.float32)[:, 0]
                            for k in ('x', 'y', 'z')]).astype(float)


def finite_or_none(value):
    return value if value is not None and math.isfinite(value) else None


class QueueZoneNode:
    def __init__(self):
        sys.path.insert(0, str(Path(rospy.get_param('~placenav_src', '/home/user/ws/src/PlaceNav/src'))))
        from placenav import queue_zone as qz
        self.qz = qz
        self.node_poses = qz.load_node_poses(Path(rospy.get_param('~topomap_path')))
        p = lambda name, default: rospy.get_param('~' + name, default)  # noqa: E731
        config = qz.QueueConfig(**{k: type(v)(p(k, v)) for k, v in vars(qz.QueueConfig()).items()})
        self.gap_config = qz.GapConfig(**{k: type(v)(p('gap/' + k, v)) for k, v in vars(qz.GapConfig()).items()})
        self.controller = qz.QueueZoneController(self.node_poses[:, 2], config)
        self.odom_frame = p('odom_frame', 'odom')
        self.base_frame = p('base_frame', 'base_link')
        self.localization_timeout = float(p('localization_timeout', 1.5))
        self.heading_max_age = float(p('heading_max_age', 15.0))  # s, for a measurement from before the section
        self.lock = threading.RLock()
        self.last_node_time = None
        self.speed = 0.              # measured forward speed (odometry), carried into the section
        self.image_heading = None    # (stamp, node, offset) of the latest image measurement
        self.gap_result = self.gap_time = None
        self.camera_pose = None
        self.last_tick = None
        self.last_reason = None
        self.yield_state = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.output = rospy.Publisher('~output', Twist, queue_size=1)
        self.yield_pub = rospy.Publisher('~yield', Bool, queue_size=1, latch=True)
        self.status_pub = rospy.Publisher('~status', String, queue_size=1)
        self.gap_pub = rospy.Publisher('~gap', Float32, queue_size=1)
        self.publish_yield(False)

        from placenav_viz_msgs.msg import HeadingAlign, LocalGoalPose, LocalizationDiagnostics
        active_topic = p('queue_active_topic', '/stop_line_stop/queue_active')
        rospy.Subscriber(active_topic, Bool, self.on_queue_active, queue_size=1)
        rospy.Subscriber(p('odom_topic', '/odom'), Odometry, self.on_odom, queue_size=1)
        rospy.Subscriber(p('localization_topic', '/toponav/localization_diagnostics'),
                         LocalizationDiagnostics, self.on_localization, queue_size=1)
        rospy.Subscriber(p('local_pose_topic', '/toponav/local_goal_pose'), LocalGoalPose,
                         self.on_goal_pose, queue_size=1)
        rospy.Subscriber(p('heading_align_topic', '/toponav/heading_align'), HeadingAlign,
                         self.on_heading, queue_size=1)
        rospy.Subscriber(p('cloud_topic', '/c2/depth/points'), PointCloud2, self.on_cloud,
                         queue_size=1, buff_size=2 ** 24)
        rospy.Timer(rospy.Duration(1. / float(p('rate', 15.0))), self.tick)
        rospy.loginfo('Queue zone: waiting for the queue mode on %s', active_topic)

    # ------------------------------------------------------------ inputs
    def on_queue_active(self, message):
        with self.lock:
            controller = self.controller
            if message.data and controller.state != 'ACTIVE':
                controller.activate(self.speed)
                heading = self.image_heading
                if heading is not None and rospy.get_time() - heading[0] <= self.heading_max_age:
                    controller.set_reference(heading[2], heading[1], 'image')
                self.last_tick = None
                rospy.loginfo('Queue section entered at subgoal %s (heading %s)', controller.subgoal,
                              controller.reference[3] if controller.reference else 'none yet')
            elif not message.data and controller.state == 'ACTIVE':
                controller.deactivate()
                self.publish_yield(False)
                self.publish_status(None)
                self.last_reason = None
                rospy.loginfo('Queue section left')

    def on_odom(self, message):
        self.speed = message.twist.twist.linear.x

    def on_localization(self, message):
        with self.lock:
            self.last_node_time = rospy.get_time()
            self.controller.update_node(int(message.subgoal_idx))

    def on_heading(self, message):
        """heading_align image measurement: dpsi = live - node heading at the image time."""
        if message.source != 'image' or not math.isfinite(message.dpsi) or not 0 <= message.node_idx < len(self.node_poses):
            return
        if message.header.frame_id != self.odom_frame:
            return
        with self.lock:
            offset = self.controller.heading_offset_from(message.robot.theta, message.node_idx, -message.dpsi)
            self.image_heading = (message.header.stamp.to_sec(), int(message.node_idx), offset)
            if self.controller.state == 'ACTIVE':
                self.controller.set_reference(offset, message.node_idx, 'image')

    def on_goal_pose(self, message):
        """Fallback heading: the local pose tracker's relative yaw of the subgoal."""
        if not message.odometry_continuous or not 0 <= message.subgoal_idx < len(self.node_poses):
            return
        with self.lock:
            if self.controller.state != 'ACTIVE' or self.controller.reference_valid():
                return
            try:
                t = self.tf_buffer.lookup_transform(self.odom_frame, message.header.frame_id or self.base_frame,
                                                    message.header.stamp, rospy.Duration(0.1)).transform
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                return
            relative = yaw_of(message.goal_pose.pose.orientation)
            if math.isfinite(relative):
                offset = self.controller.heading_offset_from(yaw_of(t.rotation), message.subgoal_idx, relative)
                self.controller.set_reference(offset, message.subgoal_idx, 'local_pose')

    def on_cloud(self, message):
        try:
            if self.camera_pose is None or self.camera_pose[0] != message.header.frame_id:
                t = self.tf_buffer.lookup_transform(self.base_frame, message.header.frame_id, rospy.Time(0),
                                                    rospy.Duration(0.2)).transform
                self.camera_pose = (message.header.frame_id, rotation_matrix(t.rotation),
                                    np.array([t.translation.x, t.translation.y, t.translation.z]))
            _, rotation, translation = self.camera_pose
            result = self.qz.measure_gap(cloud_xyz(message), rotation, translation, self.gap_config)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException,
                ValueError) as error:
            rospy.logwarn_throttle(5.0, 'Queue zone gap: %s', error)
            return
        with self.lock:
            if not math.isnan(result.gap):  # a failed frame keeps the last gap until gap_timeout
                self.gap_result, self.gap_time = result, message.header.stamp.to_sec()
        self.gap_pub.publish(Float32(data=result.gap))

    # ------------------------------------------------------------ control
    def publish_yield(self, value):
        if value != self.yield_state:
            self.yield_state = value
            self.yield_pub.publish(Bool(data=value))

    def robot_pose(self):
        t = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, rospy.Time(0),
                                            rospy.Duration(0.1)).transform
        return (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def tick(self, _event):
        with self.lock:
            controller = self.controller
            if controller.state != 'ACTIVE':
                return
            now = rospy.get_time()
            dt = 0. if self.last_tick is None else min(now - self.last_tick, 0.5)
            self.last_tick = now
            stale = self.last_node_time is None or now - self.last_node_time > self.localization_timeout
            try:
                robot = self.robot_pose()
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                robot = None
            gap_age = None if self.gap_time is None else now - self.gap_time
            if robot is None or stale:
                command = self.qz.Command(0., 0., 'NO_POSE' if robot is None else 'NO_LOCALIZATION')
                controller.last_v = 0.
            else:
                command = controller.step(robot, now, dt, self.gap_result, gap_age)
            if command is None:  # yielding: stop_line_stop passes TEB's command until the subgoal advances
                if self.last_reason != 'NORMAL_NAV':
                    rospy.loginfo('Queue section: still for %.0f s, normal navigation until subgoal %d',
                                  controller.config.stuck_time,
                                  controller.yield_from + controller.config.resume_after_nodes)
                self.last_reason = 'NORMAL_NAV'
                self.publish_yield(True)
                self.publish_status(self.qz.Command(float('nan'), float('nan'), 'NORMAL_NAV'), now)
                return
            if self.last_reason == 'NORMAL_NAV':
                rospy.loginfo('Queue section: subgoal advanced, queue mode again')
            self.publish_yield(False)
            twist = Twist()
            twist.linear.x, twist.angular.z = command.v, command.w
            self.output.publish(twist)
            if command.reason != self.last_reason:
                rospy.loginfo('Queue section: %s', command.reason)
            self.last_reason = command.reason
            self.publish_status(command, now)

    def publish_status(self, command, now=None):
        c, g = self.controller, self.gap_result
        ref = c.reference
        status = dict(state=c.state, reason=command.reason if command else None,
                      v=finite_or_none(command.v) if command else None,
                      w=finite_or_none(command.w) if command else None,
                      subgoal=c.subgoal,
                      heading_source=ref[3] if ref and c.reference_valid() else None,
                      heading_error_deg=finite_or_none(math.degrees(c.heading_error)) if command else None,
                      still_s=round(c.still_for(now), 1), yielding=c.yielding,
                      gap=None if g is None else finite_or_none(g.gap),
                      gap_status=None if g is None else g.status,
                      gap_age_s=None if self.gap_time is None or now is None else round(now - self.gap_time, 2),
                      depth_scale=None if g is None else finite_or_none(g.scale))
        self.status_pub.publish(String(data=json.dumps(status)))


def main():
    rospy.init_node('queue_zone')
    QueueZoneNode()
    rospy.spin()


if __name__ == '__main__':
    main()
