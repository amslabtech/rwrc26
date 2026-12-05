#!/usr/bin/env python3
"""Interlock the final autonomous Twist stream on confirmed road edges."""
import json
import math
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger, TriggerResponse


class RoadEdgeStop:
    def __init__(self):
        self.lock = threading.RLock()
        self.last_observation = float("-inf")
        self.held = False
        self.observed_target = None
        self.detected = False
        self.held_target = None
        self.released_targets = set()
        self.timeout = float(rospy.get_param("~detection_timeout", 1.0))
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("detection_timeout must be positive and finite")
        self.approach = rospy.get_param("~approach", False)
        self.once = rospy.get_param("~once_per_target", False)
        map_name = rospy.get_param("~white_line_map", None)
        use_settings = rospy.get_param("~use_white_line_settings", map_name is not None)
        config = rospy.get_param("placenav_runner/white_line", {}) if use_settings else {}
        route = config if "queue_sections" in config or "stop_line_targets" in config else config.get(map_name, {})
        sections = rospy.get_param("~queue_sections", route.get("queue_sections", []) if map_name is not None else [])
        radius = rospy.get_param("~node_radius", config.get("stop_line_node_radius", 0))
        self.node_after = rospy.get_param("~node_after", config.get("stop_line_node_after", radius))
        if type(self.node_after) is not int or self.node_after < 0:
            raise ValueError("Stop-line node_after must be a nonnegative integer")
        # Passing a queue section's stop-line node (+ node_after) without a confirmed white line:
        # true (default) holds until released, as before; false does not stop and ends the section as a release would.
        self.hold_if_passed = rospy.get_param("~stop_line_hold_if_passed", config.get("stop_line_hold_if_passed", True))
        if type(self.hold_if_passed) is not bool:
            raise ValueError("stop_line_hold_if_passed must be true or false")
        self.stop_on_detection = rospy.get_param("~stop_line_stop_on_detection", config.get("stop_line_stop_on_detection", True))
        if type(self.stop_on_detection) is not bool:
            raise ValueError("stop_line_stop_on_detection must be true or false")
        self.queue_line_confirmed = False
        self.queue_target = None
        self.queue_yield = False  # queue_zone: let the planner's command through (stuck too long)
        self.last_queue_command = float("-inf")
        self.queue_sections = []
        self.queue_profiles = {}
        self.target_stop_on_detection = {}
        self.target_hold_if_passed = {}
        previous_end = -1
        for section in sections:
            options = section if isinstance(section, dict) else {}
            if options.keys() - {"nodes", "stop_line_stop_on_detection", "stop_line_hold_if_passed", "min_speed", "stop_gap"}:
                raise ValueError("Unknown queue section option")
            start, end = options["nodes"] if isinstance(section, dict) else section
            if (type(start) is not int or type(end) is not int or start < 0 or
                    start < previous_end or start > end or end <= previous_end):
                raise ValueError("queue_sections must be ordered and may share only an endpoint")
            on_detection = options.get("stop_line_stop_on_detection", self.stop_on_detection)
            on_pass = options.get("stop_line_hold_if_passed", self.hold_if_passed)
            if type(on_detection) is not bool or type(on_pass) is not bool:
                raise ValueError("Queue section stop options must be true or false")
            profile = {"nodes": [start, end]}
            for key in ("min_speed", "stop_gap"):
                if key in options:
                    value = options[key]
                    if (type(value) not in (int, float) or not math.isfinite(value)
                            or value < 0 or (key == "stop_gap" and value == 0)):
                        raise ValueError(f"Invalid {key} for queue section {start}-{end}")
                    profile[key] = value
            self.queue_profiles[end] = profile
            self.queue_sections.append((start, end))
            self.target_stop_on_detection[end] = on_detection
            self.target_hold_if_passed[end] = on_pass
            previous_end = end
        self.active_target = None
        advance = float(rospy.get_param("~white_line_advance_distance", config.get("white_line_advance_distance", 0.0)))
        if not math.isfinite(advance) or advance < 0:
            raise ValueError("white_line_advance_distance must be nonnegative and finite")
        self.white_line_advance = advance > 0
        self.approach = self.approach or self.white_line_advance
        if self.approach:
            self.speed = float(rospy.get_param("~approach_speed", 0.05))
            if self.white_line_advance:
                self.speed = float(rospy.get_param("~white_line_advance_speed", config.get("white_line_advance_speed", 0.05)))
            self.distance_limit = advance if self.white_line_advance else float(rospy.get_param("~approach_distance", 1.0))
            if not all(math.isfinite(x) and x > 0 for x in (self.speed, self.distance_limit)):
                raise ValueError("Invalid approach speed or distance")
            self.odom_stamp = self.image_stamp = float("-inf")
            self.last_command = self.odom_recv = float("-inf")
            self.position = self.frame = None
            self.distance = 0.
        self.output = rospy.Publisher("~output", Twist, queue_size=1)
        if self.queue_sections:
            self.queue_mode = rospy.Publisher("~queue_active", Bool, queue_size=1, latch=True)
            self.queue_mode.publish(False)
            self.queue_section = rospy.Publisher("~queue_section", String, queue_size=1, latch=True)
            self.queue_section.publish("null")
            rospy.Subscriber("/placenav_teb_bridge/queue_cmd_vel", Twist, self.queue_command, queue_size=1)
            rospy.Subscriber("~queue_yield", Bool, self.queue_yield_changed, queue_size=1)
        rospy.Subscriber("~input", Twist, self.command, queue_size=1)
        if self.approach:
            rospy.Subscriber("/odom" if self.white_line_advance else "~odom", Odometry, self.odometry, queue_size=1)
        if self.once or self.approach:
            rospy.Subscriber("/road_edge/gate_status", String, self.observe_target, queue_size=1)
        else:
            rospy.Subscriber("/road_edge/detected", Bool, self.observe, queue_size=1)
        release_mode = rospy.get_param("~release_mode", config.get("white_line_release_mode", "joy"))
        if release_mode == "joy":
            self.joy_pressed = False
            self.start_button = rospy.get_param("~joy_start_button", config.get("road_edge_joy_start_button", 1))
            if type(self.start_button) is not int or self.start_button < 0:
                raise ValueError("joy_start_button must be a nonnegative integer")
            rospy.Subscriber(rospy.get_param("~joy_topic", "/joy"), Joy, self.joy, queue_size=10)
        elif release_mode == "service":
            rospy.Service("~reset", Trigger, self.reset)
        else:
            raise ValueError("release_mode must be joy or service")
        rospy.on_shutdown(self.stop)

    def joy(self, msg):
        if len(msg.buttons) <= self.start_button:
            return
        with self.lock:
            pressed = bool(msg.buttons[self.start_button])
            rising = pressed and not self.joy_pressed
            self.joy_pressed = pressed
            if rising and self.held:
                result = self.reset(None)
                rospy.loginfo("Road edge Joy release: %s", result.message)

    def fresh(self):
        return time.monotonic() - self.last_observation < self.timeout

    def observe(self, msg):
        self.record_detection(msg.data, None)

    def observe_target(self, msg):
        # Use detection and target from the same image, including on window transitions.
        try:
            status = json.loads(msg.data)
            detected = status["detected"]
            target = status["target"]
            if type(detected) is not bool or (detected and type(target) is not int):
                raise ValueError("expected a detection flag and a target node")
        except (KeyError, TypeError, ValueError) as exc:
            rospy.logwarn_throttle(2.0, "Invalid road edge gate status: %s", exc)
            return
        if self.queue_sections:
            node = status.get("node")
            if type(node) is not int:
                return
            with self.lock:
                previous_target = self.queue_target
                if (self.queue_target is not None and node > self.queue_target + self.node_after
                        and not self.held and self.active_target is None):
                    if self.target_hold_if_passed[self.queue_target] and not self.queue_line_confirmed:
                        self.held_target = self.queue_target
                        self.held = True
                        self.output.publish(Twist())
                        rospy.logwarn("Passed stop-line node %s without confirmation; holding", self.queue_target)
                    else:
                        rospy.loginfo("Ending queue section at stop-line node %s", self.queue_target)
                        if self.once or not self.approach:
                            self.released_targets.add(self.queue_target)
                        self.queue_target = None
                if self.queue_target is None:
                    for start, end in self.queue_sections:
                        if start <= node <= end and end not in self.released_targets:
                            self.queue_line_confirmed = False
                            self.queue_target = end
                            break
                in_queue = self.queue_target is not None
                if self.queue_target != previous_target:
                    self.queue_section.publish(json.dumps(self.queue_profiles.get(self.queue_target)))
                if in_queue != (previous_target is not None):
                    self.queue_yield = False
                    if in_queue:
                        self.output.publish(Twist())
                        self.last_queue_command = float("-inf")
                    self.queue_mode.publish(in_queue)
                if detected and target == self.queue_target:
                    self.queue_line_confirmed = True
                if self.white_line_advance:
                    self.update_approach(status, detected, target)
                else:
                    self.record_detection(detected, target)
            return
        if self.approach:
            with self.lock:
                self.update_approach(status, detected, target)
        else:
            self.record_detection(detected, target)

    def latch(self, reason):
        self.held_target = self.active_target
        self.active_target = None
        self.held = True
        self.output.publish(Twist())
        rospy.loginfo("Road edge stop: %s (target %s)", reason, self.held_target)

    def recent(self, stamp):
        # A replayed sensor callback can arrive one /clock tick ahead.
        return -0.02 <= rospy.Time.now().to_sec() - stamp <= self.timeout

    def odometry(self, msg):
        pos = msg.pose.pose.position
        xy = (pos.x, pos.y)
        stamp = msg.header.stamp.to_sec()
        frame = (msg.header.frame_id, msg.child_frame_id)
        with self.lock:
            if not all(math.isfinite(x) for x in xy) or not self.recent(stamp) or stamp <= self.odom_stamp:
                self.position = None
                if self.active_target is not None:
                    self.latch("invalid odometry")
                return
            if self.active_target is not None:
                if frame != self.frame or stamp - self.odom_stamp > self.timeout:
                    self.latch("odometry discontinuity")
                else:
                    self.distance += math.hypot(xy[0]-self.position[0], xy[1]-self.position[1])
                    if self.distance >= self.distance_limit:
                        self.latch("distance limit")
            self.position, self.frame, self.odom_stamp = xy, frame, stamp
            self.odom_recv = time.monotonic()

    def update_approach(self, status, detected, target):
        now = time.monotonic()
        self.observed_target = target
        self.detected = (detected and target not in self.released_targets
                         and self.target_stop_on_detection.get(target, self.stop_on_detection))
        if self.active_target is not None and not self.fresh():
            self.latch("observation timeout")
        self.last_observation = now
        if self.held or (self.active_target is None and not self.detected):
            return
        starting = self.active_target is None
        if starting:
            self.active_target = target
            self.distance = 0.
        stamp = status.get("image_stamp")
        if (type(stamp) not in (float, int) or not math.isfinite(stamp)
                or not self.recent(stamp) or stamp <= self.image_stamp
                or (not starting and stamp - self.image_stamp > self.timeout)):
            self.latch("invalid or stale image")
            return
        self.image_stamp = stamp
        if starting and not self.white_line_advance and status.get("measured") is not True:
            self.latch("no measured edge at approach start")
        elif self.position is None or not self.recent(self.odom_stamp) or now-self.odom_recv > self.timeout:
            self.latch("odometry unavailable")
        elif starting:
            if self.white_line_advance:
                rospy.loginfo("White line %s confirmed; advancing up to %.2f m", target, self.distance_limit)
            self.output.publish(Twist())  # Cancel the previous unrestricted command immediately.

    def record_detection(self, detected, target):
        with self.lock:
            self.last_observation = time.monotonic()
            self.observed_target = target
            self.detected = (detected and target not in self.released_targets
                             and self.target_stop_on_detection.get(target, self.stop_on_detection))
            if self.detected:
                if not self.held:
                    self.held_target = target
                self.held = True
                self.output.publish(Twist())

    def queue_yield_changed(self, msg):
        with self.lock:
            if self.queue_target is not None and msg.data != self.queue_yield:
                self.queue_yield = msg.data
                rospy.loginfo("Queue section %s: %s", self.queue_target,
                              "planner command passes (queue yield)" if msg.data else "queue command again")

    def queue_command(self, msg):
        with self.lock:
            if self.queue_target is not None and not self.queue_yield:
                self.last_queue_command = time.monotonic()
                self.forward_command(msg)

    def command(self, msg):
        with self.lock:
            if self.queue_target is not None and not self.queue_yield:
                return
            self.forward_command(msg)

    def forward_command(self, msg):
        self.last_command = time.monotonic()
        if self.active_target is not None:
            if (not self.fresh() or not self.recent(self.image_stamp) or not self.recent(self.odom_stamp)
                    or time.monotonic() - self.odom_recv > self.timeout):
                self.latch("stale approach input")
                return
            limited = Twist()
            if math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z) and msg.linear.x > 0:
                scale = min(1., self.speed / msg.linear.x)
                limited.linear.x = msg.linear.x * scale
                limited.angular.z = msg.angular.z * scale
            self.output.publish(limited)
        else:
            self.output.publish(msg if self.fresh() and not self.held else Twist())

    def reset(self, _request):
        with self.lock:
            if not self.fresh():
                return TriggerResponse(False, "Await a fresh observation")
            if self.detected and (self.held_target is None or self.observed_target != self.held_target):
                return TriggerResponse(False, "Current detection is not the held target")
            if self.active_target is not None:
                return TriggerResponse(False, "Approach in progress")
            if self.approach and not self.once and self.detected:
                return TriggerResponse(False, "Wait until detection clears")
            if self.held_target is not None:
                if self.once or not self.approach:
                    self.released_targets.add(self.held_target)
                if self.queue_target == self.held_target:
                    self.queue_target = None
                    self.queue_yield = False
                    self.queue_mode.publish(False)
                    self.queue_section.publish("null")
                self.held_target = None
            self.held = False
            return TriggerResponse(True, "Released; awaiting next planner command")

    def stop(self):
        with self.lock:
            self.held = True
            self.output.publish(Twist())

    def run(self):
        while not rospy.is_shutdown():
            with self.lock:
                if self.active_target is not None and (
                        not self.fresh() or not self.recent(self.odom_stamp)
                        or not self.recent(self.image_stamp) or time.monotonic() - self.odom_recv > self.timeout
                        or time.monotonic() - self.last_command > self.timeout):
                    self.latch("approach input timeout")
                queue_stale = (self.queue_target is not None and not self.queue_yield and
                               time.monotonic() - self.last_queue_command > self.timeout)
                if self.held or not self.fresh() or queue_stale:
                    self.output.publish(Twist())
            time.sleep(0.1)


if __name__ == "__main__":
    rospy.init_node("road_edge_stop")
    RoadEdgeStop().run()
