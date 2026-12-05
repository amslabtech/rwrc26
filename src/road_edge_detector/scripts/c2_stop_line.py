#!/usr/bin/env python3
"""Detect thin transverse white markings in the forward C2 view."""
import json

import cv2
import numpy as np
import rospy
from placenav_viz_msgs.msg import LocalizationDiagnostics
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String


def stripe_row(image, near, min_width, max_saturation=80):
    """Find long, thin white tape with similar pavement on both sides.

    max_saturation: HSV saturation limit for paint. Under the warm indoor night
    lighting (dkan 12/02) the white tape measured 60-68 against a floor of ~98,
    so the former fixed limit of 60 rejected it.
    """
    frame = cv2.resize(image, (960, 620), interpolation=cv2.INTER_AREA)
    height, width = frame.shape[:2]
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).astype(np.int16)
    top = int((near - 0.09) * height)
    # Pixel pairs span the narrow tape in the forward camera view. A curb or
    # shadow boundary generally has a bright side instead of a bright centre.
    gap = 5
    rows = gray[top:height-gap]
    contrast = rows - np.maximum(gray[top-gap:height-2*gap], gray[top+gap:])
    hsv = cv2.cvtColor(frame[top:height-gap], cv2.COLOR_BGR2HSV)
    paint = (contrast >= 25) & (rows >= 130) & (hsv[:, :, 1] <= max_saturation)
    lines = cv2.HoughLinesP(paint.astype(np.uint8), 1, np.pi / 360, 45,
                            minLineLength=max(120, int(width * min_width)), maxLineGap=12)
    if lines is None:
        return None
    candidates = []
    for x1, y1, x2, y2 in lines[:, 0]:
        dx = x2 - x1
        if dx <= 0 or abs(y2 - y1) > 0.34 * dx or x1 > width * 0.62 or x2 < width * 0.45:
            continue
        xs = np.arange(x1, x2 + 1, 2)
        ys = np.rint(y1 + (xs - x1) * (y2 - y1) / dx).astype(int)
        # Require paint along the measured segment, including both ends, so
        # aligned paving joints cannot accumulate votes across empty gaps.
        support = paint[ys, xs]
        if min(part.mean() for part in np.array_split(support, 3)) < 0.52:
            continue
        ys += top
        if ys.min() < 12 or ys.max() + 12 >= height:
            continue
        above = np.median(frame[ys - 12, xs], axis=0)
        below = np.median(frame[ys + 12, xs], axis=0)
        if np.max(np.abs(above - below)) > 30:
            continue
        candidates.append(float(np.median(ys)) / height)
    return max(candidates, default=None)


class Detector:
    def __init__(self):
        map_name = rospy.get_param("~white_line_map", None)
        config = rospy.get_param("placenav_runner/white_line", {})
        route = config.get(map_name, {})
        if map_name is not None and ("queue_sections" in config or "stop_line_targets" in config):
            route = config
        standalone = rospy.get_param("~stop_line_targets", rospy.get_param("~targets", route.get("stop_line_targets", [])))
        sections = rospy.get_param("~queue_sections", route.get("queue_sections", []))
        ranges = (section["nodes"] if isinstance(section, dict) else section for section in sections)
        self.targets = standalone + [end for start, end in ranges]
        if not self.targets or any(type(n) is not int or n < 0 for n in self.targets):
            raise ValueError(f"Configure queue_sections or stop_line_targets for map {map_name!r}")
        self.targets = list(dict.fromkeys(self.targets))
        self.radius = rospy.get_param("~node_radius", config.get("stop_line_node_radius", 0))
        self.near = rospy.get_param("~near_row", route.get("near_row", 0.82))
        self.width = rospy.get_param("~min_width", route.get("min_width", 0.20))
        self.max_saturation = rospy.get_param("~max_saturation", route.get("max_saturation", 80))
        if not 0 < self.max_saturation <= 255:
            raise ValueError("max_saturation must be in (0, 255]")
        if type(self.radius) is not int or self.radius < 0 or not 0.58 <= self.near < 1 or not 0 < self.width <= 1:
            raise ValueError("Invalid stop-line search window or image thresholds")
        self.before = rospy.get_param("~node_before", config.get("stop_line_node_before", self.radius))
        self.after = rospy.get_param("~node_after", config.get("stop_line_node_after", self.radius))
        if any(type(v) is not int or v < 0 for v in (self.before, self.after)):
            raise ValueError("Stop-line node margins must be nonnegative integers")
        self.location = None
        self.last_stamp = self.row = self.target = None
        self.count = 0
        self.pub = rospy.Publisher("/stop_line/gate_status", String, queue_size=1)
        rospy.Subscriber("/toponav/localization_diagnostics", LocalizationDiagnostics, self.locate, queue_size=1)
        rospy.Subscriber("~image", CompressedImage, self.image, queue_size=1, buff_size=2**22)

    def locate(self, msg):
        self.location = (msg.query_timestamp.to_sec(), msg.current_node_idx)

    def image(self, msg):
        stamp = msg.header.stamp.to_sec()
        loc = self.location
        if (not loc or not -0.02 <= rospy.Time.now().to_sec() - stamp <= 0.8
                or abs(stamp - loc[0]) > 3):
            self.count = 0
            return  # Interlock times out when observations are unavailable.
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return
        node = loc[1]
        eligible = (target for target in self.targets if target - self.before <= node <= target + self.after)
        target = min(eligible, key=lambda target: abs(target - node), default=None)
        row = None
        if target is not None:
            if not msg.data:
                self.count = 0
                return
            frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                self.count = 0
                return
            row = stripe_row(frame, self.near, self.width, self.max_saturation)
        continuous = (target == self.target and self.last_stamp is not None
                      and stamp - self.last_stamp <= 0.35 and self.row is not None
                      and row is not None and abs(row - self.row) <= 0.06)
        self.count = self.count + 1 if continuous else int(row is not None)
        self.last_stamp, self.target, self.row = stamp, target, row
        self.pub.publish(json.dumps(dict(image_stamp=stamp, node=loc[1], target=target, row=row, detected=self.count >= 3)))


if __name__ == "__main__":
    rospy.init_node("c2_stop_line")
    Detector()
    rospy.spin()
