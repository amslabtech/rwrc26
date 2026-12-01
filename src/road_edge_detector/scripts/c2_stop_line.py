#!/usr/bin/env python3
"""Detect thin transverse white markings in the forward C2 view."""
import json

import cv2
import numpy as np
import rospy
from placenav_viz_msgs.msg import LocalizationDiagnostics
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String


def stripe_row(image, near, min_width):
    # Use one working resolution so pixel thresholds also apply to larger C2 frames.
    frame = cv2.resize(image, (640, 413), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    # Average pavement texture before checking brightness on both sides of a stripe.
    value = cv2.blur(hsv[:, :, 2], (7, 3)).astype(np.int16)
    middle = value[8:-8]
    contrast = middle - np.maximum(value[:-16], value[16:])
    mask = np.uint8((contrast >= 13) & (middle >= 85) & (hsv[8:-8, :, 1] <= 100)) * 255
    top = int(413 * 0.58)
    lines = cv2.HoughLinesP(mask[top:], 1, np.pi / 180, 38,
                            minLineLength=int(640 * min_width), maxLineGap=18)
    rows = []
    if lines is not None:
        for x1, y1, x2, y2 in lines[:, 0]:
            dx = x2 - x1
            if dx <= 0 or abs(y2 - y1) > 0.32 * dx or x1 > 370 or x2 < 270:
                continue
            center_y = y1 + (320 - x1) * (y2 - y1) / dx
            rows.append((center_y + top + 8) / 413)
    close = [row for row in rows if row >= near]
    if close:
        return max(close)

    # Look for a thin transverse stripe before it reaches the near row.
    # On the C2 view its centre can be only a few pixels brighter than the
    # adjacent asphalt. Compare both sides at short range to reject shadows.
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    gray = cv2.blur(gray, (9, 1)).astype(np.int16)
    columns = np.arange(320 - int(320 * min_width), 321 + int(320 * min_width), 2)
    first = max(5, int((near - 0.09) * 413))
    last = min(gray.shape[0] - 5, int(near * 413) + 1)
    centers = np.arange(first, last)
    early = []
    for slope in (-0.08, -0.04, 0., 0.04, 0.08):
        ys = centers[:, None] + np.rint((columns - 320) * slope).astype(int)
        ys = np.clip(ys, 4, gray.shape[0] - 5)
        peak = gray[ys, columns]
        baseline = np.maximum(gray[ys - 4, columns], gray[ys + 4, columns])
        bright = (peak - baseline >= 17) & (hsv[ys, columns, 1] < 90)
        matches = centers[np.mean(bright, axis=1) >= 0.60]
        if matches.size:
            early.append(matches[-1] / 413)
    return max(early, default=None)


class Detector:
    def __init__(self):
        self.targets = rospy.get_param("~targets", [])
        if not self.targets or any(type(n) is not int or n < 0 for n in self.targets):
            raise ValueError("Set targets to a list of stop-line node numbers from the active map")
        self.radius = rospy.get_param("~node_radius", 2)
        self.near = rospy.get_param("~near_row", 0.82)
        self.width = rospy.get_param("~min_width", 0.20)
        if type(self.radius) is not int or self.radius < 0 or not 0.58 <= self.near < 1 or not 0 < self.width <= 1:
            raise ValueError("Invalid stop-line search window or image thresholds")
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
        nearest = min(self.targets, key=lambda n: abs(n - loc[1]))
        target = nearest if abs(nearest - loc[1]) <= self.radius else None
        row = None
        if target is not None:
            if not msg.data:
                self.count = 0
                return
            frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                self.count = 0
                return
            row = stripe_row(frame, self.near, self.width)
        continuous = (target == self.target and self.last_stamp is not None
                      and stamp - self.last_stamp <= 0.35 and self.row is not None
                      and row is not None and abs(row - self.row) <= 0.06)
        self.count = self.count + 1 if continuous else int(row is not None)
        self.last_stamp, self.target, self.row = stamp, target, row
        self.pub.publish(json.dumps(dict(image_stamp=stamp, target=target, row=row, detected=self.count >= 3)))


if __name__ == "__main__":
    rospy.init_node("c2_stop_line")
    Detector()
    rospy.spin()
