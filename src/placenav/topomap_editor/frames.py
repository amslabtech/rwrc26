"""Table of the bag's camera frames that have an odometry pose (ROS independent)."""
from bisect import bisect_left
from dataclasses import dataclass
import math

import numpy as np

from placenav.topomap_odometry import OdomSample, interpolate_odometry


def quaternion_yaw(x, y, z, w):
    # Same formula as tools/topomap_odometry_from_bag.py
    return math.atan2(2 * (w * z + x * y), w * w + x * x - y * y - z * z)


@dataclass
class FrameTable:
    """Frames in bag order; header stamps are strictly increasing."""
    stamps: np.ndarray        # int64 image header stamp [ns]
    bag_times: np.ndarray     # int64 bag receive time [ns], used to read the image back
    poses: np.ndarray         # (N, 3) float64 x, y, yaw at the image stamp
    odom_before: np.ndarray   # int64 bracketing odometry stamps [ns]
    odom_after: np.ndarray
    frame_id: str
    child_frame_id: str
    dropped: int = 0          # images without odometry or with non-increasing stamps

    def __len__(self):
        return len(self.stamps)

    def index_of_stamp(self, stamp_ns):
        i = int(np.searchsorted(self.stamps, stamp_ns))
        if i < len(self.stamps) and int(self.stamps[i]) == stamp_ns:
            return i
        return None

    def nearest_time(self, stamp_ns):
        i = int(np.searchsorted(self.stamps, stamp_ns))
        if i == 0:
            return 0
        if i == len(self.stamps):
            return len(self.stamps) - 1
        return i if self.stamps[i] - stamp_ns < stamp_ns - self.stamps[i - 1] else i - 1

    def pose(self, i):
        return tuple(float(v) for v in self.poses[i])

    def to_arrays(self):
        return {'stamps': self.stamps, 'bag_times': self.bag_times, 'poses': self.poses,
                'odom_before': self.odom_before, 'odom_after': self.odom_after,
                'frame_ids': np.array([self.frame_id, self.child_frame_id]),
                'dropped': np.array(self.dropped)}

    @classmethod
    def from_arrays(cls, a):
        return cls(a['stamps'].astype(np.int64), a['bag_times'].astype(np.int64),
                   a['poses'].astype(np.float64), a['odom_before'].astype(np.int64),
                   a['odom_after'].astype(np.int64), str(a['frame_ids'][0]),
                   str(a['frame_ids'][1]), int(a['dropped']))


class OdomCollector:
    """Odometry stream rules of tools/topomap_odometry_from_bag.py."""

    def __init__(self):
        self.samples = []

    def add(self, sample):
        if self.samples and sample.stamp_ns < self.samples[-1].stamp_ns:
            raise ValueError('odometry time moved backwards at %d ns' % sample.stamp_ns)
        if self.samples and sample.stamp_ns == self.samples[-1].stamp_ns:
            self.samples.pop()
        self.samples.append(sample)


def build_frame_table(odom_samples, images, max_gap_ns):
    """images: [(header_stamp_ns, bag_time_ns)] in bag order, received after the first odometry.

    The pose of every image is interpolate_odometry() at its header stamp, exactly as the live
    create_topomap.py and the offline builder do it. Images that cannot be placed are dropped.
    """
    stamps = [s.stamp_ns for s in odom_samples]
    rows, dropped, last = [], 0, None
    for stamp, bag_time in images:
        i = bisect_left(stamps, stamp)
        # A two-sample window gives the same answer as passing the whole stream.
        match = interpolate_odometry(odom_samples[max(0, i - 1):i + 1], stamp, max_gap_ns)
        if match is None or (last is not None and stamp <= last):
            dropped += 1
            continue
        sample, before, after = match
        rows.append((stamp, bag_time, sample.pose, before, after, sample.frame_id,
                     sample.child_frame_id))
        last = stamp
    if not rows:
        raise ValueError('no image of the bag could be placed on the odometry')
    frames = {(r[5], r[6]) for r in rows}
    if len(frames) != 1:
        raise ValueError('odometry frames change inside the bag: %s' % sorted(frames))
    return FrameTable(
        np.array([r[0] for r in rows], dtype=np.int64),
        np.array([r[1] for r in rows], dtype=np.int64),
        np.array([r[2] for r in rows], dtype=np.float64),
        np.array([r[3] for r in rows], dtype=np.int64),
        np.array([r[4] for r in rows], dtype=np.int64),
        rows[0][5], rows[0][6], dropped)


__all__ = ['FrameTable', 'OdomCollector', 'OdomSample', 'build_frame_table', 'quaternion_yaw']
