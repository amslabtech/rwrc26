"""Read camera frames and odometry of one ROS1 bag (needs the ROS python `rosbag`)."""
import hashlib
from pathlib import Path
import struct
import sys

import cv2
import numpy as np

from .frames import FrameTable, OdomCollector, OdomSample, build_frame_table, quaternion_yaw

CACHE_VERSION = 1


class BagSource:
    def __init__(self, bag_path, image_topic, odom_topic, odom_max_gap, cache_dir=None):
        import rosbag  # noqa: PLC0415  (ROS only)
        self.path = Path(bag_path).resolve()
        self.image_topic, self.odom_topic = image_topic, odom_topic
        self.odom_max_gap = float(odom_max_gap)
        print('opening %s ...' % self.path, file=sys.stderr, flush=True)
        self.bag = rosbag.Bag(str(self.path))
        topics = self.bag.get_type_and_topic_info().topics
        for topic in (image_topic, odom_topic):
            if topic not in topics:
                raise ValueError('%s is not in %s (topics: %s)' % (topic, self.path.name,
                                                                   ', '.join(sorted(topics))))
        self.image_type = topics[image_topic].msg_type
        if self.image_type not in ('sensor_msgs/CompressedImage', 'sensor_msgs/Image'):
            raise ValueError('unsupported image type %s' % self.image_type)
        cache = Path(cache_dir) / self._cache_name() if cache_dir else None
        if cache is not None and cache.is_file():
            data = np.load(str(cache))
            self.table, self.odom_xy = FrameTable.from_arrays(data), data['odom_xy']
        else:
            self.table, self.odom_xy = self._index()
            if cache is not None:
                cache.parent.mkdir(parents=True, exist_ok=True)
                tmp = cache.with_name(cache.name + '.tmp.npz')
                np.savez(str(tmp), odom_xy=self.odom_xy, **self.table.to_arrays())
                tmp.replace(cache)
        print('%d frames with odometry (%d images dropped)' % (len(self.table), self.table.dropped),
              file=sys.stderr, flush=True)

    def _cache_name(self):
        st = self.path.stat()
        key = '|'.join(map(str, (CACHE_VERSION, self.path, st.st_size, st.st_mtime_ns,
                                 self.image_topic, self.odom_topic, self.odom_max_gap)))
        return '%s_%s.npz' % (self.path.stem, hashlib.sha1(key.encode()).hexdigest()[:12])

    def _index(self):
        print('indexing %s (first time only) ...' % self.path.name, file=sys.stderr, flush=True)
        odom, images = OdomCollector(), []
        for topic, raw, t in self.bag.read_messages(topics=[self.image_topic, self.odom_topic],
                                                     raw=True):
            data, pytype = raw[1], raw[4]
            if topic == self.odom_topic:
                m = pytype()
                m.deserialize(data)
                q, p = m.pose.pose.orientation, m.pose.pose.position
                odom.add(OdomSample(m.header.stamp.to_nsec(),
                                    (p.x, p.y, quaternion_yaw(q.x, q.y, q.z, q.w)),
                                    m.header.frame_id, m.child_frame_id))
            elif odom.samples:  # the builders ignore images received before the first odometry
                secs, nsecs = struct.unpack_from('<II', data, 4)  # std_msgs/Header after seq
                images.append((secs * 1_000_000_000 + nsecs, t.to_nsec()))
                if len(images) % 5000 == 0:
                    print('  %d images ...' % len(images), file=sys.stderr, flush=True)
        table = build_frame_table(odom.samples, images, int(self.odom_max_gap * 1e9))
        odom_xy = np.array([s.pose[:2] for s in odom.samples], dtype=np.float64)
        return table, odom_xy

    def read_image(self, frame):
        """BGR image of a frame, decoded as the builders do before cv2.imwrite."""
        import genpy  # noqa: PLC0415
        t, stamp = int(self.table.bag_times[frame]), int(self.table.stamps[frame])
        when = genpy.Time(t // 1_000_000_000, t % 1_000_000_000)
        for _, msg, _ in self.bag.read_messages(topics=[self.image_topic], start_time=when,
                                                end_time=when):
            if msg.header.stamp.to_nsec() != stamp:
                continue
            if self.image_type == 'sensor_msgs/CompressedImage':
                img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            else:
                from cv_bridge import CvBridge  # noqa: PLC0415
                img = CvBridge().imgmsg_to_cv2(msg, desired_encoding='bgr8')
            if img is None:
                raise ValueError('could not decode image at stamp %d' % stamp)
            return img
        raise LookupError('image with stamp %d not found at bag time %d' % (stamp, t))

    def recorded_image_topic(self):
        # The live node subscribes to the raw topic; keep node_odometry.json comparable.
        suffix = '/compressed'
        topic = self.image_topic
        return topic[:-len(suffix)] if topic.endswith(suffix) else topic

    def close(self):
        self.bag.close()
