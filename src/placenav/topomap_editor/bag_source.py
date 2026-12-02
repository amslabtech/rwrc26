"""Read camera frames and odometry of one ROS1 bag.

`rosbag.Bag()` reads the index of every topic on open (about 1 min for a 50 GB bag). Instead, the
location of every image record (chunk position/size/compression + offset in the chunk) is taken
once from the bag index and cached with the frame table; later sessions read the records
directly (seek+read, lz4/bz2 chunks decompressed here) and never open the bag with rosbag.
"""
import bz2
from collections import defaultdict
import hashlib
import io
from pathlib import Path
import struct
import sys

import cv2
import numpy as np

from .frames import FrameTable, OdomCollector, OdomSample, build_frame_table, quaternion_yaw

CACHE_VERSION = 3   # 3: + location of the image records in the bag file
OP_MSG_DATA, OP_CONNECTION = 2, 7
COMPRESSION = {'none': 0, 'lz4': 1, 'bz2': 2}
IMAGE_TYPES = ('sensor_msgs/CompressedImage', 'sensor_msgs/Image')


def _record_op(header):
    i = 0
    while i < len(header):
        (n,) = struct.unpack_from('<I', header, i)
        name, _, value = header[i + 4:i + 4 + n].partition(b'=')
        if name == b'op':
            return value[0]
        i += 4 + n
    raise ValueError('bag record without op')


class BagSource:
    def __init__(self, bag_path, image_topic, odom_topic, odom_max_gap, cache_dir=None):
        self.path = Path(bag_path).resolve()
        self.image_topic, self.odom_topic = image_topic, odom_topic
        self.odom_max_gap = float(odom_max_gap)
        self._bag = None
        self._file = self.path.open('rb')
        self._chunk_key, self._chunk = None, None   # last decompressed chunk
        cache = Path(cache_dir) / self._cache_name() if cache_dir else None
        if cache is not None and cache.is_file():
            data = np.load(str(cache))
            self.table, self.odom_xy = FrameTable.from_arrays(data), data['odom_xy']
            self.locs, self.image_type = data['locs'], str(data['image_type'])
        else:
            self.table, self.odom_xy, self.locs = self._index()
            if cache is not None:
                try:
                    cache.parent.mkdir(parents=True, exist_ok=True)
                    tmp = cache.with_name(cache.name + '.tmp.npz')
                    np.savez(str(tmp), odom_xy=self.odom_xy, locs=self.locs,
                             image_type=np.array(self.image_type), **self.table.to_arrays())
                    tmp.replace(cache)
                except OSError as e:  # the index is still usable for this session
                    print('could not write the index cache: %s' % e, file=sys.stderr)
        if self._bag is not None:  # only needed to build the index
            self._bag.close()
            self._bag = None
        print('%d frames with odometry (%d images dropped)' % (len(self.table), self.table.dropped),
              file=sys.stderr, flush=True)

    def _cache_name(self):
        st = self.path.stat()
        key = '|'.join(map(str, (CACHE_VERSION, self.path, st.st_size, st.st_mtime_ns,
                                 self.image_topic, self.odom_topic, self.odom_max_gap)))
        return '%s_%s.npz' % (self.path.stem, hashlib.sha1(key.encode()).hexdigest()[:12])

    # ------------------------------------------------------------------ rosbag (first run only)
    def _rosbag(self):
        if self._bag is None:
            import rosbag  # noqa: PLC0415  (ROS only)
            print('reading the index of %s with rosbag (about 1 s per GB) ...' % self.path.name,
                  file=sys.stderr, flush=True)
            self._bag = rosbag.Bag(str(self.path))
        return self._bag

    @staticmethod
    def _entries(bag, topic):
        """[(receive time ns, (chunk data pos, chunk size, compression, offset in chunk))]."""
        out = []
        for conn in bag._connections.values():  # noqa: SLF001  rosbag has no public offset API
            if conn.topic != topic:
                continue
            for e in bag._connection_indexes[conn.id]:  # noqa: SLF001
                chunk = bag._chunk_headers[e.chunk_pos]  # noqa: SLF001
                if chunk.compression not in COMPRESSION:
                    raise ValueError('unsupported bag compression %s' % chunk.compression)
                out.append((e.time.to_nsec(), (chunk.data_pos, chunk.compressed_size,
                                               COMPRESSION[chunk.compression], e.offset)))
        out.sort()
        return out

    def _index(self):
        bag = self._rosbag()
        topics = bag.get_type_and_topic_info().topics
        for topic in (self.image_topic, self.odom_topic):
            if topic not in topics:
                raise ValueError('%s is not in %s (topics: %s)' % (topic, self.path.name,
                                                                   ', '.join(sorted(topics))))
        self.image_type = topics[self.image_topic].msg_type
        if self.image_type not in IMAGE_TYPES:
            raise ValueError('unsupported image type %s' % self.image_type)
        if topics[self.odom_topic].msg_type != 'nav_msgs/Odometry':
            raise ValueError('%s is not nav_msgs/Odometry' % self.odom_topic)
        img, odo = self._entries(bag, self.image_topic), self._entries(bag, self.odom_topic)
        print('indexing %d images and %d odometry messages (first time only) ...'
              % (len(img), len(odo)), file=sys.stderr, flush=True)
        # Read the needed records chunk by chunk in file order (each chunk decompressed once).
        data = {}
        wanted = defaultdict(list)
        for k, (_, loc) in enumerate(odo):
            wanted[loc[:3]].append(('o', k, loc[3]))
        for k, (_, loc) in enumerate(img):
            wanted[loc[:3]].append(('i', k, loc[3]))
        for n, chunk in enumerate(sorted(wanted)):
            for kind, k, offset in wanted[chunk]:
                data[kind, k] = self._message_data(chunk + (offset,), 12 if kind == 'i' else None)
            if n % 5000 == 0 and n:
                print('  chunk %d / %d ...' % (n, len(wanted)), file=sys.stderr, flush=True)
        from nav_msgs.msg import Odometry  # noqa: PLC0415
        odom = OdomCollector()
        for k in range(len(odo)):
            m = Odometry()
            m.deserialize(data['o', k])
            q, p = m.pose.pose.orientation, m.pose.pose.position
            odom.add(OdomSample(m.header.stamp.to_nsec(), (p.x, p.y, quaternion_yaw(q.x, q.y, q.z, q.w)),
                                m.header.frame_id, m.child_frame_id))
        first = odo[0][0] if odo else None
        images, locs = [], {}
        for k, (t, loc) in enumerate(img):
            if first is None or t < first:  # the builders ignore images before the first odometry
                continue
            secs, nsecs = struct.unpack_from('<II', data['i', k], 4)  # std_msgs/Header after seq
            stamp = secs * 1_000_000_000 + nsecs
            images.append((stamp, t))
            locs.setdefault(stamp, loc)
        table = build_frame_table(odom.samples, images, int(self.odom_max_gap * 1e9))
        odom_xy = np.array([s.pose[:2] for s in odom.samples], dtype=np.float64)
        return table, odom_xy, np.array([locs[int(s)] for s in table.stamps], dtype=np.int64)

    # ------------------------------------------------------------------ reading images
    def _message_data(self, loc, max_bytes=None):
        """Data of the message record at loc = (chunk data pos, chunk size, compression, offset)."""
        pos, size, comp, offset = (int(v) for v in loc)
        if comp == 0:  # uncompressed chunk: read only the record
            f = self._file
            f.seek(pos + offset)
        else:
            if self._chunk_key != (pos, size, comp):
                self._file.seek(pos)
                raw = self._file.read(size)
                if comp == 1:
                    import roslz4  # noqa: PLC0415  (ROS only)
                    raw = roslz4.decompress(raw)
                else:
                    raw = bz2.decompress(raw)
                self._chunk_key, self._chunk = (pos, size, comp), raw
            f = io.BytesIO(self._chunk)
            f.seek(offset)
        while True:
            (n,) = struct.unpack('<I', f.read(4))
            op = _record_op(f.read(n))
            (length,) = struct.unpack('<I', f.read(4))
            if op == OP_CONNECTION:
                f.seek(length, 1)
                continue
            if op != OP_MSG_DATA:
                raise ValueError('no message record at %s' % (loc,))
            return f.read(length if max_bytes is None else min(length, max_bytes))

    def load(self, frame):
        """The image message of a frame (I/O only; call from one thread)."""
        if self.image_type == 'sensor_msgs/CompressedImage':
            from sensor_msgs.msg import CompressedImage as Msg  # noqa: PLC0415
        else:
            from sensor_msgs.msg import Image as Msg  # noqa: PLC0415
        msg = Msg()
        msg.deserialize(self._message_data(self.locs[frame]))
        stamp = int(self.table.stamps[frame])
        if msg.header.stamp.to_nsec() != stamp:
            raise LookupError('image record has stamp %d, expected %d'
                              % (msg.header.stamp.to_nsec(), stamp))
        return msg

    @staticmethod
    def decode(msg, reduce=1):
        """BGR image as the builders decode it before cv2.imwrite (thread safe).

        reduce=2/4/8 decodes JPEG at reduced size (display only)."""
        if msg._type == 'sensor_msgs/CompressedImage':  # noqa: SLF001
            flag = {1: cv2.IMREAD_COLOR, 2: cv2.IMREAD_REDUCED_COLOR_2,
                    4: cv2.IMREAD_REDUCED_COLOR_4, 8: cv2.IMREAD_REDUCED_COLOR_8}[reduce]
            img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), flag)
        else:
            from cv_bridge import CvBridge  # noqa: PLC0415
            img = CvBridge().imgmsg_to_cv2(msg, desired_encoding='bgr8')
            if reduce > 1:
                img = cv2.resize(img, (img.shape[1] // reduce, img.shape[0] // reduce),
                                 interpolation=cv2.INTER_AREA)
        if img is None:
            raise ValueError('could not decode image at stamp %d' % msg.header.stamp.to_nsec())
        return img

    def read_image(self, frame):
        return self.decode(self.load(frame))

    def recorded_image_topic(self):
        # The live node subscribes to the raw topic; keep node_odometry.json comparable.
        suffix = '/compressed'
        topic = self.image_topic
        return topic[:-len(suffix)] if topic.endswith(suffix) else topic

    def close(self):
        self._file.close()
        if self._bag is not None:
            self._bag.close()
