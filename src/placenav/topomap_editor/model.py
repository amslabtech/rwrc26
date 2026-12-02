"""Editable topomap: an ordered list of bag frames with undo/redo (ROS and GUI independent)."""
from dataclasses import dataclass
import math

import numpy as np

from placenav.topomap_odometry import relative_pose


@dataclass(frozen=True)
class SamplingParams:
    straight_distance: float = 3.5
    turn_distance: float = 0.15
    yaw_threshold: float = 0.2618
    min_distance: float = 0.10
    odom_max_gap: float = 0.2
    max_node_distance: float = None  # default 2 * straight_distance, as create_topomap.py

    def max_gap(self):
        return (self.max_node_distance if self.max_node_distance is not None
                else 2 * self.straight_distance)

    def as_json(self):
        # Same keys and order as create_topomap.py writes in node_odometry.json "sampling".
        return {'mode': 'adaptive', 'straight_distance': self.straight_distance,
                'turn_distance': self.turn_distance, 'yaw_threshold': self.yaw_threshold,
                'min_distance': self.min_distance, 'odom_max_gap': self.odom_max_gap,
                'max_node_distance': self.max_gap()}


def adaptive_sample(poses, p):
    """Frame indices kept by the adaptive rule of create_topomap.py (every frame evaluated).

    Unlike the builders, an edge longer than max_node_distance does not abort; it is reported
    by MapModel.warnings() so that it can be fixed in the editor.
    """
    kept, last = [], None
    for i in range(len(poses)):
        pose = poses[i]
        if last is not None:
            d = relative_pose(last, pose)
            dist, dyaw = math.hypot(d[0], d[1]), abs(d[2])
            threshold = p.turn_distance if dyaw >= p.yaw_threshold else p.straight_distance
            if not (dist >= p.min_distance and (dist >= threshold or dyaw >= p.yaw_threshold)):
                continue
        kept.append(i)
        last = pose
    return kept


def ros_stamp(ns):
    ns = int(ns)
    return {'secs': ns // 1_000_000_000, 'nsecs': ns % 1_000_000_000}


def stamp_ns(s):
    return int(s['secs']) * 1_000_000_000 + int(s['nsecs'])


class EditError(ValueError):
    pass


class MapModel:
    """nodes: list of (uid, frame). A uid survives moves, so a moved node keeps its old id."""

    def __init__(self, table):
        self.table = table
        self.nodes = []
        self.disk = {}           # uid -> (id in the saved map, frame at save, node record)
        self.saved_nodes = ()
        self.undo_stack, self.redo_stack = [], []
        self.ops = []            # operations since the last save (for edit_log.json)
        self._uid = 0

    # ---- state -------------------------------------------------------------
    def _new_uid(self):
        self._uid += 1
        return self._uid

    @property
    def frames(self):
        return [f for _, f in self.nodes]

    @property
    def dirty(self):
        return tuple(self.nodes) != self.saved_nodes

    def __len__(self):
        return len(self.nodes)

    def load(self, frames, records):
        """Nodes of a map on disk; records are its node_odometry.json nodes."""
        self.nodes = [(self._new_uid(), f) for f in frames]
        self.mark_saved(records)
        self.undo_stack.clear()
        self.redo_stack.clear()

    def mark_saved(self, records):
        self.disk = {uid: (k, f, records[k]) for k, (uid, f) in enumerate(self.nodes)}
        self.saved_nodes = tuple(self.nodes)
        self.ops = []

    def snapshot(self):
        """Serializable state: (stamp, id in the saved map or None) per node."""
        out = []
        for uid, f in self.nodes:
            origin = self.disk[uid][0] if uid in self.disk else None
            out.append((int(self.table.stamps[f]), origin))
        return out

    def restore(self, snapshot):
        by_origin = {k: uid for uid, (k, _, _) in self.disk.items()}
        nodes = []
        for stamp, origin in snapshot:
            f = self.table.index_of_stamp(stamp)
            if f is None:
                raise EditError('autosaved frame %d is not in the bag' % stamp)
            uid = by_origin.get(origin) if origin is not None else None
            nodes.append((uid if uid is not None else self._new_uid(), f))
        if [f for _, f in nodes] != sorted({f for _, f in nodes}):
            raise EditError('autosaved nodes are not in frame order')
        self._apply(nodes, {'op': 'restore_autosave', 'nodes': len(nodes)})

    # ---- editing -----------------------------------------------------------
    def _apply(self, nodes, op):
        self.undo_stack.append((list(self.nodes), len(self.ops)))
        self.redo_stack.clear()
        self.nodes = nodes
        self.ops.append(op)

    def generate(self, params):
        frames = adaptive_sample(self.table.poses, params)
        self.nodes = [(self._new_uid(), f) for f in frames]
        self.undo_stack.clear()
        self.redo_stack.clear()
        self.ops = [{'op': 'generate', 'sampling': params.as_json(), 'nodes': len(frames)}]

    def move(self, i, frame):
        frames = self.frames
        if not 0 <= i < len(frames):
            raise EditError('no node selected')
        lo = frames[i - 1] if i > 0 else -1
        hi = frames[i + 1] if i + 1 < len(frames) else len(self.table)
        if frame == frames[i]:
            raise EditError('cursor is already on node %d' % i)
        if not lo < frame < hi:
            raise EditError('node %d can only move between node %d and node %d' % (i, i - 1, i + 1))
        nodes = list(self.nodes)
        nodes[i] = (nodes[i][0], frame)
        self._apply(nodes, {'op': 'move', 'node': i, 'from': int(self.table.stamps[frames[i]]),
                            'to': int(self.table.stamps[frame])})

    def add(self, frame):
        frames = self.frames
        if not 0 <= frame < len(self.table):
            raise EditError('frame out of range')
        if frame in frames:
            raise EditError('a node already uses this frame')
        i = int(np.searchsorted(frames, frame))
        nodes = list(self.nodes)
        nodes.insert(i, (self._new_uid(), frame))
        self._apply(nodes, {'op': 'add', 'node': i, 'stamp': int(self.table.stamps[frame])})
        return i

    def delete(self, i):
        if not 0 <= i < len(self.nodes):
            raise EditError('no node selected')
        if len(self.nodes) <= 2:
            raise EditError('a map needs at least 2 nodes')
        nodes = list(self.nodes)
        _, f = nodes.pop(i)
        self._apply(nodes, {'op': 'delete', 'node': i, 'stamp': int(self.table.stamps[f])})

    def undo(self):
        if not self.undo_stack:
            raise EditError('nothing to undo')
        self.redo_stack.append((list(self.nodes), list(self.ops)))
        self.nodes, n_ops = self.undo_stack.pop()
        self.ops = self.ops[:n_ops] + [{'op': 'undo'}]

    def redo(self):
        if not self.redo_stack:
            raise EditError('nothing to redo')
        nodes, ops = self.redo_stack.pop()
        self.undo_stack.append((list(self.nodes), len(self.ops)))
        self.nodes, self.ops = nodes, ops + [{'op': 'redo'}]

    # ---- geometry ----------------------------------------------------------
    def node_pose(self, k):
        uid, f = self.nodes[k]
        disk = self.disk.get(uid)
        if disk is not None and disk[1] == f:  # unchanged node: keep the saved record exactly
            p = disk[2]['pose']
            return (float(p['x']), float(p['y']), float(p['yaw']))
        return self.table.pose(f)

    def poses(self):
        return [self.node_pose(k) for k in range(len(self.nodes))]

    def edges(self, poses=None):
        poses = self.poses() if poses is None else poses
        out = []
        for a, b in zip(poses, poses[1:]):
            dx, dy, dyaw = relative_pose(a, b)
            out.append((dx, dy, dyaw, math.hypot(dx, dy)))
        return out

    def warnings(self, params):
        out = []
        for k, (_, _, dyaw, dist) in enumerate(self.edges()):
            if dist > params.max_gap():
                out.append((k, 'edge %d-%d is %.2f m (> %.2f m)' % (k, k + 1, dist, params.max_gap())))
            elif dist < params.min_distance and abs(dyaw) < params.yaw_threshold:
                out.append((k, 'edge %d-%d is only %.2f m' % (k, k + 1, dist)))
        return out

    # ---- export ------------------------------------------------------------
    def node_records(self):
        recs = []
        for k, (uid, f) in enumerate(self.nodes):
            disk = self.disk.get(uid)
            if disk is not None and disk[1] == f:
                rec = dict(disk[2])
            else:
                rec = {'stamp': ros_stamp(self.table.stamps[f]),
                       'pose': dict(zip(('x', 'y', 'yaw'), self.table.pose(f))),
                       'odom_before_stamp': ros_stamp(self.table.odom_before[f]),
                       'odom_after_stamp': ros_stamp(self.table.odom_after[f])}
            recs.append({'id': k, 'image': '%d.jpg' % k, **{key: v for key, v in rec.items()
                                                           if key not in ('id', 'image')}})
        return recs

    def edge_records(self, poses):
        return [{'from': k, 'to': k + 1, 'dx': dx, 'dy': dy, 'dyaw': dyaw, 'distance': dist}
                for k, (dx, dy, dyaw, dist) in enumerate(self.edges(poses))]

    @staticmethod
    def traj_data(poses):
        # Same content as create_topomap.py / topomap_odometry_from_bag.py in odometry mode.
        traj = {'position': [], 'yaw': [], 'relative_position': [], 'relative_yaw': []}
        last = None
        for pose in poses:
            delta = np.zeros(3) if last is None else np.asarray(relative_pose(last, pose))
            traj['position'].append(np.asarray(pose[:2], dtype=float).copy())
            traj['yaw'].append(float(pose[2]))
            traj['relative_position'].append(delta[:2].copy())
            traj['relative_yaw'].append(float(delta[2]))
            last = pose
        return traj

    def old_id_positions(self):
        """Position of every node in the id space of the saved map (fractional for new nodes)."""
        origin = [self.disk[uid][0] if uid in self.disk else None for uid, _ in self.nodes]
        pos = []
        for k, o in enumerate(origin):
            if o is not None:
                pos.append(float(o))
                continue
            before = next(((j, origin[j]) for j in range(k - 1, -1, -1) if origin[j] is not None), None)
            after = next(((j, origin[j]) for j in range(k + 1, len(origin)) if origin[j] is not None), None)
            if before and after:
                pos.append(before[1] + (after[1] - before[1]) * (k - before[0]) / (after[0] - before[0]))
            elif before:
                pos.append(before[1] + 0.5)
            elif after:
                pos.append(after[1] - 0.5)
            else:
                pos.append(None)
        return pos

    def id_map(self):
        """{old id: new id} for nodes that keep their identity (possibly moved)."""
        return {self.disk[uid][0]: k for k, (uid, _) in enumerate(self.nodes) if uid in self.disk}
