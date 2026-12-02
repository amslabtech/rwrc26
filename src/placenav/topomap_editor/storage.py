"""Load/save topomap directories, backups, semantic_rules.yaml remapping and autosave."""
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait
from datetime import datetime
import json
import math
import os
from pathlib import Path
import pickle
import shutil

import cv2
import yaml

from .model import stamp_ns

NODE_FILE = 'node_odometry.json'
TRAJ_FILE = 'traj_data.pkl'
LOG_FILE = 'edit_log.json'
RULES_FILE = 'semantic_rules.yaml'
WORKERS = 4  # JPEG decode/encode threads


class MapMismatch(ValueError):
    pass


def new_map_meta(params, odom_topic, image_topic, table):
    # Same top-level keys and order as create_topomap.py.
    return {'schema_version': 1, 'units': {'position': 'm', 'angle': 'rad'},
            'relative_frame': 'from_node', 'sampling': params.as_json(), 'nodes': [], 'edges': [],
            'odom_topic': odom_topic, 'frame_id': table.frame_id,
            'child_frame_id': table.child_frame_id, 'image_topic': image_topic}


def load_map(map_dir, table, pos_tol=0.05, yaw_tol=0.05):
    """Frames, node records and top-level json of an odometry-mode map made from this bag."""
    path = Path(map_dir) / NODE_FILE
    if not path.is_file():
        raise MapMismatch('%s has no %s (only odometry-mode maps can be edited)' % (map_dir, NODE_FILE))
    data = json.loads(path.read_text(encoding='utf-8'))
    nodes = data['nodes']
    if [n['id'] for n in nodes] != list(range(len(nodes))):
        raise MapMismatch('node ids are not 0..N-1')
    frames, missing, off = [], [], []
    for n in nodes:
        f = table.index_of_stamp(stamp_ns(n['stamp']))
        if f is None:
            missing.append(n['id'])
            continue
        p, q = n['pose'], table.pose(f)
        dyaw = math.atan2(math.sin(p['yaw'] - q[2]), math.cos(p['yaw'] - q[2]))
        if math.hypot(p['x'] - q[0], p['y'] - q[1]) > pos_tol or abs(dyaw) > yaw_tol:
            off.append(n['id'])
        frames.append(f)
        if not (Path(map_dir) / n['image']).is_file():
            raise MapMismatch('image %s of node %d is missing' % (n['image'], n['id']))
    if missing or off:
        raise MapMismatch(
            'the map does not match this bag: %d/%d node stamps not found%s, %d poses differ%s'
            % (len(missing), len(nodes), (' (e.g. %s)' % missing[:5]) if missing else '',
               len(off), (' (e.g. %s)' % off[:5]) if off else ''))
    if frames != sorted(set(frames)):
        raise MapMismatch('node stamps are not increasing')
    if (data.get('frame_id'), data.get('child_frame_id')) != (table.frame_id, table.child_frame_id):
        raise MapMismatch('odometry frames differ: map %s/%s, bag %s/%s' % (
            data.get('frame_id'), data.get('child_frame_id'), table.frame_id, table.child_frame_id))
    return frames, nodes, data


def remap_rules(text, positions):
    """Rewrite `nodes: [lo, hi]` ranges of semantic_rules.yaml into the new ids.

    positions: old-id position of every new node (MapModel.old_id_positions()).
    Returns (yaml text, messages).
    """
    data = yaml.safe_load(text) or {}
    out, notes = [], []
    for rule in data.get('rules', []):
        lo, hi = rule['nodes']
        inside = [k for k, p in enumerate(positions) if p is not None and lo <= p <= hi]
        if not inside:
            notes.append('rule %s dropped: no node left in [%d, %d]' % (rule.get('rule'), lo, hi))
            continue
        new = dict(rule)
        new['nodes'] = [inside[0], inside[-1]]
        if new['nodes'] != [lo, hi]:
            notes.append('rule %s: nodes [%d, %d] -> %s' % (rule.get('rule'), lo, hi, new['nodes']))
        out.append(new)
    data['rules'] = out
    return yaml.safe_dump(data, sort_keys=False, default_flow_style=None, allow_unicode=True), notes


class SaveCancelled(Exception):
    pass


def _encode(source, msg, path):
    if not cv2.imwrite(str(path), source.decode(msg)):
        raise OSError('could not write %s' % path.name)


def _link_or_copy(src, dst):
    try:
        os.link(src, dst)  # unchanged images share storage with the backup
    except OSError:
        shutil.copy2(src, dst)


class MapStore:
    def __init__(self, map_dir, backup_root, bag_path, image_topic, odom_topic):
        self.map_dir = Path(map_dir)
        self.backup_root = Path(backup_root)
        self.bag_path, self.image_topic, self.odom_topic = str(bag_path), image_topic, odom_topic

    def save(self, model, source, meta, params, action, progress=None):
        """Write the model to map_dir atomically; the previous version goes to backup_root.

        source: .load(frame) -> message (I/O, this thread), .decode(message) -> BGR image (thread
        safe); used for frames that have no image on disk yet. meta: top-level json of the map
        (nodes/edges are replaced). progress(done, total) -> False cancels (SaveCancelled).
        Returns (backup dir, notes).
        """
        if len(model) < 2:
            raise ValueError('a map needs at least 2 nodes')
        name = self.map_dir.name
        tmp = self.map_dir.parent / ('.%s.saving' % name)
        if tmp.exists():
            shutil.rmtree(tmp)
        tmp.mkdir(parents=True)
        try:
            notes = self._write(tmp, model, source, meta, params, action, progress)
        except BaseException:
            shutil.rmtree(tmp, ignore_errors=True)
            raise
        backup = None
        if self.map_dir.exists():
            self.backup_root.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            backup = self.backup_root / ('%s_%s' % (name, stamp))
            n = 1
            while backup.exists():
                n += 1
                backup = self.backup_root / ('%s_%s_%d' % (name, stamp, n))
            self.map_dir.rename(backup)
        tmp.rename(self.map_dir)
        return backup, notes

    def _write(self, out, model, source, meta, params, action, progress):
        poses = model.poses()
        records = model.node_records()
        todo = []
        for k, (uid, f) in enumerate(model.nodes):
            disk = model.disk.get(uid)
            old = self.map_dir / ('%d.jpg' % disk[0]) if disk is not None and disk[1] == f else None
            if old is not None and old.is_file():
                _link_or_copy(old, out / ('%d.jpg' % k))
            else:
                todo.append((k, f))
        self._write_images(out, todo, source, progress)
        data = dict(meta)
        if action == 'generate':
            data['sampling'] = params.as_json()
        data['nodes'], data['edges'] = records, model.edge_records(poses)
        with (out / NODE_FILE).open('w', encoding='utf-8') as f:
            json.dump(data, f, indent=2, allow_nan=False)
            f.write('\n')
        with (out / TRAJ_FILE).open('wb') as f:
            pickle.dump(model.traj_data(poses), f)

        notes = []
        rules = self.map_dir / RULES_FILE
        if rules.is_file():
            if action == 'generate':
                notes.append('%s not carried over (map regenerated)' % RULES_FILE)
            else:
                text, notes = remap_rules(rules.read_text(encoding='utf-8'), model.old_id_positions())
                (out / RULES_FILE).write_text(text, encoding='utf-8')

        log_path = self.map_dir / LOG_FILE
        log = (json.loads(log_path.read_text(encoding='utf-8')) if log_path.is_file()
               else {'bag': self.bag_path, 'image_topic': self.image_topic,
                     'odom_topic': self.odom_topic, 'saves': []})
        log['saves'].append({
            'time': datetime.now().isoformat(timespec='seconds'), 'action': action,
            'bag': self.bag_path, 'nodes': len(records),
            'sampling_for_warnings': params.as_json(), 'operations': model.ops,
            'old_to_new_id': {str(k): v for k, v in sorted(model.id_map().items())},
            'stamps': [stamp_ns(r['stamp']) for r in records], 'notes': notes})
        (out / LOG_FILE).write_text(json.dumps(log, indent=1) + '\n', encoding='utf-8')
        return notes


    @staticmethod
    def _write_images(out, todo, source, progress, workers=WORKERS):
        """Read sequentially from the bag, decode + encode JPEG in worker threads (cv2 releases
        the GIL); at most 2*workers images are in memory."""
        total, done = len(todo), 0
        if progress is not None and progress(0, total) is False:
            raise SaveCancelled()
        pending = set()
        with ThreadPoolExecutor(max_workers=workers) as pool:
            try:
                for k, f in todo:
                    while len(pending) >= 2 * workers:
                        finished, pending = wait(pending, return_when=FIRST_COMPLETED)
                        for fut in finished:
                            fut.result()
                        done += len(finished)
                        if progress is not None and progress(done, total) is False:
                            raise SaveCancelled()
                    pending.add(pool.submit(_encode, source, source.load(f), out / ('%d.jpg' % k)))
                for fut in pending:
                    fut.result()
                    done += 1
                    if progress is not None:
                        progress(done, total)
            except BaseException:
                for fut in pending:
                    fut.cancel()
                raise


class Autosave:
    """Unsaved edits, rewritten after every operation; removed on save or on discard."""

    def __init__(self, path, bag_path):
        self.path, self.bag_path = Path(path), str(bag_path)

    def write(self, model):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix('.tmp')
        tmp.write_text(json.dumps({
            'time': datetime.now().isoformat(timespec='seconds'), 'bag': self.bag_path,
            'saved_stamps': [int(model.table.stamps[f]) for _, f in model.saved_nodes],
            'nodes': model.snapshot()}), encoding='utf-8')
        tmp.replace(self.path)

    def pending(self, model):
        """The autosave if it belongs to this bag and to the map currently on disk."""
        if not self.path.is_file():
            return None
        try:
            data = json.loads(self.path.read_text(encoding='utf-8'))
        except ValueError:
            return None
        saved = [int(model.table.stamps[f]) for _, f in model.saved_nodes]
        if data.get('bag') != self.bag_path or data.get('saved_stamps') != saved:
            return None
        if [s for s, _ in data['nodes']] == saved and all(
                o == k for k, (_, o) in enumerate(data['nodes'])):
            return None  # identical to the saved map
        return data

    def clear(self):
        self.path.unlink(missing_ok=True)
