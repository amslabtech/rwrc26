"""Topomap editor model/storage without ROS: frames, edits, undo, save/backup, rules, autosave."""
import json
import math
from pathlib import Path
import pickle
import sys
import tempfile
import unittest

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from placenav.topomap_editor.frames import OdomCollector, build_frame_table  # noqa: E402
from placenav.topomap_editor.model import EditError, MapModel, SamplingParams, adaptive_sample  # noqa: E402
from placenav.topomap_editor.storage import (Autosave, MapMismatch, MapStore, SaveCancelled,  # noqa: E402
                                             load_map, new_map_meta, remap_rules)
from placenav.topomap_odometry import OdomSample, relative_pose  # noqa: E402

S = 1_000_000_000


def l_route():
    """20 m straight east, a 90 deg left turn of radius 2 m, 20 m north; odom 50 Hz, images 10 Hz."""
    odom = OdomCollector()
    t, x, y, yaw, v = 0.0, 0.0, 0.0, 0.0, 1.0
    while t < 50:
        odom.add(OdomSample(int(round(t * S)), (x, y, yaw), 'odom', 'base_link'))
        w = v / 2.0 if 20 <= t < 20 + math.pi else 0.0
        x, y, yaw = x + v * math.cos(yaw) * 0.02, y + v * math.sin(yaw) * 0.02, yaw + w * 0.02
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        t += 0.02
    images = [(int(round((0.005 + 0.1 * k) * S)), int(round((0.03 + 0.1 * k) * S))) for k in range(495)]
    return build_frame_table(odom.samples, images, int(0.2 * S))


class FakeSource:
    def __init__(self, table):
        self.table, self.reads = table, []

    def load(self, frame):
        self.reads.append(frame)
        return frame

    @staticmethod
    def decode(frame, reduce=1):
        img = np.zeros((8, 8, 3), np.uint8)
        img[:] = frame % 256
        return img


class FramesTest(unittest.TestCase):
    def test_interpolation_and_order(self):
        table = l_route()
        self.assertEqual(len(table), 495)
        self.assertTrue(np.all(np.diff(table.stamps) > 0))
        self.assertAlmostEqual(table.poses[10, 0], 1.005, places=6)
        self.assertEqual(table.index_of_stamp(int(table.stamps[7])), 7)
        self.assertIsNone(table.index_of_stamp(int(table.stamps[7]) + 1))

    def test_images_outside_odometry_are_dropped(self):
        odom = [OdomSample(k * S // 10, (k, 0, 0), 'odom', 'base') for k in range(10)]
        table = build_frame_table(odom, [(-1, 0), (S // 20, 1), (5 * S, 2)], int(0.2 * S))
        self.assertEqual(table.stamps.tolist(), [S // 20])
        self.assertEqual(table.dropped, 2)

    def test_backwards_odometry_rejected(self):
        odom = OdomCollector()
        odom.add(OdomSample(10, (0, 0, 0), 'o', 'b'))
        with self.assertRaises(ValueError):
            odom.add(OdomSample(5, (0, 0, 0), 'o', 'b'))


class SamplingTest(unittest.TestCase):
    def test_reference_rule(self):
        table = l_route()
        p = SamplingParams(3.5, 0.15, 0.2618, 0.10)
        kept = adaptive_sample(table.poses, p)
        # Independent re-statement of create_topomap.py
        ref, last = [], None
        for i, pose in enumerate(table.poses):
            if last is not None:
                d = np.asarray(relative_pose(last, pose))
                dist, dyaw = float(np.linalg.norm(d[:2])), abs(float(d[2]))
                th = 0.15 if dyaw >= 0.2618 else 3.5
                if not (dist >= 0.10 and (dist >= th or dyaw >= 0.2618)):
                    continue
            ref.append(i)
            last = pose
        self.assertEqual(kept, ref)
        steps = [math.hypot(*(table.poses[b, :2] - table.poses[a, :2])) for a, b in zip(kept, kept[1:])]
        self.assertLessEqual(max(steps), 3.6)
        self.assertGreater(len(kept), 12)


class EditTest(unittest.TestCase):
    def setUp(self):
        self.table = l_route()
        self.model = MapModel(self.table)
        self.model.load([0, 100, 200, 300], [{} for _ in range(4)])

    def test_move_add_delete_undo_redo(self):
        m = self.model
        self.assertFalse(m.dirty)
        m.move(1, 120)
        self.assertEqual(m.frames, [0, 120, 200, 300])
        with self.assertRaises(EditError):
            m.move(1, 200)  # not beyond the next node
        with self.assertRaises(EditError):
            m.move(1, 0)
        self.assertEqual(m.add(250), 3)
        with self.assertRaises(EditError):
            m.add(250)
        m.delete(0)
        self.assertEqual(m.frames, [120, 200, 250, 300])
        self.assertTrue(m.dirty)
        m.undo()
        m.undo()
        m.undo()
        self.assertEqual(m.frames, [0, 100, 200, 300])
        self.assertFalse(m.dirty)
        m.redo()
        self.assertEqual(m.frames, [0, 120, 200, 300])
        m.add(400)
        with self.assertRaises(EditError):
            m.redo()  # a new edit clears redo

    def test_add_before_first_and_after_last(self):
        self.assertEqual(self.model.add(400), 4)
        self.model.delete(0)
        self.assertEqual(self.model.add(0), 0)

    def test_minimum_two_nodes(self):
        self.model.delete(0)
        self.model.delete(0)
        with self.assertRaises(EditError):
            self.model.delete(0)

    def test_old_id_positions_and_id_map(self):
        m = self.model
        m.add(150)
        m.move(3, 210)
        m.delete(0)
        self.assertEqual(m.old_id_positions(), [1.0, 1.5, 2.0, 3.0])
        self.assertEqual(m.id_map(), {1: 0, 2: 2, 3: 3})


class StorageTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.table = l_route()
        self.source = FakeSource(self.table)
        self.params = SamplingParams(3.5, 0.15, 0.2618, 0.10)
        self.map_dir = self.root / 'route'
        self.store = MapStore(self.map_dir, self.root / '.backup', '/bags/x.bag',
                              '/usb_cam/image_raw/compressed', '/odom')

    def tearDown(self):
        self.tmp.cleanup()

    def generate(self):
        model = MapModel(self.table)
        model.generate(self.params)
        meta = new_map_meta(self.params, '/odom', '/usb_cam/image_raw', self.table)
        self.store.save(model, self.source, meta, self.params, 'generate')
        return model

    def reload(self):
        frames, records, meta = load_map(self.map_dir, self.table)
        model = MapModel(self.table)
        model.load(frames, records)
        return model, meta

    def test_generate_matches_builder_format(self):
        gen = self.generate()
        data = json.loads((self.map_dir / 'node_odometry.json').read_text())
        self.assertEqual(list(data), ['schema_version', 'units', 'relative_frame', 'sampling', 'nodes',
                                      'edges', 'odom_topic', 'frame_id', 'child_frame_id', 'image_topic'])
        self.assertEqual(list(data['nodes'][1]), ['id', 'image', 'stamp', 'pose', 'odom_before_stamp',
                                                  'odom_after_stamp'])
        self.assertEqual(len(data['nodes']), len(gen))
        self.assertEqual(len(list(self.map_dir.glob('*.jpg'))), len(gen))
        traj = pickle.loads((self.map_dir / 'traj_data.pkl').read_bytes())
        self.assertEqual(traj['relative_position'][0].tolist(), [0.0, 0.0])
        e = data['edges'][3]
        self.assertAlmostEqual(np.linalg.norm(traj['relative_position'][4]), e['distance'])
        self.assertEqual(data['sampling']['max_node_distance'], 7.0)

    def test_unchanged_save_is_identical(self):
        self.generate()
        before = {p.name: p.read_bytes() for p in self.map_dir.iterdir() if p.name != 'edit_log.json'}
        model, meta = self.reload()
        self.source.reads.clear()
        model.add(5)
        model.undo()  # back to unchanged, but force a save of the same nodes
        self.store.save(model, self.source, meta, self.params, 'edit')
        self.assertEqual(self.source.reads, [])  # images reused, not re-encoded
        after = {p.name: p.read_bytes() for p in self.map_dir.iterdir() if p.name != 'edit_log.json'}
        self.assertEqual(before, after)
        self.assertEqual(len(list((self.root / '.backup').iterdir())), 1)

    def test_edit_renumbers_and_backs_up(self):
        self.generate()
        model, meta = self.reload()
        n = len(model)
        old_first = model.frames[1]
        (self.map_dir / 'global-feats-salad.h5').write_text('x')
        (self.map_dir / 'semantic_rules.yaml').write_text(yaml.safe_dump(
            {'rules': [{'nodes': [2, 4], 'rule': 'centre', 'surface': 'red_strip'},
                       {'nodes': [0, 0], 'rule': 'avoid', 'surface': 'grass'}]}))
        model.delete(0)
        k = model.add((model.frames[1] + model.frames[2]) // 2)
        model.move(0, old_first + 1)
        self.source.reads.clear()
        backup, notes = self.store.save(model, self.source, meta, self.params, 'edit')
        self.assertEqual(sorted(self.source.reads), sorted([model.frames[0], model.frames[k]]))
        self.assertTrue((backup / '0.jpg').is_file())
        self.assertFalse((self.map_dir / 'global-feats-salad.h5').exists())
        data = json.loads((self.map_dir / 'node_odometry.json').read_text())
        self.assertEqual(len(data['nodes']), n)
        self.assertEqual([x['image'] for x in data['nodes']], ['%d.jpg' % i for i in range(n)])
        rules = yaml.safe_load((self.map_dir / 'semantic_rules.yaml').read_text())['rules']
        # old 2..4 -> new 1,2 (inserted at 2.5),3,4
        self.assertEqual(rules, [{'nodes': [1, 4], 'rule': 'centre', 'surface': 'red_strip'}])
        self.assertTrue(any('dropped' in x for x in notes))
        log = json.loads((self.map_dir / 'edit_log.json').read_text())
        self.assertEqual([s['action'] for s in log['saves']], ['generate', 'edit'])
        self.assertEqual(log['saves'][1]['old_to_new_id']['1'], 0)
        model2, _ = self.reload()  # saved map loads back against the same bag
        self.assertEqual(model2.frames, model.frames)

    def test_progress_and_cancel(self):
        self.generate()
        model, meta = self.reload()
        for f in range(3, 40, 4):
            if f not in model.frames:
                model.add(f)
        new = sum(1 for uid, _ in model.nodes if uid not in model.disk)
        before = sorted(p.name for p in self.map_dir.iterdir())
        calls = []
        with self.assertRaises(SaveCancelled):
            self.store.save(model, self.source, meta, self.params, 'edit',
                            lambda d, t: calls.append((d, t)) or d < 3)
        self.assertEqual(sorted(p.name for p in self.map_dir.iterdir()), before)  # untouched
        self.assertEqual(list(self.root.glob('.route.saving')), [])
        calls.clear()
        self.store.save(model, self.source, meta, self.params, 'edit', lambda d, t: calls.append((d, t)))
        self.assertEqual(calls[0], (0, new))
        self.assertEqual(calls[-1], (new, new))
        self.assertEqual(len(list(self.map_dir.glob('*.jpg'))), len(model))

    def test_mismatched_bag_rejected(self):
        self.generate()
        other = l_route()
        other.stamps = other.stamps + 1
        with self.assertRaises(MapMismatch):
            load_map(self.map_dir, other)

    def test_autosave_restore(self):
        self.generate()
        model, _ = self.reload()
        auto = Autosave(self.root / '.edit_autosave' / 'route.json', '/bags/x.bag')
        self.assertIsNone(auto.pending(model))
        model.move(1, model.frames[1] + 2)
        model.delete(3)
        auto.write(model)
        fresh, _ = self.reload()
        data = auto.pending(fresh)
        self.assertIsNotNone(data)
        fresh.restore(data['nodes'])
        self.assertEqual(fresh.frames, model.frames)
        self.assertEqual(fresh.id_map(), model.id_map())
        auto.clear()
        self.assertIsNone(auto.pending(fresh))

    def test_remap_rules_insert_inside_range(self):
        text, _ = remap_rules('rules:\n- {nodes: [1, 2], rule: centre}\n', [0.0, 1.0, 1.5, 2.0, 3.0])
        self.assertEqual(yaml.safe_load(text)['rules'][0]['nodes'], [1, 3])


if __name__ == '__main__':
    unittest.main()
