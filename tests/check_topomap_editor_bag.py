"""Real-bag check of the topomap editor (needs ROS rosbag; run in the placenav image).

  python3 tests/check_topomap_editor_bag.py BAG REFERENCE_MAP WORK_DIR [--straight 3.5 ...]

1. Generate from BAG must give the same node stamps/poses as REFERENCE_MAP (built from the same
   bag by create_topomap.py or tools/topomap_odometry_from_bag.py with the same sampling).
2. REFERENCE_MAP copied to WORK_DIR, loaded and saved without edits must be byte-identical
   (node_odometry.json, traj_data.pkl, jpgs).
3. Images read back from the bag must match the map's jpgs.
"""
import argparse
import filecmp
import json
from pathlib import Path
import shutil
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from placenav.topomap_editor.bag_source import BagSource  # noqa: E402
from placenav.topomap_editor.model import MapModel, SamplingParams, stamp_ns  # noqa: E402
from placenav.topomap_editor.storage import MapStore, load_map  # noqa: E402


def main():
    p = argparse.ArgumentParser()
    p.add_argument('bag', type=Path)
    p.add_argument('reference', type=Path)
    p.add_argument('work', type=Path)
    p.add_argument('--straight', type=float, default=3.5)
    p.add_argument('--turn', type=float, default=0.15)
    p.add_argument('--yaw', type=float, default=0.2618)
    p.add_argument('--min', type=float, default=0.10)
    a = p.parse_args()
    ok = True
    src = BagSource(a.bag, '/usb_cam/image_raw/compressed', '/odom', 0.2, cache_dir=a.work / 'cache')
    ref = json.loads((a.reference / 'node_odometry.json').read_text())

    params = SamplingParams(a.straight, a.turn, a.yaw, a.min)
    gen = MapModel(src.table)
    gen.generate(params)
    got = [int(src.table.stamps[f]) for f in gen.frames]
    want = [stamp_ns(n['stamp']) for n in ref['nodes']]
    same = len(set(got) & set(want))
    print('generate: %d nodes, reference %d, identical stamps %d' % (len(got), len(want), same))
    ok &= got == want
    if got == want:
        recs = gen.node_records()
        dpos = max(abs(r['pose'][k] - n['pose'][k]) for r, n in zip(recs, ref['nodes']) for k in 'xy')
        print('  max pose difference %.3g m' % dpos)
        ok &= dpos < 1e-9

    work_map = a.work / 'maps' / a.reference.name
    if work_map.exists():
        shutil.rmtree(work_map)
    work_map.parent.mkdir(parents=True, exist_ok=True)
    shutil.copytree(a.reference, work_map, ignore=shutil.ignore_patterns('*.h5', '*.ready'))
    frames, records, meta = load_map(work_map, src.table)
    model = MapModel(src.table)
    model.load(frames, records)
    store = MapStore(work_map, a.work / 'maps' / '.backup', a.bag, '/usb_cam/image_raw/compressed', '/odom')
    reads = []

    class Counting:
        decode = staticmethod(src.decode)

        @staticmethod
        def load(f):
            reads.append(f)
            return src.load(f)
    backup, _ = store.save(model, Counting, meta, params, 'edit')
    names = sorted(x.name for x in a.reference.iterdir() if x.suffix in ('.jpg', '.json', '.pkl'))
    match, mismatch, errors = filecmp.cmpfiles(a.reference, work_map, names, shallow=False)
    print('unchanged save: %d identical, differ %s, missing %s, bag reads %d'
          % (len(match), mismatch, errors, len(reads)))
    if mismatch == ['node_odometry.json']:
        # math.hypot differs by 1 ulp between Python 3.8 (container) and >= 3.10 (host builder)
        x = json.loads((a.reference / 'node_odometry.json').read_text())
        y = json.loads((work_map / 'node_odometry.json').read_text())
        dist = [abs(e['distance'] - f['distance']) for e, f in zip(x['edges'], y['edges'])]
        for d in (x, y):
            for e in d['edges']:
                e.pop('distance')
        print('  node_odometry.json equal apart from distance: %s, max distance diff %.1e'
              % (x == y, max(dist)))
        ok &= x == y and max(dist) < 1e-12
        mismatch = []
    ok &= not mismatch and not errors and not reads

    worst = 0.0
    for k in np.linspace(0, len(frames) - 1, 8).astype(int):
        disk = cv2.imread(str(a.reference / ('%d.jpg' % k))).astype(float)
        bag = src.read_image(frames[k]).astype(float)
        worst = max(worst, float(np.abs(disk - bag).mean()))
    print('bag image vs map jpg: worst mean abs diff %.2f (jpeg re-encode)' % worst)
    ok &= worst < 3.0
    print('OK' if ok else 'FAILED')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
