"""Edit (or create) an odometry-mode topomap from its ROS1 bag in a GUI.

If <topomap_directory>/<map_name> exists it is edited; otherwise the window starts empty with a
Generate button that builds the map from the bag with the adaptive rule of create_topomap.py
(no bag playback). See src/edit_topomap.sh and placenav/topomap_editor/gui.py for the controls.

Saving replaces <map_name> atomically and moves the previous version to
<topomap_directory>/.backup/<map_name>_<time>/. Unsaved edits are autosaved to
<topomap_directory>/.edit_autosave/<map_name>.json and offered on the next start.
"""
import argparse
import faulthandler
import math
import os
from pathlib import Path
import signal
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from placenav.topomap_editor.model import MapModel, SamplingParams  # noqa: E402
from placenav.topomap_editor.storage import Autosave, MapMismatch, MapStore, load_map  # noqa: E402


def positive_float(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError('must be a finite positive number')
    return number


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--bag', type=Path, required=True, help='the bag the map is (to be) made from')
    p.add_argument('--map-name', required=True)
    p.add_argument('--topomap-directory', type=Path, required=True)
    p.add_argument('--image-topic', default='/usb_cam/image_raw/compressed')
    p.add_argument('--odom-topic', default='/odom')
    p.add_argument('--odom-max-gap', type=positive_float, default=0.2,
                   help='maximum bracketing odometry interval [s] (create_topomap.py default)')
    p.add_argument('--straight-distance', type=positive_float, default=3.5)
    p.add_argument('--turn-distance', type=positive_float, default=0.15)
    p.add_argument('--yaw-threshold', type=positive_float, default=0.2618)
    p.add_argument('--min-distance', type=positive_float, default=0.10)
    p.add_argument('--max-node-distance', type=positive_float,
                   help='edges longer than this are warned (default 2*straight-distance)')
    p.add_argument('--pose-tolerance', type=positive_float, default=0.05,
                   help='[m]/[rad] allowed difference between a map node pose and the bag')
    return p.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    faulthandler.enable()
    faulthandler.register(signal.SIGUSR1, all_threads=True)
    if not args.bag.is_file():
        raise SystemExit('bag not found: %s' % args.bag)
    if '/' in args.map_name or args.map_name.startswith('.'):
        raise SystemExit('invalid map name: %s' % args.map_name)
    import matplotlib  # noqa: PLC0415
    matplotlib.use('Qt5Agg')
    import matplotlib.pyplot as plt  # noqa: PLC0415
    if plt.get_backend().lower() != 'qt5agg':  # matplotlib falls back to Agg without a display
        raise SystemExit('no GUI available (DISPLAY=%r); run in the placenav container with X11'
                         % os.environ.get('DISPLAY'))
    from placenav.topomap_editor.bag_source import BagSource  # noqa: PLC0415  (needs ROS)
    from placenav.topomap_editor.gui import EditorWindow  # noqa: PLC0415

    topo = args.topomap_directory.resolve()
    map_dir = topo / args.map_name
    params = SamplingParams(args.straight_distance, args.turn_distance, args.yaw_threshold,
                            args.min_distance, args.odom_max_gap, args.max_node_distance)
    source = BagSource(args.bag, args.image_topic, args.odom_topic, args.odom_max_gap,
                       cache_dir=topo / '.edit_cache')
    model, meta = MapModel(source.table), None
    if map_dir.exists():
        try:
            frames, records, meta = load_map(map_dir, source.table, args.pose_tolerance,
                                             args.pose_tolerance)
        except MapMismatch as e:
            raise SystemExit('cannot edit %s: %s' % (map_dir, e))
        model.load(frames, records)
        print('editing %s (%d nodes)' % (map_dir, len(model)), file=sys.stderr)
    else:
        print('%s does not exist: press Generate in the window' % map_dir, file=sys.stderr)
    store = MapStore(map_dir, topo / '.backup', source.path, args.image_topic, args.odom_topic)
    autosave = Autosave(topo / '.edit_autosave' / ('%s.json' % args.map_name), source.path)
    print('editor pid %d (if the window freezes: kill -USR1 %d prints where it hangs)'
          % (os.getpid(), os.getpid()), file=sys.stderr, flush=True)
    try:
        EditorWindow(model, source, store, autosave, meta, params, args.odom_topic,
                     args.max_node_distance).run()
    finally:
        source.close()
    print('[topomap editor] bye', file=sys.stderr, flush=True)
    sys.stdout.flush()
    # Everything is saved (or autosaved); skip the Qt/matplotlib teardown at interpreter exit.
    os._exit(0)


if __name__ == '__main__':
    main()
