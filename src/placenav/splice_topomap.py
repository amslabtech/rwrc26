#!/usr/bin/env python3
"""Replace the start of an odometry topomap with nodes from a short new map (e.g. a new start point).

    python3 src/placenav/splice_topomap.py OLD_MAP NEW_MAP DST --anchor A:K

How-to (Japanese): doc/start_splice/README.md

NEW_MAP is a map built from a short bag that starts at the new start point and joins the old route
(src/edit_topomap.sh "Generate"). A:K says new node A is the same place and
heading as old node K. The output is new nodes 0..A-1 followed by old nodes K..end, renumbered.
New poses are moved into the old map's odometry frame by the rigid transform that maps new A onto
old K. Check the printed new-start position against reality: a wrong A:K shifts it along the route. Old node i (i >= K) becomes i + (A - K): node-indexed
configs (queue_sections, crosswalk_sections, node_params, heading_align_sections) need that shift
unless A == K. Inputs are only read; DST must not exist. VPR .h5 files are not copied (navigate.py
re-extracts them on the first start). anchor_check.jpg in DST shows new A next to old K.
"""
import argparse
import json
import math
import pickle
import shutil
from pathlib import Path

import numpy as np


def relative_pose(previous, current):
    # Same as PlaceNav/src/placenav/topomap_odometry.py
    dx, dy = current[0] - previous[0], current[1] - previous[1]
    c, s = math.cos(previous[2]), math.sin(previous[2])
    yaw = current[2] - previous[2]
    return (c * dx + s * dy, -s * dx + c * dy, math.atan2(math.sin(yaw), math.cos(yaw)))


def compose(base, rel):
    c, s = math.cos(base[2]), math.sin(base[2])
    yaw = base[2] + rel[2]
    return (base[0] + c * rel[0] - s * rel[1], base[1] + s * rel[0] + c * rel[1],
            math.atan2(math.sin(yaw), math.cos(yaw)))


def load(path):
    images = sorted(path.glob("*.jpg"), key=lambda p: int(p.stem))
    if [int(p.stem) for p in images] != list(range(len(images))):
        raise SystemExit("%s: images are not numbered 0..N-1" % path)
    data = json.loads((path / "node_odometry.json").read_text(encoding="utf-8"))
    if len(data["nodes"]) != len(images):
        raise SystemExit("%s: node_odometry.json has %d nodes, %d images" % (path, len(data["nodes"]), len(images)))
    return data


def pose(node):
    return (node["pose"]["x"], node["pose"]["y"], node["pose"]["yaw"])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("old", type=Path)
    parser.add_argument("new", type=Path)
    parser.add_argument("dst", type=Path)
    parser.add_argument("--anchor", required=True, help="A:K = new node A is old node K")
    args = parser.parse_args()
    a, k = (int(v) for v in args.anchor.split(":"))
    old, new = load(args.old), load(args.new)
    if not 1 <= a < len(new["nodes"]) or not 0 <= k < len(old["nodes"]):
        raise SystemExit("anchor out of range: new 1..%d, old 0..%d" % (len(new["nodes"]) - 1, len(old["nodes"]) - 1))
    if (new["child_frame_id"], new["sampling"]) != (old["child_frame_id"], old["sampling"]):
        print("WARNING: child_frame_id/sampling differ: new %s %s, old %s %s" % (
            new["child_frame_id"], new["sampling"], old["child_frame_id"], old["sampling"]))
    if args.dst.exists():
        raise SystemExit("destination exists: %s" % args.dst)

    # T maps the new odom frame onto the old one so that new A lands on old K.
    to_old = lambda p: compose(pose(old["nodes"][k]), relative_pose(pose(new["nodes"][a]), p))
    parts = [(args.new, n, to_old(pose(n))) for n in new["nodes"][:a]]
    parts += [(args.old, n, pose(n)) for n in old["nodes"][k:]]

    args.dst.mkdir(parents=True)
    nodes, poses = [], []
    for i, (src, node, p) in enumerate(parts):
        shutil.copy2(src / node["image"], args.dst / ("%d.jpg" % i))
        node = dict(node, id=i, image="%d.jpg" % i, pose={"x": p[0], "y": p[1], "yaw": p[2]})
        nodes.append(node)
        poses.append(p)
    edges = []
    for i in range(1, len(poses)):
        d = relative_pose(poses[i - 1], poses[i])
        edges.append({"from": i - 1, "to": i, "dx": d[0], "dy": d[1], "dyaw": d[2], "distance": math.hypot(d[0], d[1])})
    if min(e["distance"] for e in edges) <= 0:
        raise SystemExit("two consecutive nodes at the same position")
    data = dict(old, nodes=nodes, edges=edges)
    (args.dst / "node_odometry.json").write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")

    rel = [relative_pose(poses[i - 1], poses[i]) for i in range(1, len(poses))]
    traj = {"position": [np.asarray(p[:2]) for p in poses], "yaw": [p[2] for p in poses],
            "relative_position": [np.zeros(2)] + [np.asarray(r[:2]) for r in rel],
            "relative_yaw": [0.0] + [r[2] for r in rel]}
    with (args.dst / "traj_data.pkl").open("wb") as stream:
        pickle.dump(traj, stream)

    try:
        from PIL import Image
        left, right = Image.open(args.new / ("%d.jpg" % a)), Image.open(args.old / ("%d.jpg" % k))
        w, h = 960, int(960 * left.size[1] / left.size[0])
        sheet = Image.new("RGB", (2 * w, h))
        sheet.paste(left.resize((w, h)), (0, 0))
        sheet.paste(right.resize((w, h)), (w, 0))
        sheet.save(args.dst.parent / ("%s_anchor_check.jpg" % args.dst.name))
    except Exception as error:  # the check image is optional
        print("anchor check image skipped:", error)

    shift = a - k
    print("%d nodes = new 0..%d (%d) + old %d..%d" % (len(nodes), a - 1, a, k, len(old["nodes"]) - 1))
    # The junction edge always equals the new map's own A-1 -> A edge, so it cannot reveal a wrong
    # anchor. Where the new start lands relative to the old start can: a wrong K moves it along the route.
    start = relative_pose(pose(old["nodes"][0]), poses[0])
    print("new start (new 0) seen from old node 0: forward %+.1f m, left %+.1f m, heading %+.0f deg" % (
        start[0], start[1], math.degrees(start[2])))
    print("  -> must match where the new start really is (e.g. B 3 m left of A: forward ~0, left ~+3)")
    print("old node i (i >= %d) is now i %+d%s" % (k, shift, "  -> node-indexed configs unchanged" if shift == 0 else
                                                  "  -> shift queue/crosswalk/node_params/heading_align sections"))


if __name__ == "__main__":
    main()
