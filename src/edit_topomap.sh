#!/usr/bin/env bash
# Edit a topomap in a GUI, or create it from the bag if it does not exist yet (no bag playback).
# Run inside the placenav container.
#   - MAP_NAME exists in topomaps/images  -> edit it (Save overwrites; old version -> topomaps/images/.backup/)
#   - MAP_NAME does not exist             -> press "Generate" in the window (saved immediately)
# Keys: <-/-> cursor, shift+<-/-> x10, up/down node, m move, a add, x delete, u undo, r redo, s save, q quit
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TOPOMAP_DIR="${SCRIPT_DIR}/topomaps/images"

BAG=/home/user/ws/src/PlaceNav/bag/1204/tsukuba1204_full_adaptive_3.5_0.2618_2026-12-04-03-26-53.bag
MAP_NAME=tsukuba1204_full_adaptive_3.5_0.2618 

# Sampling of "Generate" (same meaning as create_topomap_whill.sh); also editable in the window.
straight_distance=3.5
turn_distance=0.15
yaw_threshold=0.2618
min_distance=0.10

IMAGE_TOPIC=/usb_cam/image_raw/compressed
ODOM_TOPIC=/odom

set +u; source /opt/ros/noetic/setup.bash; set -u  # rosbag python API
exec python3 "${SCRIPT_DIR}/placenav/edit_topomap.py" \
    --bag "${BAG}" \
    --map-name "${MAP_NAME}" \
    --topomap-directory "${TOPOMAP_DIR}" \
    --image-topic "${IMAGE_TOPIC}" \
    --odom-topic "${ODOM_TOPIC}" \
    --straight-distance ${straight_distance} \
    --turn-distance ${turn_distance} \
    --yaw-threshold ${yaw_threshold} \
    --min-distance ${min_distance} \
    "$@"
