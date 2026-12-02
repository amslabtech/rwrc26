"""GUI editor for odometry-mode topomaps built from a single ROS1 bag.

A map is an ordered list of camera frames of the bag; every node's image and pose
are taken from the bag, so editing never breaks the image/pose correspondence.
Entry point: src/edit_topomap.sh (src/placenav/edit_topomap.py).
"""
