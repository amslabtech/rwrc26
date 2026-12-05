"""Disk cache of the waypoint-model topomap inputs (no ROS master)."""
from pathlib import Path
import os
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "src/placenav")]

from placenav import topomap_cache
from placenav.topomap_cache import (load_waypoint_images, topomap_filenames, waypoint_cache_settings,
                                    waypoint_image_transform)


class TopomapCacheTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="placenav-topomap-cache-")
        self.addCleanup(self.temp.cleanup)
        self.dir = Path(self.temp.name)
        rng = np.random.default_rng(0)
        for i in (0, 1, 2, 10):  # numeric order, not lexical
            cv2.imwrite(str(self.dir / f"{i}.jpg"), rng.integers(0, 256, (48, 64, 3), dtype=np.uint8))
        self.names = topomap_filenames(self.dir)
        self.settings = waypoint_cache_settings("omnivla_edge", [96, 96], 0.5)
        self.transform = waypoint_image_transform("omnivla_edge", [96, 96], 0.5)

    def expected(self):
        from utils import read_image
        return [self.transform(read_image(self.dir / n).astype(np.uint8)).unsqueeze(0) for n in self.names]

    def caches(self):
        return sorted(self.dir.glob(topomap_cache.CACHE_GLOB))

    def test_names_are_sorted_numerically(self):
        self.assertEqual(self.names, ["0.jpg", "1.jpg", "2.jpg", "10.jpg"])

    def test_cached_tensors_equal_direct_preprocessing(self):
        first = load_waypoint_images(self.dir, self.names, self.transform, self.settings)
        self.assertEqual(len(self.caches()), 1)
        with patch.object(topomap_cache, "_compute", side_effect=AssertionError("cache not used")):
            second = load_waypoint_images(self.dir, self.names, self.transform, self.settings)
        for got, cached, want in zip(first, second, self.expected()):
            self.assertEqual(tuple(got.shape), (1, 3, 96, 96))
            self.assertEqual(got.dtype, torch.float32)
            self.assertTrue(torch.equal(got, want))
            self.assertTrue(torch.equal(cached, want))

    def test_settings_or_image_change_builds_a_new_cache(self):
        load_waypoint_images(self.dir, self.names, self.transform, self.settings)
        other = waypoint_cache_settings("omnivla_edge", [96, 96], 1.0)
        load_waypoint_images(self.dir, self.names, waypoint_image_transform("omnivla_edge", [96, 96], 1.0), other)
        self.assertEqual(len(self.caches()), 2)
        path = self.dir / "1.jpg"
        cv2.imwrite(str(path), np.zeros((48, 64, 3), dtype=np.uint8))
        os.utime(path, ns=(path.stat().st_atime_ns, path.stat().st_mtime_ns + 10**9))
        got = load_waypoint_images(self.dir, self.names, self.transform, self.settings)
        self.assertEqual(len(self.caches()), 3)
        self.assertTrue(torch.equal(got[1], self.expected()[1]))

    def test_corrupt_cache_is_rebuilt(self):
        load_waypoint_images(self.dir, self.names, self.transform, self.settings)
        self.caches()[0].write_bytes(b"broken")
        got = load_waypoint_images(self.dir, self.names, self.transform, self.settings)
        self.assertTrue(all(torch.equal(a, b) for a, b in zip(got, self.expected())))

    def test_disabled_cache_writes_nothing(self):
        load_waypoint_images(self.dir, self.names, self.transform, self.settings, use_cache=False)
        self.assertEqual(self.caches(), [])

    def test_localization_role_skips_image_preprocessing(self):
        from placenav import navigate
        node = navigate.PlaceNavNode.__new__(navigate.PlaceNavNode)
        node._image_transform = self.transform
        with patch.object(topomap_cache, "_compute", side_effect=AssertionError("preprocessed")):
            node._load_topomap(self.dir.parent, Path(self.dir.name), load_images=False,
                               cache_settings=self.settings)
        self.assertIsNone(node.topomap_images)
        self.assertEqual((node.map_size, node.topomap_filenames), (4, self.names))


if __name__ == "__main__":
    unittest.main()
