"""A restart can recover the display grid without reusing a saved pose."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from core import Grid
from map_archive import SharedArchive


class ArchiveTests(unittest.TestCase):
    def test_restart_keeps_grid_but_rejects_different_live_session(self):
        grid = Grid(np.array([[0, -1], [100, 0]], dtype=np.int8), 0.05, 0, 0)
        with TemporaryDirectory() as directory:
            path = Path(directory) / "runtime" / "last_shared.json"
            store = SharedArchive(path)
            store.remember(dict(grid=grid, packet=grid.packet(), pose=(0., 0., 0.)), "A", "B")
            store.flush()
            restored = SharedArchive(path)
            self.assertIsNotNone(restored.for_session("A", "B"))
            self.assertIsNone(restored.for_session("A", "C"))
            self.assertIsNone(restored.for_session("C", "B"))
            np.testing.assert_array_equal(restored.latest["grid"].data, grid.data)
            path.write_text('{"packet": "corrupt"}', encoding="utf-8")
            self.assertIsNone(SharedArchive(path).latest)
