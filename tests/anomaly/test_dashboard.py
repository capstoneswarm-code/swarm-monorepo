"""Regression cases for exported snapshots, saved baselines and fit review."""

import base64
import io
import json
import math
import tempfile
import unittest
import zipfile
from pathlib import Path

import numpy as np

from swarm_anomaly.dashboard import References, analyze
from swarm_anomaly.maps import OCCUPIED, OccupancyMap, load_map_pair, save_map
from swarm_anomaly.registration import landmark_fit, suggest_alignment
from swarm_anomaly.snapshots import load_snapshot, pack_grid


class DashboardTests(unittest.TestCase):
    def test_snapshot_quantization_and_invalid_lengths(self) -> None:
        grid = OccupancyMap(np.zeros((2, 3), dtype=np.int8), 0.05, (-2.0, 1.0, 0.4))
        meta = pack_grid(grid)
        meta["grid_b64"] = base64.b64encode(bytes([255, 0, 25, 26, 64, 65])).decode()

        def export() -> bytes:
            stream = io.BytesIO()
            with zipfile.ZipFile(stream, "w") as archive:
                archive.writestr(
                    "snapshot.json", json.dumps({"schema": "swarm-map-snapshot-v1", "map": meta})
                )
            return stream.getvalue()

        decoded = load_snapshot(export())
        np.testing.assert_array_equal(decoded.cells, [[-1, 0, 0], [-1, -1, 100]])
        self.assertEqual(grid.origin, decoded.origin)
        meta["width"] = 99
        with self.assertRaisesRegex(ValueError, "length"):
            load_snapshot(export())

    def test_reference_files_match_and_survive_reopen(self) -> None:
        grid = OccupancyMap(np.array([[0, -1, 100], [100, 0, 0]]), 0.02, (-0.3, 0.5, 0.2))
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            save_map(grid, folder / "ref.yaml")
            content = (folder / "ref.yaml").read_text()
            image = (folder / "ref.pgm").read_bytes()
            loaded = load_map_pair(content, "ref.pgm", image, max_cells=6)
            with self.assertRaisesRegex(ValueError, "filename"):
                load_map_pair(content, "other.pgm", image, max_cells=6)
            library = References(folder / "library")
            key = library.save("Layout 2", loaded)
            self.assertEqual(References(library.path).get(key), pack_grid(grid))
            with self.assertRaisesRegex(ValueError, "already exists"):
                library.save("layout 2", grid)

    def test_rotated_landmarks_and_mismatched_pair(self) -> None:
        source = np.array([[1.0, -2.0], [4.0, -2.0]])
        target = np.array([[6.0, 2.0], [6.0, 5.0]])
        fit = landmark_fit(target, source, 0.05)
        np.testing.assert_allclose([fit.x_m, fit.y_m, fit.yaw_rad], [4.0, 1.0, math.pi / 2])
        with self.assertRaisesRegex(ValueError, "distances disagree"):
            landmark_fit(target * 2, source, 0.05)

    def test_rotated_asymmetric_fit_and_ambiguous_square(self) -> None:
        cells = np.zeros((52, 65), dtype=np.int8)
        cells[5:42, 8] = cells[41, 8:46] = cells[12:27, 40] = 100
        cells[12, 27:40] = cells[22:25, 15:22] = 100
        ref = OccupancyMap(cells, 0.05, (-1.0, 0.2, 0.3))
        obs = OccupancyMap(cells, 0.05, (2.0, -0.5, 1.1))
        fit = suggest_alignment(ref, obs)
        self.assertIsNotNone(fit)
        self.assertAlmostEqual(fit.yaw_rad, -0.8, delta=0.012)
        np.testing.assert_allclose(
            [
                fit.x_m + 2 * math.cos(fit.yaw_rad) + 0.5 * math.sin(fit.yaw_rad),
                fit.y_m + 2 * math.sin(fit.yaw_rad) - 0.5 * math.cos(fit.yaw_rad),
            ],
            ref.origin[:2],
            atol=0.025,
        )
        cells[:] = 0
        cells[10:31, 10] = cells[10:31, 30] = cells[10, 10:31] = cells[30, 10:31] = 100
        square = OccupancyMap(cells, 0.05)
        self.assertIsNone(suggest_alignment(square, square))

    def test_area_and_boundary_tolerance_on_both_resolutions(self) -> None:
        for resolution, count in ((0.02, 25), (0.05, 4)):
            with self.subTest(resolution=resolution), tempfile.TemporaryDirectory() as temp:
                library = References(Path(temp) / "maps")
                cells = np.zeros((35, 35), dtype=np.int8)
                cells[:, 2] = OCCUPIED
                saved = library.save("baseline", OccupancyMap(cells, resolution))
                cells[:, 2] = 0
                cells[:, 3] = OCCUPIED
                cells[10:15, 20:25] = OCCUPIED
                cells[0:4, 10:12] = -1
                body = {
                    "reference": saved,
                    "observed": pack_grid(OccupancyMap(cells, resolution)),
                    "mode": "common",
                    "min_area_cm2": 100,
                    "tolerance_cm": resolution * 100,
                }
                preview = analyze("preview", body, library)
                self.assertTrue(preview["aligned"])
                self.assertLess(preview["coverage"], 1.0)
                report = analyze("compare", dict(body, transform=preview["transform"]), library)
                self.assertEqual(
                    (report["added"], report["removed"], report["min_cells"]), (1, 0, count)
                )
                self.assertEqual(report["changes"][0]["cell_count"], 25)
                with self.assertRaisesRegex(ValueError, "overlapping known cells"):
                    analyze("compare", dict(body, transform={"x_m": 1e3}), library)
