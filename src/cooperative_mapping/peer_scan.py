"""Find LiDAR endpoints inside the aligned peer's navigation footprint for SLAM only."""
import math

import numpy as np
from scipy.ndimage import minimum_filter

from core import Grid


MAPPING_SCAN_TOPIC = "/swarm/mapping_scan"
RAW_SCAN_TOPIC = "/swarm/scan_raw"
A1M8_MIN_RANGE_M = 0.15
FREE_SPACE_MARGIN_M = 0.15


def a1m8_ranges(ranges: np.ndarray, advertised_min: float, advertised_max: float
                ) -> tuple[np.ndarray, float, int] | None:
    """Apply the A1M8 measuring range without making a short hit a clearing ray."""
    if not all(math.isfinite(v) for v in (advertised_min, advertised_max)):
        return None
    minimum = max(A1M8_MIN_RANGE_M, advertised_min)
    if not 0 <= advertised_min < advertised_max or advertised_max <= minimum:
        return None
    finite = np.isfinite(ranges)
    if not np.any(finite & (ranges >= minimum) & (ranges < advertised_max)):
        # Collision Monitor must be able to time out on unusable scans.
        return None
    short = finite & (ranges > 0) & (ranges < minimum)
    normalized = ranges.copy()
    # Below range_min is an invalid beam. +inf can be interpreted as a
    # clear ray out to max range by consumers configured to accept infinity.
    normalized[short] = 0.0
    return normalized, minimum, int(np.count_nonzero(short))


def live_scan_range(config: dict) -> tuple[float, float] | None:
    """Filter temporary obstacles only where both Nav2 obstacle layers use raw scans."""
    minimum = 0.0
    maximum = math.inf
    for name in ("local_costmap", "global_costmap"):
        params = config.get(name, {}).get(name, {}).get("ros__parameters", {})
        layer = params.get("obstacle_layer", {})
        scan = layer.get("scan", {})
        if ("obstacle_layer" not in params.get("plugins", [])
                or not layer.get("enabled", True)
                or "scan" not in layer.get("observation_sources", "").split()
                or scan.get("topic") != "/scan" or scan.get("data_type") != "LaserScan"
                or not scan.get("marking") or not scan.get("clearing")):
            return None
        minimum = max(minimum, scan.get("obstacle_min_range", 0.0),
                      scan.get("raytrace_min_range", 0.0))
        maximum = min(maximum, scan.get("obstacle_max_range", 2.5),
                      scan.get("raytrace_max_range", 3.0))
    return (minimum, maximum) if math.isfinite(maximum) and minimum < maximum else None


def established_free(grid: Grid) -> np.ndarray:
    """Keep a margin around walls, unknown space, and map edges."""
    extent = math.ceil(FREE_SPACE_MARGIN_M / grid.resolution)
    return minimum_filter(grid.data == 0, size=2*extent+1, mode="constant", cval=0)


def in_established_free(
    points: np.ndarray, snapshots: tuple[tuple[Grid, np.ndarray], ...],
) -> np.ndarray:
    """Require free surroundings at the endpoint in both recent map updates."""
    result = np.ones(len(points), dtype=bool)
    for grid, mask in snapshots:
        rows, cols = grid.cells(points).T
        h, w = mask.shape
        inside = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
        known_free = np.zeros(len(points), dtype=bool)
        known_free[inside] = mask[rows[inside], cols[inside]]
        result &= known_free
    return result


def peer_position_at(
    previous: tuple[float, tuple[float, float]] | None,
    latest: tuple[float, tuple[float, float]],
    scan_at: float,
) -> tuple[float, float] | None:
    """Estimate the peer's XY at scan time from two recent, aligned samples."""
    latest_at, (x, y) = latest
    offset = scan_at - latest_at
    if abs(offset) <= 0.03:
        return x, y
    if previous is None or offset > 0.18:
        return None
    previous_at, (px, py) = previous
    dt = latest_at - previous_at
    if not 0.04 <= dt <= 0.40 or scan_at < previous_at:
        return None
    # A large frame jump is not a reliable estimate of wheel motion.
    if math.hypot(x - px, y - py) > 1.25 * dt:
        return None
    return x + (x - px) * offset / dt, y + (y - py) * offset / dt


def peer_returns(
    ranges: np.ndarray, angle_min: float, angle_increment: float,
    range_min: float, range_max: float, peer_xy: tuple[float, float], radius: float,
) -> np.ndarray:
    """Exclude only valid endpoints inside the peer disk, regardless of cluster size."""
    hits = np.zeros(len(ranges), dtype=bool)
    x, y = peer_xy
    if (not all(math.isfinite(v) for v in (x, y, radius, angle_min, angle_increment,
                                          range_min, range_max))
            or radius <= 0 or not 0 <= range_min < range_max or angle_increment == 0):
        return hits
    indices = np.flatnonzero(np.isfinite(ranges) & (ranges > 0)
                             & (ranges >= range_min) & (ranges <= range_max))
    angles = angle_min + indices * angle_increment
    valid = ranges[indices]
    dx, dy = valid * np.cos(angles) - x, valid * np.sin(angles) - y
    hits[indices] = dx**2 + dy**2 <= radius**2 + 1e-12
    return hits
