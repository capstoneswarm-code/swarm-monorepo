"""Find LiDAR endpoints inside the aligned peer's navigation footprint for SLAM only."""
import math

import numpy as np


MAPPING_SCAN_TOPIC = "/swarm/mapping_scan"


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
