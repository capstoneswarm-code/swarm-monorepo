"""Find LiDAR returns attributable to a registered peer for SLAM only."""
import math

import numpy as np


MAPPING_SCAN_TOPIC = "/swarm/mapping_scan"


def peer_returns(
    ranges: np.ndarray, angle_min: float, angle_increment: float,
    range_min: float, range_max: float, peer_xy: tuple[float, float], radius: float,
) -> np.ndarray:
    """Match a cluster on the visible side of the peer's physical disk."""
    empty = np.zeros(len(ranges), dtype=bool)
    x, y = peer_xy
    distance = math.hypot(x, y)
    if (not all(math.isfinite(v) for v in (distance, radius, angle_min, angle_increment,
                                          range_min, range_max))
            or not 0.03 <= radius <= 1.0 or not radius+0.20 < distance < 3.0):
        return empty
    angles = angle_min + np.arange(len(ranges))*angle_increment
    ahead = x*np.cos(angles) + y*np.sin(angles)
    lateral = x*np.sin(angles) - y*np.cos(angles)
    chord = np.sqrt(np.maximum(radius**2 - lateral**2, 0.0))
    valid = np.isfinite(ranges) & (ranges > range_min) & (ranges < range_max)
    # Check the return's depth too. An obstacle in front of the peer or a wall
    # visible farther back on the same bearing must stay in the map scan.
    hits = (valid & (ahead > 0) & (np.abs(lateral) <= radius)
            & (ranges >= ahead-chord-0.025) & (ranges <= ahead+0.025))
    if np.count_nonzero(hits) < 3:
        return empty
    return hits
