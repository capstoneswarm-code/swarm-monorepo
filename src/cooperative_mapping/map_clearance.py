"""Local scan evidence for deciding whether mapped obstacles are still present."""
import math

import numpy as np
from scipy.spatial import cKDTree

from core import Grid

CLEARANCE_MEMORY_S = 5.0


def scan_corroborates_clearance(
    ranges: np.ndarray, angle_increment: float, range_min: float, range_max: float,
    required_range: float,
) -> bool:
    """Require full angular coverage and no close hit; never treat invalid rays as free."""
    span = abs(angle_increment)
    if not (0 < span <= 0.1 and math.isfinite(range_min)
            and math.isfinite(range_max) and range_min < required_range < range_max
            and abs(len(ranges)*span-math.tau) <= 0.10):
        return False
    valid = np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max) & (ranges > 0)
    if np.any(valid & (ranges <= required_range)):
        return False
    observed = np.flatnonzero(valid)
    return bool(len(observed) and np.diff(
        np.r_[observed, observed[0]+len(ranges)]).max()*span <= 0.12)


def cell_values(grid: Grid, points: np.ndarray) -> np.ndarray:
    cells = grid.cells(points)
    rows, cols = cells.T
    height, width = grid.data.shape
    known = (rows >= 0) & (rows < height) & (cols >= 0) & (cols < width)
    values = np.full(len(points), -1, dtype=np.int8)
    values[known] = grid.data[rows[known], cols[known]]
    return values


def peer_only_body_cells(shared: Grid, local: Grid, position: tuple, radius: float) -> np.ndarray:
    """Find cells touching the body where every overlapping local cell is free."""
    x, y = position[:2]
    row, col = shared.cells(np.array([[x, y]]))[0]
    h, w = shared.data.shape
    res = shared.resolution
    span = math.ceil(radius/res)+1
    r0, r1 = max(0, row-span), min(h, row+span+1)
    c0, c1 = max(0, col-span), min(w, col+span+1)
    if r0 >= r1 or c0 >= c1:
        return np.empty((0, 2), dtype=int)
    rows, cols = np.nonzero(shared.data[r0:r1, c0:c1] >= 65)
    rows, cols = rows+r0, cols+c0
    centers = shared.points(rows, cols)
    offset = np.maximum(np.abs(centers-(x, y))-res/2, 0.0)
    close = np.linalg.norm(offset, axis=1) <= radius
    points = centers[close]
    if not len(points):
        return np.empty((0, 2), dtype=int)
    # Merely sharing an edge with a neighboring cell is not overlap.
    half = res*(0.5-1e-7)
    # Fusion grids are axis-aligned. Check the range of local cells intersected
    # by the four corners, so even a finer or rotated local obstacle is kept.
    free = np.zeros(len(points), dtype=bool)
    corners = np.array([[-half, -half], [-half, half], [half, -half], [half, half]])
    local_cells = local.cells((points[:, None, :] + corners).reshape(-1, 2)).reshape(-1, 4, 2)
    height, width = local.data.shape
    for i, (lo, hi) in enumerate(zip(local_cells.min(axis=1), local_cells.max(axis=1))):
        if lo[0] >= 0 and lo[1] >= 0 and hi[0] < height and hi[1] < width:
            free[i] = np.all(local.data[lo[0]:hi[0]+1, lo[1]:hi[1]+1] == 0)
    return np.column_stack((rows[close][free], cols[close][free]))


def observed_free_cells(
    corners: np.ndarray, ranges: np.ndarray, angle_min: float, angle_increment: float,
    range_min: float, range_max: float,
) -> np.ndarray:
    """Confirm a cell only if its whole angular span has returns beyond it."""
    result = np.zeros(len(corners), dtype=bool)
    step = abs(angle_increment)
    if (not all(math.isfinite(v) for v in (angle_min, step, range_min, range_max))
            or not 0 < step < 0.12 or not 0 <= range_min < range_max):
        return result
    angles = np.mod(angle_min+np.arange(len(ranges))*angle_increment, math.tau)
    order = np.argsort(angles)
    angles, ranges = angles[order], ranges[order]
    angles = np.concatenate((angles-math.tau, angles, angles+math.tau))
    ranges = np.tile(ranges, 3)
    for i, points in enumerate(corners):
        center = points.mean(axis=0)
        distance = np.linalg.norm(points, axis=1)
        if np.linalg.norm(center) <= distance.max()-distance.min()+range_min:
            continue
        heading = math.atan2(center[1], center[0]) % math.tau
        bearings = np.arctan2(points[:, 1], points[:, 0])-heading
        bearings = np.arctan2(np.sin(bearings), np.cos(bearings))
        lo, hi = heading+bearings.min(), heading+bearings.max()
        left = np.searchsorted(angles, lo, side="right")-1
        right = np.searchsorted(angles, hi)
        if left < 0 or right >= len(angles):
            continue
        beams = ranges[left:right+1]
        if (len(beams) >= 3 and lo-angles[left] <= step+1e-6 and angles[right]-hi <= step+1e-6
                and np.all(np.diff(angles[left:right+1]) <= step+1e-6)
                and np.all(np.isfinite(beams) & (beams <= range_max)
                           & (beams > distance.max()+0.07))):
            result[i] = True
    return result


def nearby_occupied_cells(grid: Grid, position: tuple, radius: float) -> np.ndarray:
    row, col = grid.cells(np.array([position[:2]]))[0]
    extent = math.ceil(radius/grid.resolution)+1
    h, w = grid.data.shape
    lo_r, hi_r = max(0, row-extent), min(h, row+extent+1)
    lo_c, hi_c = max(0, col-extent), min(w, col+extent+1)
    if lo_r >= hi_r or lo_c >= hi_c:
        return np.empty((0, 2), dtype=int)
    rows, cols = np.nonzero(grid.data[lo_r:hi_r, lo_c:hi_c] >= 65)
    rows, cols = rows+lo_r, cols+lo_c
    close = np.linalg.norm(grid.points(rows, cols)-position[:2], axis=1) <= radius
    return np.column_stack((rows[close], cols[close]))


def cell_corners(grid: Grid, cells: np.ndarray) -> np.ndarray:
    half = grid.resolution/2
    corners = np.array([[-half, -half], [-half, half], [half, -half], [half, half]])
    c, s = math.cos(grid.yaw), math.sin(grid.yaw)
    return grid.points(*cells.T)[:, None, :] + corners @ np.array([[c, s], [-s, c]])


class RecentFreeEvidence:
    """Remember recently verified cells in world coordinates while no new hit contradicts them."""

    def __init__(self) -> None:
        self.cells: dict[tuple[int, int], float] = {}
        self.frame: tuple | None = None

    def apply(self, grid: Grid, candidates: np.ndarray, clear: np.ndarray, hits: np.ndarray,
              now: float, frame: tuple, peer: tuple | None = None) -> np.ndarray:
        """Return only occupied candidates with recent free evidence and no hit veto."""
        res = grid.resolution
        c, s = math.cos(grid.yaw), math.sin(grid.yaw)
        u, v = (c*grid.x+s*grid.y)/res, (-s*grid.x+c*grid.y)/res
        shift = np.rint((v, u)).astype(int)
        # Keep neighbor cells distinct and invalidate evidence if the previous
        # lattice no longer describes the same areas in the map.
        frame = (res, grid.yaw, round(v-shift[0], 6), round(u-shift[1], 6), *frame)
        if self.frame != frame:
            self.cells.clear()
            self.frame = frame
        self.cells = {key: expiry for key, expiry in self.cells.items() if expiry > now}
        points = grid.points(*candidates.T)
        keys = candidates+shift
        veto = np.zeros(len(candidates), dtype=bool)
        if len(hits) and len(candidates):
            veto |= cKDTree(hits).query(points)[0] <= res/math.sqrt(2)+0.045
        if peer is not None:
            veto |= np.linalg.norm(points-peer[:2], axis=1) <= peer[2]+0.20+res/math.sqrt(2)
        keep = np.zeros(len(candidates), dtype=bool)
        for index, pair in enumerate(keys):
            key = tuple(pair)
            if veto[index]:
                self.cells.pop(key, None)
                continue
            if clear[index]:
                self.cells[key] = now+CLEARANCE_MEMORY_S
            keep[index] = key in self.cells
        return candidates[keep]
