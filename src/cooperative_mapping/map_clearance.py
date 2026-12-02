"""Apply the saved start clearance to the static navigation map."""
import math

import numpy as np

from core import Grid


def cell_values(grid: Grid, points: np.ndarray) -> np.ndarray:
    cells = grid.cells(points)
    rows, cols = cells.T
    height, width = grid.data.shape
    known = (rows >= 0) & (rows < height) & (cols >= 0) & (cols < width)
    values = np.full(len(points), -1, dtype=np.int8)
    values[known] = grid.data[rows[known], cols[known]]
    return values


def home_clear_cells(
    grid: Grid, position: tuple[float, float], radius: float,
) -> np.ndarray:
    """Rasterize the saved start disk around the same cell Nav2 plans to."""
    row, col = grid.cells(np.array([position]))[0]
    extent = math.ceil(radius / grid.resolution)
    height, width = grid.data.shape
    r0, r1 = max(0, row - extent), min(height, row + extent + 1)
    c0, c1 = max(0, col - extent), min(width, col + extent + 1)
    if r0 >= r1 or c0 >= c1:
        return np.empty((0, 2), dtype=int)
    rows, cols = np.nonzero(grid.data[r0:r1, c0:c1] != 0)
    rows, cols = rows + r0, cols + c0
    inside = ((rows-row)**2 + (cols-col)**2)*grid.resolution**2 <= radius**2 + 1e-12
    return np.column_stack((rows[inside], cols[inside]))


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
