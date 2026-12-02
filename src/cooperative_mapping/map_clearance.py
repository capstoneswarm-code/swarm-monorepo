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
    """Return non-free cells whose centers are inside the fixed start disk."""
    row, col = grid.cells(np.array([position]))[0]
    extent = math.ceil(radius / grid.resolution)
    height, width = grid.data.shape
    r0, r1 = max(0, row - extent), min(height, row + extent + 1)
    c0, c1 = max(0, col - extent), min(width, col + extent + 1)
    if r0 >= r1 or c0 >= c1:
        return np.empty((0, 2), dtype=int)
    rows, cols = np.nonzero(grid.data[r0:r1, c0:c1] != 0)
    rows, cols = rows + r0, cols + c0
    offset = grid.points(rows, cols) - position
    inside = np.sum(offset**2, axis=1) <= radius**2 + 1e-12
    return np.column_stack((rows[inside], cols[inside]))
