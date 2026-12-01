"""Map and swept-rectangle checks for differential-drive frontier preflights."""

import math
from collections.abc import Iterable, Sequence

import numpy as np

Pose = tuple[float, float, float]
Extents = tuple[float, float, float, float]
Geometry = tuple[float, float, float, float]


def angle_delta(end: float, start: float) -> float:
    return math.atan2(math.sin(end - start), math.cos(end - start))


class FootprintGrid:
    """Test every grid square touched by the axle-relative rectangle, including its interior."""

    def __init__(self, free: np.ndarray, geometry: Geometry):
        self.free = free
        self.res, self.ox, self.oy, self.yaw = geometry
        self.cos, self.sin = math.cos(self.yaw), math.sin(self.yaw)

    def fits(self, pose: Pose, extents: Extents, margin: float = 0.0) -> bool:
        x, y, yaw = pose
        dx, dy = x - self.ox, y - self.oy
        u, v = self.cos * dx + self.sin * dy, -self.sin * dx + self.cos * dy
        c, s = math.cos(yaw - self.yaw), math.sin(yaw - self.yaw)
        front, rear, left, right = extents
        # Offset from the axle to the geometric centre in the grid's axes.
        u += (c * (front - rear) - s * (left - right)) / 2
        v += (s * (front - rear) + c * (left - right)) / 2
        a, b = (front + rear) / 2 + margin, (left + right) / 2 + margin
        ex, ey = abs(c) * a + abs(s) * b, abs(s) * a + abs(c) * b
        epsilon = 1e-10  # Closed boundaries: contact with an occupied cell counts.
        j0, j1 = math.floor((u-ex-epsilon)/self.res), math.floor((u+ex+epsilon)/self.res)
        i0, i1 = math.floor((v-ey-epsilon)/self.res), math.floor((v+ey+epsilon)/self.res)
        if j0 < 0 or i0 < 0 or j1 >= self.free.shape[1] or i1 >= self.free.shape[0]:
            return False
        window = self.free[i0:i1+1, j0:j1+1]
        if window.all():
            return True
        rows, cols = np.nonzero(~window)
        gx = (cols + j0 + 0.5) * self.res - u
        gy = (rows + i0 + 0.5) * self.res - v
        # The bounding window covers the grid axes. These are the other two
        # separating axes of a square and an oriented rectangle.
        half_cell = self.res * (abs(c) + abs(s)) / 2 + epsilon
        overlap = (np.abs(c*gx + s*gy) <= a + half_cell) & (np.abs(-s*gx + c*gy) <= b + half_cell)
        return not overlap.any()


def pose_fits(pose: Pose, extents: Extents, grids: Sequence[FootprintGrid], margin: float = 0.0) -> bool:
    return all(grid.fits(pose, extents, margin) for grid in grids)


def fitting_headings(x: float, y: float, start: Pose, angles: Sequence[float],
                     extents: Extents, grids: Sequence[FootprintGrid]) -> list[Pose]:
    bearing = math.atan2(y - start[1], x - start[0])
    # Try approach and current headings first, then headings along cross-corridors.
    targets = [bearing, start[2], bearing + math.pi, bearing + math.pi/2, bearing - math.pi/2]
    nearest = [min(angles, key=lambda h: abs(angle_delta(h, target))) for target in targets]
    ordered = dict.fromkeys([*nearest, *sorted(angles, key=lambda h: abs(angle_delta(h, bearing)))])
    result = []
    for heading in ordered:
        pose = (x, y, heading)
        if pose_fits(pose, extents, grids):
            result.append(pose)
            if len(result) == 4:
                break
    return result


def swept_path_fits(poses: Iterable[Pose], extents: Extents, grids: Sequence[FootprintGrid]) -> bool:
    """Enclose the sweep between poses, including pure pivots at identical x/y."""
    poses = iter(poses)
    start = next(poses, None)
    if start is None or not pose_fits(start, extents, grids):
        return False
    radius = math.hypot(max(extents[:2]), max(extents[2:]))
    step = min(grid.res for grid in grids) / 2
    for end in poses:
        dx, dy = end[0] - start[0], end[1] - start[1]
        turn = angle_delta(end[2], start[2])
        travel = math.hypot(dx, dy) + radius * abs(turn)
        if travel:
            if not pose_fits(end, extents, grids):
                return False
            count = max(1, math.ceil(travel / step))
            # Any body point moves at most this far from its interval midpoint.
            margin = travel / (2 * count)
            for index in range(count):
                t = (index + 0.5) / count
                mid = (start[0] + t*dx, start[1] + t*dy, start[2] + t*turn)
                if not pose_fits(mid, extents, grids, margin):
                    return False
        start = end
    return True


def plan_poses(path, start: Pose, goal: Pose, tolerance: float) -> list[Pose]:
    """Require a finite, map-frame path joining the live start and requested goal."""
    if path.header.frame_id != "map" or not 1 <= len(path.poses) <= 8192:
        return []
    result = []
    for item in path.poses:
        p, q = item.pose.position, item.pose.orientation
        if item.header.frame_id not in ("", "map") or not all(
            math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w)
        ) or abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) > .01:
            return []
        result.append((p.x, p.y, math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))))
    if math.dist(start[:2], result[0][:2]) > .05 or math.dist(result[-1][:2], goal[:2]) > tolerance:
        return []
    if math.dist(start[:2], goal[:2]) > tolerance and math.dist(result[0][:2], result[-1][:2]) < .01:
        return []
    return [start, *result, goal]
