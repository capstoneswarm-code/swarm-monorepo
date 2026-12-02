"""Prefer a different approach after a concrete navigation failure."""
import math

import numpy as np

from motion_policy import RETREAT_DISTANCE, away_component


def straight_retreat(grid: np.ndarray, geometry: tuple, pose: tuple, peer: list,
                     radius: float, distance: float = RETREAT_DISTANCE
                     ) -> tuple[tuple[float, float, float], int] | None:
    """Find an outward heading with a known-free swept footprint along it."""
    res, ox, oy, yaw = geometry
    x, y, heading = pose
    c, s = math.cos(yaw), math.sin(yaw)
    u = (c*(x-ox)+s*(y-oy))/res
    v = (-s*(x-ox)+c*(y-oy))/res
    r0, c0 = math.floor(v), math.floor(u)
    pad = math.ceil((distance+radius+0.05)/res)+2
    r0, r1 = max(0, r0-pad), min(grid.shape[0], r0+pad+1)
    c0, c1 = max(0, c0-pad), min(grid.shape[1], c0+pad+1)
    if r0 >= r1 or c0 >= c1:
        return None
    # Include the extent of any cell intersecting the swept disk.
    margin = (radius+0.02)/res+math.sqrt(0.5)
    rows, cols = np.ogrid[r0:r1, c0:c1]
    for direction in (1, -1):
        if away_component(pose, peer, direction) < 0.5:
            continue
        du = direction * math.cos(heading-yaw)*distance/res
        dv = direction * math.sin(heading-yaw)*distance/res
        if (min(u, u+du) < margin or max(u, u+du) > grid.shape[1]-margin
                or min(v, v+dv) < margin or max(v, v+dv) > grid.shape[0]-margin):
            continue
        dx, dy = cols+0.5-u, rows+0.5-v
        travel = np.clip((dx*du+dy*dv)/(du*du+dv*dv), 0.0, 1.0)
        swept = (dx-travel*du)**2+(dy-travel*dv)**2 <= margin**2
        if not np.any(swept & (grid[r0:r1, c0:c1] != 0)):
            return (x+direction*distance*math.cos(heading),
                    y+direction*distance*math.sin(heading), heading), direction
    return None


class ApproachHistory:
    """Recent failure costs, anchored to the robot's position with no time gate."""

    def __init__(self) -> None:
        self.anchor = None
        self.sites = []
        self.reposition_sites: list[tuple[float, float]] = []
        self.last_grid_failure = None
        self.collision_count = 0
        self.planner_failure_count = 0
        self.stalled = False
        self.last_blocked_goal = None

    def reset(self) -> None:
        self.anchor = None
        self.sites.clear()
        self.reposition_sites.clear()
        self.last_grid_failure = None
        self.collision_count = 0
        self.planner_failure_count = 0
        self.stalled = False
        self.last_blocked_goal = None

    def at(self, x: float, y: float) -> tuple:
        if self.anchor and math.dist(self.anchor, (x, y)) >= 0.40:
            self.reset()
        return tuple(self.sites)

    def failed(self, robot: tuple, goal: tuple, revision: int, *, collision=False,
               planner_failure=False, stalled=False) -> None:
        self.at(*robot)
        if self.anchor is None:
            self.anchor = robot
        if not any(math.dist(goal, site) < 0.08 for site in self.sites):
            self.sites.append(goal)
        self.sites = self.sites[-8:]
        self.last_grid_failure = goal, revision
        if collision:
            self.collision_count += 1
        if planner_failure:
            self.planner_failure_count += 1
        self.stalled |= stalled
        if collision or planner_failure or stalled:
            self.last_blocked_goal = goal

    def blocked_nearby(self) -> bool:
        return self.stalled or self.collision_count + self.planner_failure_count >= 2

    def reposition_failed(self, robot: tuple, goal: tuple[float, float]) -> None:
        """Remember attempted fallback destinations at this start, without a time limit."""
        self.at(*robot)
        if self.anchor is None:
            self.anchor = robot
        if goal not in self.reposition_sites:
            self.reposition_sites.append(goal)

    def needs_reposition(self, goal: tuple | None, revision: int) -> bool:
        return goal is not None and (
            self.blocked_nearby() or self.repeats_failed_approach(goal, revision)
        )

    def repeats_failed_approach(self, goal: tuple | None, revision: int) -> bool:
        if goal is None or self.last_grid_failure is None:
            return False
        failed, failed_revision = self.last_grid_failure
        return revision == failed_revision and math.dist(goal[:2], failed) < 0.12


def retry_penalty(xs: np.ndarray, ys: np.ndarray, sites: tuple) -> np.ndarray:
    """Soft cost around previous approaches. No candidate becomes ineligible."""
    penalty = np.zeros_like(xs, dtype=float)
    for x, y in sites:
        squared_distance = (xs-x)**2 + (ys-y)**2
        penalty += 8.0 * np.exp(-squared_distance / (2*0.60**2))
    return penalty


def open_area_goal(
    grid: np.ndarray,
    geometry: tuple,
    robot: tuple,
    radius: float,
    failed_goal: tuple | None,
    visited: tuple,
    allow_candidates,
    *,
    min_distance: float = 0.70,
    change_view: bool = False,
) -> tuple | None:
    """Choose a nearby known-free, footprint-clear target accepted by the costmap."""
    from scipy import ndimage

    res, ox, oy, yaw = geometry
    x, y = robot
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = x-ox, y-oy
    col = math.floor((c*dx+s*dy)/res)
    row = math.floor((-s*dx+c*dy)/res)
    pad = math.ceil((1.4 + max(0.65, radius+0.10))/res)
    r0, r1 = max(0, row-pad), min(grid.shape[0], row+pad+1)
    c0, c1 = max(0, col-pad), min(grid.shape[1], col+pad+1)
    if r0 >= r1 or c0 >= c1:
        return None
    free = grid[r0:r1, c0:c1] == 0
    # Unknown cells, obstacles and the outside of the observed map are all
    # unavailable. A half-cell diagonal accounts for cell extent.
    clearance = ndimage.distance_transform_edt(
        np.pad(free, 1, constant_values=False))[1:-1, 1:-1] * res
    clearance -= res / math.sqrt(2)
    crop_x, crop_y = ox+res*(c*c0-s*r0), oy+res*(s*c0+c*r0)
    crop_geometry = (res, crop_x, crop_y, yaw)
    rows, cols = np.indices(free.shape)
    u, v = (cols+0.5)*res, (rows+0.5)*res
    xs, ys = crop_x+c*u-s*v, crop_y+s*u+c*v
    d = np.hypot(xs-x, ys-y)
    mask = free & (clearance >= radius+0.07) & (d >= min_distance) & (d <= 1.40)
    if failed_goal is not None:
        mask &= (xs-failed_goal[0])**2 + (ys-failed_goal[1])**2 >= 0.25**2
    for rx, ry in visited:
        mask &= (xs-rx)**2 + (ys-ry)**2 >= 0.50**2
    mask = allow_candidates(mask, crop_geometry)
    if not mask.any():
        return None
    bearings = np.arctan2(ys-y, xs-x)
    # Prefer moving to the middle of known free space and changing the
    # approach angle, while still allowing a short move along the same route.
    score = 1.8*np.minimum(clearance, 0.65) - 0.5*np.abs(d-0.95)
    if failed_goal is not None:
        avoid_heading = math.atan2(failed_goal[1]-y, failed_goal[0]-x)
        score -= 0.35*np.cos(bearings-avoid_heading)
        if change_view:
            # A sideways view of the blocked area is more useful than simply
            # moving farther away along the same sightline.
            view_heading = np.arctan2(ys-failed_goal[1], xs-failed_goal[0])
            score -= 0.65*np.cos(view_heading-avoid_heading-math.pi)
    i, j = np.unravel_index(np.argmax(np.where(mask, score, -np.inf)), mask.shape)
    return float(xs[i, j]), float(ys[i, j]), float(bearings[i, j])
