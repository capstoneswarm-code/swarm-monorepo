"""Prefer a different approach after a concrete navigation failure."""
import math

import numpy as np


class ApproachHistory:
    """Recent failure costs, anchored to the robot's position with no time gate."""

    def __init__(self) -> None:
        self.anchor = None
        self.sites = []
        self.last_grid_failure = None
        self.collision_count = 0
        self.planner_failure_count = 0
        self.last_blocked_goal = None

    def reset(self) -> None:
        self.anchor = None
        self.sites.clear()
        self.last_grid_failure = None
        self.collision_count = 0
        self.planner_failure_count = 0
        self.last_blocked_goal = None

    def at(self, x: float, y: float) -> tuple:
        if self.anchor and math.dist(self.anchor, (x, y)) >= 0.40:
            self.reset()
        return tuple(self.sites)

    def failed(self, robot: tuple, goal: tuple, revision: int, *, collision=False, planner_failure=False) -> None:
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
        if collision or planner_failure:
            self.last_blocked_goal = goal

    def blocked_nearby(self) -> bool:
        return self.collision_count + self.planner_failure_count >= 2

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
    failed_goal: tuple,
    visited: tuple,
    allow_candidates,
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
    mask = free & (clearance >= radius+0.07) & (d >= 0.70) & (d <= 1.40)
    mask &= (xs-failed_goal[0])**2 + (ys-failed_goal[1])**2 >= 0.25**2
    for rx, ry in visited:
        mask &= (xs-rx)**2 + (ys-ry)**2 >= 0.50**2
    mask = allow_candidates(mask, crop_geometry)
    if not mask.any():
        return None
    avoid_heading = math.atan2(failed_goal[1]-y, failed_goal[0]-x)
    bearings = np.arctan2(ys-y, xs-x)
    # Prefer moving to the middle of known free space and changing the
    # approach angle, while still allowing a short move along the same route.
    score = (1.8*np.minimum(clearance, 0.65) - 0.5*np.abs(d-0.95)
             - 0.35*np.cos(bearings-avoid_heading))
    i, j = np.unravel_index(np.argmax(np.where(mask, score, -np.inf)), mask.shape)
    return float(xs[i, j]), float(ys[i, j]), float(bearings[i, j])
