"""Rank frontier approaches against the peer's route in a shared map frame."""
import math

import numpy as np

from core import Grid, separation_mask


class FrontierProgress:
    """Track new ground toward a frontier, rather than distance driven."""

    def __init__(self) -> None:
        self.since: float | None = None
        self.best_goal = math.inf
        self.best_route = math.inf

    def stalled(self, position: tuple, goal: tuple, path: list, now: float) -> bool:
        distance = math.dist(position, goal[:2])
        if distance > 2.0:
            self.__init__()
            return False
        remaining = math.inf
        if len(path) >= 2:
            xy = np.asarray(path)
            offset = np.linalg.norm(xy-position, axis=1)
            nearest = int(np.argmin(offset))
            if offset[nearest] <= 0.35:
                remaining = float(offset[nearest] + np.linalg.norm(
                    np.diff(xy[nearest:], axis=0), axis=1).sum())
        if (self.since is None or distance <= self.best_goal-0.15
                or remaining < self.best_route-0.15):
            self.since = now
            self.best_goal = min(distance, self.best_goal)
            self.best_route = min(remaining, self.best_route)
        return now-self.since >= 25.0


def approach_still_occupied(marker: dict | None, position: list | tuple | None) -> bool:
    """Keep a handoff on hold only while the former owner is near the failed approach."""
    return bool(marker and position and math.dist(position[:2], marker['at'][:2]) < 0.65)


def detour_waypoint(
    reachable: np.ndarray, geometry: tuple, start: tuple, goal: tuple,
    failed_path: list[tuple], peer_pose: list | None = None, peer_path: list | None = None,
) -> tuple[float, float, float] | None:
    """Select a waypoint in the connected component, off the failed path."""
    rows, cols = np.nonzero(reachable)
    res, ox, oy, yaw = geometry
    dx, dy = start[0]-ox, start[1]-oy
    c, s = math.cos(yaw), math.sin(yaw)
    gx, gy = goal[0]-ox, goal[1]-oy
    goal_col = math.floor((c*gx+s*gy)/res)
    goal_row = math.floor((-s*gx+c*gy)/res)
    if (not 0 <= goal_row < reachable.shape[0] or not 0 <= goal_col < reachable.shape[1]
            or not reachable[goal_row, goal_col]):
        return None
    col, row = (c*dx+s*dy)/res, (-s*dx+c*dy)/res
    nearby = (abs(rows+0.5-row) <= 2.0/res) & (abs(cols+0.5-col) <= 2.0/res)
    xy = Grid(np.zeros((1, 1), dtype=np.int8), *geometry).points(rows[nearby], cols[nearby])
    if not len(xy) or len(failed_path) < 2:
        return None
    offset = np.full(len(xy), np.inf)
    for a, b in zip(failed_path, failed_path[1:]):
        ray = np.asarray(b)-a
        relative = xy-a
        projection = np.clip(relative @ ray / max(float(ray @ ray), 1e-12), 0.0, 1.0)
        np.minimum(offset, np.linalg.norm(relative-projection[:, None]*ray, axis=1), out=offset)
    from_start = np.linalg.norm(xy-start[:2], axis=1)
    to_goal = np.linalg.norm(xy-goal[:2], axis=1)
    allowed = (offset >= 0.35) & (from_start >= 0.45) & (from_start <= 2.0) & (to_goal >= 0.35)
    if peer_pose is not None:
        allowed &= np.linalg.norm(xy-peer_pose[:2], axis=1) >= 1.0
    if not allowed.any():
        return None
    score = (from_start+to_goal-0.3*np.minimum(offset, 0.80)
             + crossing_cost(xy[:, 0], xy[:, 1], start[:2], peer_path))
    x, y = xy[int(np.argmin(np.where(allowed, score, np.inf)))]
    return float(x), float(y), math.atan2(goal[1]-y, goal[0]-x)


class PeerRouteBlock:
    """Remember rejected routes until either robot changes position."""

    def __init__(self) -> None:
        self.anchor: tuple | None = None
        self.goals: list[tuple] = []

    def active(self, local: tuple | list, peer: tuple | list) -> bool:
        if self.anchor is None:
            return False
        before, other_before = self.anchor
        if math.dist(local[:2], before) >= 0.14 or math.dist(peer[:2], other_before) >= 0.14:
            self.anchor = None
            self.goals.clear()
            return False
        return True

    def remember(self, local: tuple | list, peer: tuple | list, goal: tuple | list) -> None:
        if not self.active(local, peer):
            self.anchor = tuple(local[:2]), tuple(peer[:2])
        site = tuple(goal[:2])
        if site not in self.goals:
            # Keep each failed area for this encounter, even if SLAM redraws the grid.
            self.goals.append(site)

    def alternatives(self, mask: np.ndarray, geometry: tuple, local: tuple | list,
                     peer: tuple | list) -> np.ndarray:
        """Only retry outward bearings while the same encounter is blocking progress."""
        if not self.active(local, peer):
            return mask
        result = mask.copy()
        for site in self.goals:
            result = separation_mask(result, geometry, site, 0.35)
        rows, cols = np.nonzero(result)
        points = Grid(np.zeros((1, 1), dtype=np.int8), *geometry).points(rows, cols)
        start = np.asarray(local[:2])
        toward = (points-start) @ (np.asarray(peer[:2])-start) > 0.0
        result[rows[toward], cols[toward]] = False
        return result


def remaining_route(points, position, goal):
    if not position or not goal:
        return None
    xy = np.asarray(points or [], dtype=float)
    # Never score a stale plan for the previous goal.
    if xy.ndim != 2 or xy.shape[1] != 2 or len(xy) < 2 or not np.isfinite(xy).all():
        return [position[:2], goal[:2]]
    if np.linalg.norm(xy[-1]-goal[:2]) > 0.55:
        return [position[:2], goal[:2]]
    i = np.argmin(np.sum((xy-position[:2])**2, axis=1))
    xy = xy[i:]
    if len(xy) > 32:
        xy = xy[np.linspace(0, len(xy)-1, 32, dtype=int)]
    return [position[:2], *xy.tolist()]


def crossing_cost(xs, ys, start, peer_path, clearance=0.60):
    """Soft penalty for candidate approach chords close to a peer path."""
    result = np.zeros_like(xs, dtype=float)
    if not peer_path or len(peer_path) < 2:
        return result
    x, y = start
    u, v = xs-x, ys-y
    length2 = u*u + v*v

    def point_to_candidate(px, py):
        t = np.clip(((px-x)*u+(py-y)*v)/np.maximum(length2, 1e-12), 0, 1)
        return np.hypot(px-x-t*u, py-y-t*v)

    for (a,b), (c,d) in zip(peer_path, peer_path[1:]):
        h,k = c-a,d-b
        size = h*h+k*k
        if size < 1e-8:
            continue
        t = np.clip(((xs-a)*h+(ys-b)*k)/size,0,1)
        endpoint = np.hypot(xs-a-t*h, ys-b-t*k)
        # A proper interior intersection gets zero clearance; collinear contact
        # is covered by endpoint-to-segment distances.
        cross0 = u*(b-y)-v*(a-x)
        cross1 = u*(d-y)-v*(c-x)
        cross2 = h*(y-b)-k*(x-a)
        cross3 = h*(ys-b)-k*(xs-a)
        intersect = (cross0*cross1 < 0) & (cross2*cross3 < 0)
        # The candidate's start is shared by every choice: don't penalize
        # paths merely for beginning near a peer at a junction.
        distance = np.where(intersect, 0, np.minimum(
            endpoint, np.minimum(point_to_candidate(a,b),point_to_candidate(c,d))))
        np.maximum(result, 5.0*np.maximum(0,1-distance/clearance), out=result)
    return result
