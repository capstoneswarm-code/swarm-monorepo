"""Local scan-to-peer-submap constraints for a two-submap SLAM graph."""
import math

import numpy as np
from scipy.spatial import cKDTree

from core import Grid, angle_delta, near_transform, rigid_fit, transform


def compose(a: tuple, b: tuple) -> tuple:
    """Return T_a @ T_b."""
    x, y = transform([b[:2]], a)[0]
    return float(x), float(y), angle_delta(a[2] + b[2], 0)


class ScanMatcher:
    """Trimmed rigid scan matching with overlap and 2D observability checks."""

    def __init__(self, target: Grid) -> None:
        self.grid = target
        rows, cols = np.nonzero(target.data >= 65)
        points = target.points(rows, cols)
        # A bounded metric sample keeps small-resolution grids cheap.
        if len(points):
            _, indices = np.unique(np.floor(points / 0.035).astype(int), axis=0,
                                   return_index=True)
            points = points[indices]
        self.points = points
        self.tree = cKDTree(points)

    def fit(self, scan_local: np.ndarray, initial: tuple) -> tuple | None:
        if len(self.points) < 60 or len(scan_local) < 60:
            return None
        start = transform(scan_local, initial)
        first, _ = self.tree.query(start)
        keep = first < 0.25
        if np.count_nonzero(keep) < max(60, 0.40 * len(start)):
            return None
        samples = scan_local[keep]
        pose = initial
        for _ in range(18):
            dist, indices = self.tree.query(transform(samples, pose))
            good = dist <= min(0.20, max(0.05, float(np.quantile(dist, 0.85))))
            if np.count_nonzero(good) < 50:
                return None
            matched = self.points[indices[good]]
            if np.linalg.eigvalsh(np.cov(matched.T))[0] < 0.05:
                return None  # A straight wall cannot constrain this match.
            # Parallel hallway walls may have good point spread but no constraint
            # along the hallway. Require multiple observed surface directions.
            _, neighbors = self.tree.query(matched, k=9)
            near = self.points[neighbors]
            centered = near - near.mean(axis=1, keepdims=True)
            values, axes = np.linalg.eigh(centered.transpose(0, 2, 1) @ centered)
            lines = values[:, 1] > 5 * np.maximum(values[:, 0], 1e-9)
            normals = axes[lines, :, 0]
            if len(normals) < 30 or np.linalg.eigvalsh(normals.T @ normals)[0] < 0.12 * len(normals):
                return None
            trial = rigid_fit(samples[good], matched)
            if not near_transform(trial, initial):
                return None
            converged = (math.dist(trial[:2], pose[:2]) < 0.001
                         and abs(angle_delta(trial[2], pose[2])) < 0.001)
            pose = trial
            if converged:
                break
        after, _ = self.tree.query(transform(samples, pose))
        before = float(np.median(first[keep]))
        error = float(np.median(after))
        if error > 0.075 or np.mean(after < 0.13) < 0.75 or error > before + 0.005:
            return None
        return pose


def consensus(prior: tuple, local: tuple, remote: tuple) -> tuple | None:
    """Fuse reciprocal loop-closure edges in one convention with a damped update."""
    if any(not near_transform(p, prior) for p in (local, remote)):
        return None
    if (math.dist(local[:2], remote[:2]) > 0.12
            or abs(angle_delta(local[2], remote[2])) > 0.05):
        return None
    # Shared graph gauge: swarm1 is fixed; estimate the swarm2 submap pose.
    return (
        0.5 * prior[0] + 0.25 * (local[0] + remote[0]),
        0.5 * prior[1] + 0.25 * (local[1] + remote[1]),
        angle_delta(prior[2] + 0.25 * (angle_delta(local[2], prior[2])
                                      + angle_delta(remote[2], prior[2])), 0),
    )



def worthwhile_refinement(prior: tuple, refined: tuple) -> bool:
    """Avoid map-frame churn for corrections smaller than roughly a map cell."""
    return (math.dist(prior[:2], refined[:2]) >= 0.025
            or abs(angle_delta(refined[2], prior[2])) >= 0.005)
