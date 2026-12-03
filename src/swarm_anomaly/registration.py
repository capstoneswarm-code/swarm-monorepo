"""Suggest a rigid alignment from occupied cells, or fit user-selected landmarks."""

from math import atan2, cos, hypot, sin

import numpy as np
from numpy.typing import NDArray
from scipy.spatial import cKDTree

from swarm_anomaly.alignment import RigidTransform
from swarm_anomaly.maps import OCCUPIED, OccupancyMap

Points = NDArray[np.float64]


def _rotation(angle: float) -> Points:
    return np.array([[cos(angle), -sin(angle)], [sin(angle), cos(angle)]])


def _fit(source: Points, target: Points) -> RigidTransform:
    s, t = source.mean(axis=0), target.mean(axis=0)
    a, b = source - s, target - t
    angle = atan2(float((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum()), float((a * b).sum()))
    x, y = t - _rotation(angle) @ s
    return RigidTransform(float(x), float(y), angle)


def landmark_fit(reference: Points, observed: Points, resolution: float) -> RigidTransform:
    for pair in (reference, observed):
        if pair.shape != (2, 2) or not np.isfinite(pair).all():
            raise ValueError("Select two matching corners on each map.")
    ref_span, obs_span = (float(np.linalg.norm(p[1] - p[0])) for p in (reference, observed))
    if min(ref_span, obs_span) < 3 * resolution:
        raise ValueError("Choose corners farther apart.")
    if abs(ref_span - obs_span) > max(3 * resolution, 0.1 * max(ref_span, obs_span)):
        raise ValueError("The two distances disagree. Pick the same corners in the same order.")
    return _fit(observed, reference)


def _walls(grid: OccupancyMap) -> Points:
    rows, cols = np.nonzero(grid.cells == OCCUPIED)
    step = max(1, int(np.ceil(len(rows) / 4500)))
    local = (np.column_stack((cols[::step], rows[::step])) + 0.5) * grid.resolution
    return local @ _rotation(grid.origin[2]).T + grid.origin[:2]


def _spectrum(points: Points, pitch: float) -> NDArray[np.complex128]:
    # Centre both point clouds before binning. Zero padding prevents wrapped matches.
    cells = np.rint(points / pitch).astype(int) + 128
    image = np.zeros((256, 256))
    image[cells[:, 1], cells[:, 0]] = 1
    return np.fft.rfft2(image) / np.sqrt(image.sum())


def suggest_alignment(reference: OccupancyMap, observed: OccupancyMap) -> RigidTransform | None:
    """Search rotations and translations, refine wall matches, reject competing fits."""
    target, source = _walls(reference), _walls(observed)
    if min(len(target), len(source)) < 12:
        return None
    tc, sc = [(p.max(axis=0) + p.min(axis=0)) / 2 for p in (target, source)]
    target, source = target - tc, source - sc
    cell = max(reference.resolution, observed.resolution)
    diameter = max(float(np.linalg.norm(np.ptp(p, axis=0))) for p in (target, source))
    pitch = max(cell, diameter / 100)
    target_spectrum = _spectrum(target, pitch)
    seeds = []
    for deg in range(-180, 180, 5):
        angle = float(np.deg2rad(deg))
        turned = source @ _rotation(angle).T
        corr = np.fft.irfft2(
            target_spectrum * _spectrum(turned, pitch).conj(), s=(256, 256), axes=(0, 1)
        )
        # Retain a competing translation even when it has the same orientation.
        for _ in range(2):
            row, col = np.unravel_index(corr.argmax(), corr.shape)
            shift = (np.array([col, row], dtype=float) + 128) % 256 - 128
            seeds.append((float(corr[row, col]), angle, shift * pitch))
            corr[np.ix_((row + np.arange(-3, 4)) % 256, (col + np.arange(-3, 4)) % 256)] = -1
    target_tree, source_tree = cKDTree(target), cKDTree(source)
    solutions = []
    poses = [(angle, offset) for _, angle, offset in sorted(seeds, key=lambda v: -v[0])[:12]]
    # Principal directions provide sub-bin starts when the two surveys cover the same shape.
    directions = [np.linalg.eigh(np.cov(p.T))[1][:, -1] for p in (target, source)]
    principal_angle = atan2(directions[0][1], directions[0][0]) - atan2(
        directions[1][1], directions[1][0]
    )
    for angle in (principal_angle, principal_angle + np.pi):
        poses.append((angle, target.mean(axis=0) - _rotation(angle) @ source.mean(axis=0)))
    for angle, offset in poses:
        for _ in range(24):
            moved = source @ _rotation(angle).T + offset
            dist, idx = target_tree.query(moved)
            keep = dist <= max(2.5 * cell, min(2 * pitch, np.quantile(dist, 0.65)))
            if keep.sum() < 8:
                break
            fit = _fit(source[keep], target[idx[keep]])
            updated = np.array([fit.x_m, fit.y_m])
            done = (
                np.linalg.norm(updated - offset) < 0.001 * cell and abs(fit.yaw_rad - angle) < 1e-5
            )
            angle, offset = fit.yaw_rad, updated
            if done:
                break
        rot = _rotation(angle)
        forward = target_tree.query(source @ rot.T + offset)[0]
        reverse = source_tree.query((target - offset) @ rot)[0]
        # Both directions must contribute. A tiny wall fragment cannot win on its own.
        score = min(
            float(np.exp(-0.5 * (d / (1.6 * cell)) ** 2).mean()) for d in (forward, reverse)
        )
        solutions.append((score, angle, offset))
    solutions.sort(key=lambda v: -v[0])
    score, angle, offset = solutions[0]
    if score < 0.5:
        return None
    for other, theta, delta in solutions[1:]:
        different = abs(atan2(sin(angle - theta), cos(angle - theta))) > 0.10 or (
            hypot(*(offset - delta)) > max(4 * cell, 1.5 * pitch)
        )
        if different and score - other < 0.05:
            return None
    x, y = tc + offset - _rotation(angle) @ sc
    return RigidTransform(float(x), float(y), angle)
