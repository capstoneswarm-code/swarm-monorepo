"""ROS-independent grid registration, composition and goal coordination."""
from dataclasses import dataclass
import base64
import hashlib
import json
import math
import zlib

import numpy as np
from scipy import ndimage as ndi

MAX_CELLS = 4_000_000
MAX_BODY = 8_000_000
SEPARATION = 2.05  # Margin above the requested strict >2 m.
MIN_FEATURE_MATCHES = 4
MIN_RIGID_INLIERS = 3
MIN_KNOWN_OVERLAP = 0.04
MIN_KNOWN_CELLS = 200
MIN_WALL_CELLS = 20
MIN_WALL_AGREEMENT = 0.60
WALL_TOLERANCE_M = 0.18


@dataclass(frozen=True)
class Grid:
    data: np.ndarray
    resolution: float
    x: float
    y: float
    yaw: float = 0.0

    def __post_init__(self):
        if (self.data.ndim != 2 or not self.data.size or self.data.size > MAX_CELLS
                or not all(math.isfinite(v) for v in (self.resolution, self.x, self.y, self.yaw))
                or not 0.01 <= self.resolution <= 0.25
                or np.any((self.data < -1) | (self.data > 100))):
            raise ValueError("Invalid occupancy grid")

    @property
    def geometry(self):
        return self.resolution, self.x, self.y, self.yaw

    def points(self, rows, cols):
        x, y = (np.asarray(cols)+0.5)*self.resolution, (np.asarray(rows)+0.5)*self.resolution
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return np.column_stack((self.x+c*x-s*y, self.y+s*x+c*y))

    def cells(self, points):
        dx, dy = points[:, 0]-self.x, points[:, 1]-self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return np.floor(np.column_stack(((-s*dx+c*dy), (c*dx+s*dy)))/self.resolution).astype(int)

    def packet(self):
        a = np.ascontiguousarray(self.data, dtype=np.int8)
        meta = dict(shape=list(a.shape), geometry=list(self.geometry))
        raw = a.tobytes()
        key = hashlib.sha256(json.dumps(meta, sort_keys=True).encode()+raw).hexdigest()
        return dict(**meta, revision=key, data=base64.b64encode(zlib.compress(raw, 3)).decode())

    @classmethod
    def unpack(cls, packet):
        h, w = packet['shape']
        if type(h) is not int or type(w) is not int or min(h, w) < 1 or h*w > MAX_CELLS:
            raise ValueError('Oversized grid')
        packed = base64.b64decode(packet['data'], validate=True)
        if len(packed) > MAX_BODY:
            raise ValueError('Oversized compressed grid')
        stream = zlib.decompressobj()
        raw = stream.decompress(packed, h*w+1)
        if len(raw) != h*w or not stream.eof or stream.unused_data or stream.unconsumed_tail:
            raise ValueError('Invalid compressed grid length')
        grid = cls(np.frombuffer(raw, dtype=np.int8).reshape(h, w), *packet['geometry'])
        if hashlib.sha256(json.dumps(dict(shape=[h, w], geometry=list(grid.geometry)),
                                     sort_keys=True).encode()+raw).hexdigest() != packet['revision']:
            raise ValueError('Grid checksum mismatch')
        return grid


def transform(points, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    p = np.asarray(points, dtype=float)
    return p @ np.array([[c, s], [-s, c]]) + [x, y]


def inverse(pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (-c*x-s*y, s*x-c*y, -yaw)


def angle_delta(a, b):
    return math.atan2(math.sin(a-b), math.cos(a-b))


def near_transform(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1]) < 0.25 and abs(angle_delta(a[2], b[2])) < 0.10


def rigid_fit(source, target):
    ac, bc = source.mean(axis=0), target.mean(axis=0)
    u, _, vt = np.linalg.svd((source-ac).T @ (target-bc))
    r = vt.T @ u.T
    if np.linalg.det(r) < 0:
        vt[-1] *= -1
        r = vt.T @ u.T
    t = bc-r@ac
    return float(t[0]), float(t[1]), math.atan2(r[1, 0], r[0, 0])


def agreement(target, source, pose, report=None):
    """Check occupied agreement in BOTH directions, plus known-space overlap."""
    def direction(a, b, p):
        rows, cols = np.nonzero(b.data >= 0)
        step = max(1, len(rows)//40_000)
        rows, cols = rows[::step], cols[::step]
        cells = a.cells(transform(b.points(rows, cols), p))
        valid = ((cells[:, 0] >= 0) & (cells[:, 1] >= 0)
                 & (cells[:, 0] < a.data.shape[0]) & (cells[:, 1] < a.data.shape[1]))
        j = np.flatnonzero(valid)
        ar, ac = cells[j, 0], cells[j, 1]
        known = a.data[ar, ac] >= 0
        overlap = int(known.sum())
        occ = known & (b.data[rows[j], cols[j]] >= 65)
        walls = int(occ.sum())
        support = 0.0
        if walls:
            distance = ndi.distance_transform_edt(a.data < 65)*a.resolution
            support = float((distance[ar[occ], ac[occ]] <= WALL_TOLERANCE_M).mean())
        return support, overlap/max(1, len(rows)), overlap, walls
    forward = direction(target, source, pose)
    backward = direction(source, target, inverse(pose))
    support = min(forward[0], backward[0])
    overlap = min(forward[1], backward[1])
    cells = min(forward[2], backward[2])
    walls = min(forward[3], backward[3])
    if report is not None:
        report.update(wall_agreement=support, overlap_fraction=overlap,
                      overlap_cells=cells, wall_cells=walls,
                      min_overlap=MIN_KNOWN_OVERLAP, min_wall_agreement=MIN_WALL_AGREEMENT)
    if (cells < MIN_KNOWN_CELLS or walls < MIN_WALL_CELLS
            or support < MIN_WALL_AGREEMENT or overlap < MIN_KNOWN_OVERLAP):
        return None
    return dict(wall_agreement=support, overlap_fraction=overlap,
                overlap_cells=min(forward[2], backward[2]))


def wall_directions_supported(target: Grid, source: Grid, pose: tuple) -> bool:
    """Refuse a sparse fit supported only by parallel walls in the overlap."""
    from scipy.spatial import cKDTree

    tr, tc = np.nonzero(target.data >= 65)
    sr, sc = np.nonzero(source.data >= 65)
    if min(len(tr), len(sr)) < MIN_WALL_CELLS:
        return False
    target_points = target.points(tr, tc)
    # Sample in metric bins so fine grid resolutions do not dominate support.
    _, indices = np.unique(np.floor(target_points / 0.04).astype(int), axis=0,
                           return_index=True)
    target_points = target_points[indices]
    if len(target_points) < 13:
        return False
    source_points = source.points(sr, sc)
    source_points = source_points[::max(1, math.ceil(len(source_points)/4000))]
    mapped = transform(source_points, pose)
    tree = cKDTree(target_points)
    d, idx = tree.query(mapped)
    mapped_cells = target.cells(mapped)
    rr, cc = mapped_cells.T
    valid = ((d <= WALL_TOLERANCE_M) & (rr >= 0) & (cc >= 0)
             & (rr < target.data.shape[0]) & (cc < target.data.shape[1]))
    overlap = np.flatnonzero(valid)
    overlap = overlap[target.data[rr[overlap], cc[overlap]] >= 0]
    support = np.unique(idx[overlap])
    if len(support) < 10:
        return False
    support = support[::max(1, math.ceil(len(support)/250))]
    d, neighbors = tree.query(target_points[support], k=13)
    # At a corner the plane fit is ambiguous. Look at nearby straight pieces
    # instead and require two independently visible wall directions.
    samples = target_points[neighbors]
    centered = samples - samples.mean(axis=1, keepdims=True)
    eigen, axes = np.linalg.eigh(centered.transpose(0, 2, 1) @ centered)
    lines = (eigen[:, 1] > 3*np.maximum(eigen[:, 0], 1e-9)) & (d[:, -1] < 0.42)
    normals = axes[lines, :, 0]
    return (len(normals) >= 10
            and np.linalg.eigvalsh(normals.T @ normals)[0] >= max(2, 0.10*len(normals)))


def validate_fit(target, source, src, dst, good, scale, report):
    """Check rigid fit evidence before accepting any sparse image match."""
    report.update(inliers=int(good.sum()), inlier_fraction=float(good.mean()), scale=scale,
                  min_inliers=MIN_RIGID_INLIERS)
    if not 0.93 <= scale <= 1.07 or good.sum() < MIN_RIGID_INLIERS or good.mean() < 0.40:
        report["reason"] = "Insufficient rigid-fit support or inconsistent scale"
        return None
    src, dst = src[good], dst[good]
    spread = np.linalg.eigvalsh(np.cov(src.T))
    if spread[0] < 0.012 or np.linalg.norm(np.ptp(src, axis=0)) < 0.80:
        report["reason"] = "Matched features are too clustered or too nearly collinear"
        return None
    pose = rigid_fit(src, dst)
    residual = np.linalg.norm(transform(src, pose)-dst, axis=1)
    report["median_error_m"] = float(np.median(residual))
    if np.median(residual) > 0.10 or np.quantile(residual, 0.90) > 0.22:
        report["reason"] = "Matched features disagree in position"
        return None
    quality = agreement(target, source, pose, report)
    if quality is None:
        report["reason"] = "Known-space overlap or wall agreement below threshold"
        return None
    if len(src) < 10 and not (
        wall_directions_supported(target, source, pose)
        and wall_directions_supported(source, target, inverse(pose))
    ):
        report["reason"] = "Sparse match needs shared walls in more than one direction"
        return None
    report["reason"] = "Candidate passed geometric checks"
    quality.update(inliers=len(src), matches=len(good), median_error_m=float(np.median(residual)))
    return pose, quality


def _register_features(target, source, report, *, walls):
    """OpenCV SIFT + mutual matches + RANSAC + rigid SE(2) + grid validation.

    Returns T_target_from_source, or refuses an ambiguous/weak alignment.
    No guarantee of uniqueness in repetitive buildings; inspect the result.
    """
    import cv2
    cv2.setNumThreads(1)
    def features(grid):
        h, w = grid.data.shape
        scale = min(1.0, 1200/max(h, w))
        size = (max(1, round(w*scale)), max(1, round(h*scale)))
        if walls:
            image, roi = wall_features(grid.data)
            image = cv2.resize(image, size, interpolation=cv2.INTER_AREA)
            roi = cv2.resize(roi, size, interpolation=cv2.INTER_NEAREST)
        else:
            image = np.where(grid.data < 0, 127, np.where(grid.data >= 65, 0, 255)).astype('uint8')
            roi = (grid.data >= 0).astype('uint8')*255
            image = cv2.resize(image, size, interpolation=cv2.INTER_NEAREST)
            roi = cv2.resize(roi, size, interpolation=cv2.INTER_NEAREST)
            roi = cv2.erode(roi, np.ones((9, 9), np.uint8))
        key, desc = cv2.SIFT_create(nfeatures=3500, contrastThreshold=0.025).detectAndCompute(image, roi)
        if desc is None or len(key) < MIN_FEATURE_MATCHES:
            return None
        p = np.asarray([k.pt for k in key])
        # Resize pixels -> original grid cells -> metric map coordinates.
        rows = (p[:, 1]+0.5)*h/size[1]-0.5
        cols = (p[:, 0]+0.5)*w/size[0]-0.5
        return grid.points(rows, cols), desc

    af, bf = features(target), features(source)
    if af is None or bf is None:
        report["reason"] = "Too few features inside observed space"
        return None
    ap, ad = af
    bp, bd = bf
    matcher = cv2.BFMatcher(cv2.NORM_L2)
    def pairs(a, b):
        return {p[0].queryIdx: p[0].trainIdx for p in matcher.knnMatch(a, b, k=2)
                if len(p) == 2 and p[0].distance < 0.78*p[1].distance}
    ba, ab = pairs(bd, ad), pairs(ad, bd)
    matches = [(b, a) for b, a in ba.items() if ab.get(a) == b]
    report.update(matches=len(matches), min_matches=MIN_FEATURE_MATCHES)
    if len(matches) < MIN_FEATURE_MATCHES:
        report["reason"] = f"Fewer than {MIN_FEATURE_MATCHES} mutual feature matches"
        return None
    b, a = np.asarray(matches).T
    matrix, mask = cv2.estimateAffinePartial2D(
        bp[b], ap[a], method=cv2.RANSAC, ransacReprojThreshold=0.15,
        maxIters=4000, confidence=0.999, refineIters=10)
    if matrix is None or mask is None:
        report["reason"] = "No consistent rigid alignment"
        return None
    scale = math.hypot(matrix[0, 0], matrix[1, 0])
    return validate_fit(target, source, bp[b], ap[a], mask.ravel().astype(bool), scale, report)


def wall_features(data: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Keep occupied contours, including walls bordering unobserved space."""
    occupied = data >= 65
    image = np.where(occupied, 0, 255).astype(np.uint8)
    # Unknown and free are identical here, so SLAM's ray fans and the scan
    # extent cannot contribute edges. Limit keypoints to actual wall geometry.
    neighborhood = ndi.maximum_filter(occupied, size=9)
    return image, neighborhood.astype(np.uint8)*255


def register(target: Grid, source: Grid, report: dict | None = None) -> tuple | None:
    """Try wall-only imagery and the original interior features with the same gates."""
    attempts = []
    for walls in (True, False):
        trace = {"feature_input": "wall contours" if walls else "known-space interior"}
        result = _register_features(target, source, trace, walls=walls)
        if result is not None:
            if report is not None:
                report.update(trace)
            return result
        attempts.append(trace)
    if report is not None:
        # Report the most advanced failed candidate, not a later lack of features.
        report.update(max(attempts, key=lambda t: (
            "overlap_fraction" in t, "median_error_m" in t,
            "inliers" in t, t.get("matches", 0))))
    return None


def merge(target, source, pose, *, with_votes: bool = False):
    """Recompose from two RAW snapshots; never accumulate merged grids.

    Known beats unknown; occupied beats free. Conflicting probabilities use max.
    Output is axis-aligned in target map coordinates, not a renamed peer frame.
    """
    res = max(target.resolution, source.resolution)
    def corners(g):
        h, w = g.data.shape
        return g.points(np.array([-0.5, -0.5, h-0.5, h-0.5]),
                        np.array([-0.5, w-0.5, -0.5, w-0.5]))
    bounds = np.vstack([corners(target), transform(corners(source), pose)])
    lo = np.floor(bounds.min(axis=0)/res)*res
    hi = np.ceil(bounds.max(axis=0)/res)*res
    w, h = np.maximum(1, np.rint((hi-lo)/res).astype(int))
    if h*w > MAX_CELLS:
        raise ValueError('Merged map too large; alignment may be wrong')
    output = np.full((h, w), -1, dtype=np.int8)
    votes = np.zeros((h, w), dtype=np.int8) if with_votes else None
    # Inverse sampling fills rotated cells without forward-splat holes.
    for first in range(0, h, 128):
        rr, cc = np.mgrid[first:min(h, first+128), :w]
        xy = np.column_stack((lo[0]+(cc.ravel()+0.5)*res, lo[1]+(rr.ravel()+0.5)*res))
        block = np.full(len(xy), -1, dtype=np.int8)
        if votes is not None:
            block_votes = np.zeros(len(xy), dtype=np.int8)
        for g, p, bit in ((target, (0, 0, 0), 1), (source, inverse(pose), 2)):
            cells = g.cells(transform(xy, p))
            valid = ((cells[:, 0] >= 0) & (cells[:, 1] >= 0)
                     & (cells[:, 0] < g.data.shape[0]) & (cells[:, 1] < g.data.shape[1]))
            j = np.flatnonzero(valid)
            sampled = g.data[cells[j, 0], cells[j, 1]]
            block[j] = np.maximum(block[j], sampled)
            if votes is not None:
                block_votes[j[sampled >= 65]] |= bit
        output[first:first+rr.shape[0]] = block.reshape(rr.shape)
        if votes is not None:
            votes[first:first+rr.shape[0]] = block_votes.reshape(rr.shape)
    grid = Grid(output, float(res), float(lo[0]), float(lo[1]))
    return (grid, Grid(votes, *grid.geometry)) if votes is not None else grid


def separation_mask(mask, geometry, peer_goal, distance=SEPARATION):
    out = mask.copy()
    rows, cols = np.nonzero(out)
    if peer_goal is None or not len(rows):
        return out
    grid = Grid(np.zeros((1, 1), dtype=np.int8), *geometry)
    p = grid.points(rows, cols)
    keep = np.sum((p-np.asarray(peer_goal[:2]))**2, axis=1) >= distance**2
    out[rows[~keep], cols[~keep]] = False
    return out


def must_yield(robot, peer, goal, peer_goal, distance=SEPARATION):
    return (robot > peer and goal is not None and peer_goal is not None
            and math.hypot(goal[0]-peer_goal[0], goal[1]-peer_goal[1]) < distance)
