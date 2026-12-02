"""Rank frontier approaches against the peer's route in a shared map frame."""
import numpy as np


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
