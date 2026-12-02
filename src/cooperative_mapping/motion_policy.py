"""ROS-independent policy for the last command gate in cooperative mode."""
import math


def unsafe_motion(local: list, peer: list, linear: float, angular: float,
                  clearance: float) -> bool:
    """Check a one-second swept centerline against an inflated peer disk.

    If already inside clearance, only allow a translation that moves away
    throughout the prediction. A circular footprint is assumed.
    """
    x, y, yaw = local
    old_distance = math.dist((x, y), peer[:2])
    if abs(linear) < 1e-6:
        return abs(angular) > 1e-6 and old_distance <= clearance
    for i in range(1, 21):
        t = i / 20
        if abs(angular) < 1e-6:
            px, py = x + linear*t*math.cos(yaw), y + linear*t*math.sin(yaw)
        else:
            px = x + linear/angular*(math.sin(yaw+angular*t)-math.sin(yaw))
            py = y - linear/angular*(math.cos(yaw+angular*t)-math.cos(yaw))
        distance = math.dist((px, py), peer[:2])
        if distance <= clearance and distance <= old_distance + 1e-6:
            return True
        old_distance = distance
    return False


def yield_permissions(state: dict, robot: str) -> tuple[str | None, bool, bool]:
    """Return (peer token to hold for, owns a yield, peer has stopped for it)."""
    peer_token = state.get("peer_token") if state.get("kind") == "yield" else None
    local_token = state.get("local_token") if state.get("local_kind") == "yield" else None
    # If both request simultaneously, only swarm2 can take the first turn.
    owns = bool(local_token and (not peer_token or robot == "swarm2"))
    pause_for = peer_token if not owns else None
    ready = owns and state.get("peer_held_for") == local_token
    return pause_for, owns, ready


def unsafe_pull_aside(local, peer, linear, angular, travel_clearance, body_clearance) -> bool:
    """Allow a circular-footprint pivot with a confirmed stationary peer."""
    if not (linear or angular):
        return False
    if math.dist(local[:2], peer[:2]) <= body_clearance:
        return True
    if abs(linear) <= 1e-6:
        return False
    return unsafe_motion(local, peer, linear, angular, travel_clearance)
