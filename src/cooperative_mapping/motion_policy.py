"""ROS-independent policy for the last command gate in cooperative mode."""
import math

PEER_TRAVEL_MARGIN = 0.52
PEER_PIVOT_MARGIN = 0.18
PEER_RETREAT_MARGIN = 0.07
RETREAT_DISTANCE = 0.45
PEER_BLOCKED = "Yielding: peer is inside the predicted travel envelope"


def away_component(local: tuple | list, peer: tuple | list, direction: float) -> float:
    """Cosine of the angle between travel and the line away from the peer."""
    dx, dy = local[0]-peer[0], local[1]-peer[1]
    distance = math.hypot(dx, dy)
    if distance == 0.0:
        return -1.0
    return math.copysign(1.0, direction) * (
        dx*math.cos(local[2]) + dy*math.sin(local[2])) / distance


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
    """Keep the pivot margin; allow straight separation with a stationary peer."""
    if not (linear or angular):
        return False
    distance = math.dist(local[:2], peer[:2])
    if distance <= body_clearance + PEER_PIVOT_MARGIN:
        return (distance <= body_clearance + PEER_RETREAT_MARGIN
                or abs(angular) > 0.05 or abs(linear) <= 1e-6
                or away_component(local, peer, linear) < 0.5
                or unsafe_motion(local, peer, linear, angular, travel_clearance))
    if abs(linear) <= 1e-6:
        return False
    return unsafe_motion(local, peer, linear, angular, travel_clearance)
