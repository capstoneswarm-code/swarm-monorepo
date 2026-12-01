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
