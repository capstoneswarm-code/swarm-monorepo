"""Display-only frontier classification; does not select or modify goals."""
import math
import numpy as np

LIMIT_PER_GROUP = 1500

def display_groups(approaches, connected, boundary, geometry, x, y,
                   excluded, exclusion_radius):
    excluded = ()  # Exclusions disabled
    res, ox, oy, yaw = geometry
    c, s = math.cos(yaw), math.sin(yaw)
    def coordinates(rows, cols):
        u, v = (cols+.5)*res, (rows+.5)*res
        return ox+c*u-s*v, oy+s*u+c*v
    rows, cols = np.nonzero(connected)
    xs, ys = coordinates(rows, cols)
    near = np.zeros(len(xs), dtype=bool)
    blocked = np.zeros(len(xs), dtype=bool)
    allowed = ~near
    for ex, ey in excluded:
        blocked |= (xs-ex)**2+(ys-ey)**2 < exclusion_radius**2
    allowed &= ~blocked
    eligible = np.zeros_like(approaches)
    eligible[rows[allowed], cols[allowed]] = True
    masks = dict(boundary=boundary, eligible=eligible,
                 filtered=connected & ~eligible,
                 unreachable=approaches & ~connected)
    result = {}
    for name, mask in masks.items():
        rows, cols = np.nonzero(mask)
        count = len(rows)
        if count > LIMIT_PER_GROUP:
            indices = np.linspace(0,count-1,LIMIT_PER_GROUP,dtype=int)
            rows, cols = rows[indices], cols[indices]
        xs, ys = coordinates(rows, cols)
        result[name] = dict(count=count, points=np.round(np.column_stack((xs,ys)),4).tolist())
    result["filtered"]["too_close_count"] = int(near.sum())
    result["filtered"]["excluded_count"] = int(blocked.sum())
    return result
