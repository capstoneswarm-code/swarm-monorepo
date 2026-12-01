"""Compute a conservative radius from Nav2's actual padded footprint."""
import math

def footprint_geometry(points, translation=(0,0,0), quaternion=(0,0,0,1)):
    if len(points)<3:
        raise ValueError('Footprint requires at least three points')
    a,b,c,d=quaternion
    norm=math.sqrt(a*a+b*b+c*c+d*d)
    if not math.isfinite(norm) or norm<1e-9:
        raise ValueError('Invalid footprint transform')
    a,b,c,d=a/norm,b/norm,c/norm,d/norm
    tx,ty,tz=translation
    radius=0.0
    vertices = []
    for x,y,z in points:
        if not all(math.isfinite(v) for v in (x,y,z,tx,ty,tz)):
            raise ValueError('Invalid footprint coordinate')
        u,v,w=2*(b*z-c*y),2*(c*x-a*z),2*(a*y-b*x)
        px,py=x+d*u+b*w-c*v+tx,y+d*v+c*u-a*w+ty
        radius=max(radius,math.hypot(px,py))
        vertices.append([px, py])
    if not .01<=radius<=3:
        raise ValueError('Implausible navigation footprint')
    return dict(radius=radius, vertices=vertices)


def footprint_radius(points, translation=(0,0,0), quaternion=(0,0,0,1)):
    return footprint_geometry(points, translation, quaternion)["radius"]
