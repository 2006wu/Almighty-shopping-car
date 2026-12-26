"""Planar heading calculations shared by the live and offline tools."""
import math


def heading_difference(angle, reference):
    """Return the signed shortest difference between two headings in radians."""
    delta = angle - reference
    return math.atan2(math.sin(delta), math.cos(delta))


def quaternion_yaw(x, y, z, w):
    """Extract the yaw from a quaternion supplied in XYZW order."""
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
