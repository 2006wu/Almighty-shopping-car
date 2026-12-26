"""Deterministic cyclic trajectories and bounded velocity tracking."""
import math


def trajectory_position(path, elapsed, delay=0.0):
    # ROS float fields reject integers, and scenario YAML may contain them.
    return tuple(float(v) for v in _path_position(path, elapsed, delay))


def _path_position(path, elapsed, delay=0.0):
    points, speed = path['waypoints'], path['speed']
    if elapsed <= delay or speed == 0:
        return tuple(points[0])
    pauses = path.get('pauses', [0]*len(points))
    segments = [(a, b, math.dist(a, b)/speed, pause)
                for a, b, pause in zip(points, points[1:]+points[:1], pauses)]
    period = sum(duration+pause for _, _, duration, pause in segments)
    if period <= 0:
        return tuple(points[0])
    t = (elapsed-delay) % period
    for a, b, duration, pause in segments:
        if t < pause:
            return tuple(a)
        t -= pause
        if duration > 0 and t < duration:
            return tuple(x+(y-x)*t/duration for x, y in zip(a, b))
        t -= duration
    return tuple(points[0])


def tracking_velocity(person, elapsed, position, yaw, dt=0.05):
    if elapsed < person['start_delay'] or person['speed'] == 0:
        return 0.0, 0.0
    target = trajectory_position(person, elapsed+dt, person['start_delay'])
    dx, dy = ((target[i]-position[i])/dt for i in (0, 1))
    scale = min(1.0, person['speed']/max(math.hypot(dx, dy), 1e-12))
    c, s = math.cos(yaw), math.sin(yaw)
    return scale*(c*dx+s*dy), scale*(-s*dx+c*dy)
