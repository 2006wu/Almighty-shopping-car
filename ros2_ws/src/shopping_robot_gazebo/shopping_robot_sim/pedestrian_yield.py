"""Simulation actor yielding; simulator poses must never feed robot control."""
import math

from .trajectory import tracking_velocity, trajectory_position


class YieldingTrajectory:
    """Pause while blocked; after 4 s retrace a bounded part of the path."""

    def __init__(self):
        self.last = None
        self.elapsed = None
        self.blocked = False
        self.waited = 0.0
        self.retreat_until = None
        self.retreated = False
        self.resume_at = None

    def velocity(self, person, now, position, yaw, robot, enabled=True):
        if not all(math.isfinite(v) for v in (now, *position, yaw)):
            self.blocked = True
            return 0.0, 0.0
        dt = 0.0 if self.last is None else max(0.0, min(now-self.last, 0.5))
        if self.last is None or now < self.last:
            self.elapsed = now
            self.waited = 0.0
            self.retreat_until = None
            self.retreated = False
            self.resume_at = None
            self.blocked = False
        self.last = now
        candidate_time = self.elapsed + dt
        vx, vy = tracking_velocity(person, candidate_time, position, yaw)
        if not enabled:
            self.elapsed = now
            self.blocked = False
            self.waited = 0.0
            self.retreat_until = None
            self.retreated = False
            self.resume_at = None
            return tracking_velocity(person, now, position, yaw)
        # Missing/stale truth stops the actor, not the robot. A circumscribed
        # footprint plus 0.20 m margin covers pose cadence and actor stopping.
        valid = (robot is not None and len(robot) == 3
                 and all(math.isfinite(v) for v in (*position, yaw, now, *robot))
                 and 0 <= now-robot[0] <= 0.5)
        if not valid:
            self.blocked = True
            self.waited = 0.0
            return 0.0, 0.0
        if self.retreat_until is not None:
            candidate_time = max(self.retreat_until, self.elapsed-dt)
            target = trajectory_position(person, candidate_time, person['start_delay'])
            dx, dy = ((target[i]-position[i])/0.05 for i in (0, 1))
            scale = min(1.0, person['speed']/max(math.hypot(dx, dy), 1e-12))
            c, s = math.cos(yaw), math.sin(yaw)
            vx, vy = scale*(c*dx+s*dy), scale*(-s*dx+c*dy)
            if self.would_block(person, position, yaw, robot, vx, vy):
                return 0.0, 0.0
            self.elapsed = candidate_time
            if math.dist(position, target) > 0.02 or candidate_time > self.retreat_until:
                return vx, vy
            self.retreat_until = None
            self.waited = 0.0
            return 0.0, 0.0
        if self.retreated:
            resume_position, resume_yaw, resume_vx, resume_vy = self.resume_at
            if self.would_block(person, resume_position, resume_yaw, robot, resume_vx, resume_vy):
                return 0.0, 0.0
        self.blocked = self.would_block(person, position, yaw, robot, vx, vy)
        if self.blocked:
            self.waited += dt
            if self.waited >= 4.0 and person['speed'] > 0 and not self.retreated:
                retreat = person.get('retreat_distance', 1.2)/person['speed']
                self.retreat_until = max(person['start_delay'], self.elapsed-retreat)
                self.retreated = True
                self.resume_at = (position, yaw, vx, vy)
            return 0.0, 0.0
        self.waited = 0.0
        self.retreated = False
        self.resume_at = None
        self.elapsed = candidate_time
        return vx, vy

    def would_block(self, person, position, yaw, robot, vx, vy):
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = 0.5*(c*vx-s*vy), 0.5*(s*vx+c*vy)
        rx, ry = robot[1]-position[0], robot[2]-position[1]
        length2 = dx*dx+dy*dy
        fraction = max(0.0, min(1.0, (rx*dx+ry*dy)/length2)) if length2 else 0.0
        distance = math.hypot(rx-fraction*dx, ry-fraction*dy)
        threshold = math.hypot(0.30, 0.25)+person['radius']+0.20
        if self.blocked:
            threshold += 0.05
        return distance <= threshold
