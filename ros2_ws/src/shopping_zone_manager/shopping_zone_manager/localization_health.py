"""Conservative arrival confidence check, using localization only, never truth."""
import math


def amcl_healthy(covariance, age, max_xy_std=0.15, max_yaw_std=0.35, max_age=5.0):
    """Bound the largest planar covariance eigenvalue and yaw variance.

    Small covariance does not prove correct localization after an unobserved slip.
    """
    if covariance is None or len(covariance) != 36:
        return False
    if (not all(math.isfinite(v) for v in (*covariance, age, max_xy_std, max_yaw_std, max_age))
            or min(max_xy_std, max_yaw_std, max_age) <= 0 or not 0 <= age <= max_age):
        return False
    xx, xy, yx, yy, yaw = (covariance[i] for i in (0, 1, 6, 7, 35))
    if min(xx, yy, yaw) <= 0 or abs(xy-yx) > 1e-6 or xx*yy < xy*xy:
        return False
    largest = (xx+yy+math.hypot(xx-yy, 2*xy))/2
    return largest <= max_xy_std**2 and yaw <= max_yaw_std**2


class MapOdomJumpMonitor:
    """Flag sudden map->odom corrections (AMCL relocalization/kidnap) during a goal.

    map->odom only moves when AMCL corrects odometry; normal drift correction is
    small per update.  A large step means the map pose the goal checker used
    jumped, so a Nav2 SUCCEEDED in that goal cannot be trusted.
    """

    def __init__(self, max_xy_step=0.3, max_yaw_step=0.3):
        if not all(math.isfinite(v) and v > 0 for v in (max_xy_step, max_yaw_step)):
            raise ValueError('Jump limits must be positive and finite')
        self.max_xy_step = max_xy_step
        self.max_yaw_step = max_yaw_step
        self.last = None
        self.jumped = False
        self.worst = (0.0, 0.0)

    def reset(self):
        """Start a new goal window; keep the last sample as the reference."""
        self.jumped = False
        self.worst = (0.0, 0.0)

    def update(self, x, y, yaw):
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            self.jumped = True
            return True
        if self.last is not None:
            lx, ly, lyaw = self.last
            dxy = math.hypot(x-lx, y-ly)
            dyaw = abs(math.atan2(math.sin(yaw-lyaw), math.cos(yaw-lyaw)))
            self.worst = (max(self.worst[0], dxy), max(self.worst[1], dyaw))
            if dxy > self.max_xy_step or dyaw > self.max_yaw_step:
                self.jumped = True
        self.last = (x, y, yaw)
        return self.jumped


def scan_map_agreement(grid, width, height, resolution, origin, pose, ranges,
                       angle_min, angle_increment, range_max, radius=0.15,
                       max_beams=180, range_min=0.05, origin_yaw=0.0):
    """Fraction of sampled scan endpoints near occupied cells; None is unverified.

    Pose is the laser pose at scan acquisition time, in the map frame.
    Unknown cells and out-of-map endpoints never count as agreement.
    """
    if (not isinstance(width, int) or not isinstance(height, int)
            or width <= 0 or height <= 0 or len(grid) != width*height
            or not isinstance(max_beams, int) or max_beams < 20
            or len(origin) != 2 or len(pose) != 3
            or not all(math.isfinite(v) for v in (
                resolution, *origin, *pose, angle_min, angle_increment,
                range_min, range_max, radius, origin_yaw))
            or resolution <= 0 or radius <= 0 or range_min < 0
            or range_max <= range_min or angle_increment == 0):
        return None
    x0, y0, yaw = pose
    ox, oy = origin
    c, s = math.cos(origin_yaw), math.sin(origin_yaw)
    reach = math.ceil(min(max(width, height), radius/resolution))
    step = max(1, math.ceil(len(ranges)/max_beams))
    valid = hits = 0
    for i in range(0, len(ranges), step):
        r = ranges[i]
        if not math.isfinite(r) or r <= range_min or r >= range_max:
            continue
        a = yaw+angle_min+i*angle_increment
        if not math.isfinite(a):
            return None
        dx, dy = x0+r*math.cos(a)-ox, y0+r*math.sin(a)-oy
        gx, gy = (c*dx+s*dy)/resolution, (-s*dx+c*dy)/resolution
        valid += 1
        if not all(math.isfinite(v) for v in (gx, gy)) or not 0 <= gx < width or not 0 <= gy < height:
            continue
        cx, cy = math.floor(gx), math.floor(gy)
        found = False
        for yy in range(max(0, cy-reach), min(height, cy+reach+1)):
            for xx in range(max(0, cx-reach), min(width, cx+reach+1)):
                # Distance to the occupied cell rectangle, not a square search radius.
                distance = math.hypot(max(xx-gx, 0, gx-xx-1),
                                      max(yy-gy, 0, gy-yy-1))*resolution
                if grid[yy*width+xx] >= 65 and distance <= radius:
                    found = True
                    break
            if found:
                break
        hits += found
    return None if valid < 20 else hits/valid
