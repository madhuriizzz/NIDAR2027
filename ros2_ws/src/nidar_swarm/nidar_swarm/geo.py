"""Geotagging maths (no ROS): pixel + drone pose + camera model -> ground point.

Frames
  world  x east, y north, z up (ENU), origin = launch pad. MAVROS poses are ENU.
  body   x forward, y left, z up (FLU), as MAVROS reports base_link.
  image  u to the right, v down, origin top-left.
Camera mount (add_camera.py): looking straight down; the top of the image points to
the drone's nose and the right of the image to the drone's right side.
'rotation_deg' and 'mirror' correct a different mounting without code changes.
"""
import math


def quat_rotate(q, v):
    """Rotate vector v by quaternion q = (x, y, z, w)."""
    x, y, z, w = q
    vx, vy, vz = v
    # t = 2 * cross(q.xyz, v)
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


def quat_from_yaw(yaw_enu_rad):
    return (0.0, 0.0, math.sin(yaw_enu_rad / 2.0), math.cos(yaw_enu_rad / 2.0))


def yaw_enu(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def tilt_deg(q):
    """Angle between the body up axis and world up, degrees."""
    up = quat_rotate(q, (0.0, 0.0, 1.0))
    return math.degrees(math.acos(max(-1.0, min(1.0, up[2]))))


def heading_deg(q):
    """Compass heading (clockwise from north) of the body x axis."""
    return (90.0 - math.degrees(yaw_enu(q))) % 360.0


def pixel_ray_body(u, v, fx, fy, cx, cy, rotation_deg=0.0, mirror=False):
    """Direction (body FLU) of the ray through pixel (u, v), not normalised."""
    fwd = (cy - v) / fy
    left = (cx - u) / fx
    if mirror:
        left = -left
    if rotation_deg:
        a = math.radians(rotation_deg)
        fwd, left = fwd * math.cos(a) - left * math.sin(a), fwd * math.sin(a) + left * math.cos(a)
    return (fwd, left, -1.0)


def pixel_to_ground(u, v, cam, pos, q, ground_z=0.0):
    """Ground point (x, y) hit by the ray through pixel (u, v), or None if it misses.

    cam  dict fx, fy, cx, cy, and optional rotation_deg, mirror
    pos  camera position (x, y, z) in the world frame
    q    body orientation quaternion (x, y, z, w), body FLU -> world ENU
    """
    rb = pixel_ray_body(u, v, cam['fx'], cam['fy'], cam['cx'], cam['cy'],
                        cam.get('rotation_deg', 0.0), cam.get('mirror', False))
    rw = quat_rotate(q, rb)
    if rw[2] > -1e-3:                      # ray does not point down
        return None
    t = (ground_z - pos[2]) / rw[2]
    if t <= 0:
        return None
    return (pos[0] + t * rw[0], pos[1] + t * rw[1])


def intrinsics_from_fov(width, height, hfov_deg):
    fx = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    return {'fx': fx, 'fy': fx, 'cx': width / 2.0, 'cy': height / 2.0}


def angle_between_deg(q1, q2):
    """Rotation angle between two orientations, degrees."""
    d = abs(q1[0] * q2[0] + q1[1] * q2[1] + q1[2] * q2[2] + q1[3] * q2[3])
    return math.degrees(2.0 * math.acos(min(1.0, d)))


def rotation_rate_dps(history, t, window=0.3):
    """How fast the drone was rotating around time t (degrees per second)."""
    a = interpolate_pose(history, t - window)
    b = interpolate_pose(history, t)
    if a is None or b is None:
        return 0.0
    return angle_between_deg(a[1], b[1]) / window


def interpolate_pose(history, t):
    """history: list of (t, pos, q) sorted by t. Linear position, nearest orientation."""
    if not history:
        return None
    if t <= history[0][0]:
        return history[0][1], history[0][2]
    if t >= history[-1][0]:
        return history[-1][1], history[-1][2]
    for i in range(1, len(history)):
        t1, p1, q1 = history[i]
        if t1 >= t:
            t0, p0, q0 = history[i - 1]
            a = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
            p = tuple(p0[k] + a * (p1[k] - p0[k]) for k in range(3))
            return p, (q0 if a < 0.5 else q1)
    return history[-1][1], history[-1][2]
