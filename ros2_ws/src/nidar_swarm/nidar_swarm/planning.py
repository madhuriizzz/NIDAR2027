"""Lane planning for the area sweep (no ROS in here, so it can be tested on its own).

The field polygon is in the world frame (x east, y north, metres, origin = pad).
Lanes run parallel to the longest edge of the polygon. The field is split into one
strip per drone, each drone flies boustrophedon ("lawnmower") lanes inside its strip.
"""
import math


def footprint_width(alt, hfov_deg):
    """Ground width seen across the image (the cross-track direction), metres."""
    return 2.0 * alt * math.tan(math.radians(hfov_deg) / 2.0)


def lane_spacing(alt, hfov_deg, overlap):
    return footprint_width(alt, hfov_deg) * (1.0 - overlap)


def _rot(p, ang):
    c, s = math.cos(ang), math.sin(ang)
    return (p[0] * c - p[1] * s, p[0] * s + p[1] * c)


def _seg_dist(p, a, b):
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def dist_to_boundary(p, poly):
    return min(_seg_dist(p, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))


def point_in_polygon(p, poly):
    x, y = p
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xi = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if xi > x:
                inside = not inside
    return inside


def lane_axis(poly):
    """Angle (rad) of the longest polygon edge, folded into [0, pi)."""
    best, ang = -1.0, 0.0
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        if L > best + 1e-6:
            best, ang = L, math.atan2(b[1] - a[1], b[0] - a[0])
    ang = ang % math.pi
    if math.pi - ang < 1e-6:          # an edge pointing west is the same axis as east
        ang = 0.0
    return ang


def _intervals_on_line(poly, y):
    """x intervals where the horizontal line at y is inside the polygon."""
    xs = []
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xs.append(x1 + (y - y1) * (x2 - x1) / (y2 - y1))
    xs.sort()
    return [(xs[i], xs[i + 1]) for i in range(0, len(xs) - 1, 2)]


def _trim(a, b, y, poly, margin, step=0.5):
    """Move both ends of segment [a, b] inward until they are >= margin from the boundary."""
    while a < b and dist_to_boundary((a, y), poly) < margin:
        a += step
    while b > a and dist_to_boundary((b, y), poly) < margin:
        b -= step
    return (a, b) if b - a > 1.0 else None


def plan(poly, drones, hfov_deg=80.0, overlap=0.2, margin=5.0, start=(0.0, 0.0)):
    """Plan sweep waypoints.

    poly    [(x, y), ...] field boundary, world frame
    drones  [(drone_id, altitude), ...]; strips are given out in this order
    returns dict: drone_id -> {'waypoints': [(x, y), ...], 'yaw_deg': lane heading
                               (degrees clockwise from north), 'spacing': m, 'lanes': n}
    """
    if len(poly) < 3:
        raise ValueError('boundary needs at least 3 corners')
    ang = lane_axis(poly)
    rp = [_rot(p, -ang) for p in poly]           # rotated so lanes are horizontal
    rs = _rot(start, -ang)
    ys = [p[1] for p in rp]
    y0, y1 = min(ys) + margin, max(ys) - margin
    if y1 <= y0:
        raise ValueError('field is narrower than twice the safety margin')

    spacing = [lane_spacing(alt, hfov_deg, overlap) for _, alt in drones]
    # each drone gets a strip whose width is proportional to its lane spacing,
    # so both fly roughly the same number of lanes (and finish together)
    total = sum(spacing)
    out = {}
    lo = y0
    for k, (did, alt) in enumerate(drones):
        hi = y1 if k == len(drones) - 1 else lo + (y1 - y0) * spacing[k] / total
        n = max(1, int(math.ceil((hi - lo) / spacing[k] - 1e-9)))
        lane_ys = [lo + (i + 0.5) * (hi - lo) / n for i in range(n)]
        # start from the lane nearest the launch pad
        if abs(lane_ys[-1] - rs[1]) < abs(lane_ys[0] - rs[1]):
            lane_ys.reverse()
        segs_per_lane = []
        for y in lane_ys:
            segs = []
            for a, b in _intervals_on_line(rp, y):
                t = _trim(a, b, y, rp, margin)
                if t:
                    segs.append(t)
            if segs:
                segs_per_lane.append((y, segs))
        wps = []
        # first lane starts at the end nearer the pad
        forward = True
        if segs_per_lane:
            y, segs = segs_per_lane[0]
            forward = abs(segs[0][0] - rs[0]) <= abs(segs[-1][1] - rs[0])
        for y, segs in segs_per_lane:
            pts = []
            for a, b in segs:
                pts += [(a, y), (b, y)]
            if not forward:
                pts.reverse()
            wps += pts
            forward = not forward
        world = [_rot(p, ang) for p in wps]
        heading = (90.0 - math.degrees(ang)) % 360.0     # lane direction, clockwise from north
        out[did] = {'waypoints': world, 'yaw_deg': heading, 'spacing': (hi - lo) / n,
                    'lanes': len(segs_per_lane), 'altitude': alt}
        lo = hi
    return out


def path_length(points, start=None):
    pts = ([start] if start else []) + list(points)
    return sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
               for i in range(len(pts) - 1))
