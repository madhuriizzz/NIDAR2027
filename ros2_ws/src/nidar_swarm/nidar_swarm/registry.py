"""Survivor registry logic (no ROS): merge sightings from all drones into survivors.

A sighting within merge_radius of a known survivor is added to it; otherwise it starts a
new survivor. The position is a weighted mean: low-altitude sightings near the image centre
count more, because their geotag error is smaller. A survivor is confirmed after
confirm_sightings sightings.
"""
import math

STATUSES = ('DETECTED', 'CONFIRMED', 'ASSIGNED', 'DELIVERED', 'FAILED')


class Survivor:
    def __init__(self, sid, x, y, w, drone, t):
        self.id = sid
        self.sx, self.sy, self.sw = x * w, y * w, w
        self.sxx, self.syy = x * x * w, y * y * w
        self.n = 1
        self.drones = {drone}
        self.first_seen = t
        self.last_seen = t
        self.status = 'DETECTED'
        self.assigned_to = ''
        self.drop = None

    @property
    def x(self):
        return self.sx / self.sw

    @property
    def y(self):
        return self.sy / self.sw

    @property
    def std(self):
        vx = max(0.0, self.sxx / self.sw - self.x ** 2)
        vy = max(0.0, self.syy / self.sw - self.y ** 2)
        return math.sqrt(vx + vy)

    def add(self, x, y, w, drone, t):
        self.sx += x * w
        self.sy += y * w
        self.sw += w
        self.sxx += x * x * w
        self.syy += y * y * w
        self.n += 1
        self.drones.add(drone)
        self.last_seen = t


def sighting_weight(altitude, u, v, width, height):
    """Weight of one sighting: 1/alt^2, halved towards the image corners."""
    alt = max(1.0, altitude)
    if width > 0 and height > 0:
        du = (u - width / 2.0) / (width / 2.0)
        dv = (v - height / 2.0) / (height / 2.0)
        edge = min(1.0, math.hypot(du, dv) / math.sqrt(2.0))
    else:
        edge = 0.0
    return (1.0 / (alt * alt)) * (1.0 - 0.5 * edge)


class Registry:
    def __init__(self, merge_radius=4.0, confirm_sightings=3, max_survivors=50):
        self.merge_radius = merge_radius
        self.confirm = confirm_sightings
        self.max = max_survivors
        self.survivors = {}
        self.next_id = 1

    def add(self, x, y, weight, drone, t):
        """Add one sighting. Returns (survivor, event) with event 'new', 'confirmed' or ''."""
        best, bd = None, self.merge_radius
        for s in self.survivors.values():
            d = math.hypot(s.x - x, s.y - y)
            if d <= bd:
                best, bd = s, d
        if best is None:
            if len(self.survivors) >= self.max:
                return None, 'full'
            s = Survivor(self.next_id, x, y, weight, drone, t)
            self.survivors[s.id] = s
            self.next_id += 1
            if self.confirm <= 1:
                s.status = 'CONFIRMED'
                return s, 'confirmed'
            return s, 'new'
        best.add(x, y, weight, drone, t)
        if best.status == 'DETECTED' and best.n >= self.confirm:
            best.status = 'CONFIRMED'
            return best, 'confirmed'
        return best, ''

    def update(self, sid, status, drone='', drop=None):
        s = self.survivors.get(sid)
        if s is None or status not in STATUSES:
            return False
        s.status = status
        if status == 'ASSIGNED':
            s.assigned_to = drone
        elif status == 'CONFIRMED':
            s.assigned_to = ''
        if drop is not None and status == 'DELIVERED':
            s.drop = drop
        return True

    def confirmed(self):
        return [s for s in self.survivors.values() if s.status != 'DETECTED']
