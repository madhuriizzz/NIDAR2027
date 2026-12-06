"""Read a KML/KMZ boundary and convert it to local metres."""
import math
import zipfile
import xml.etree.ElementTree as ET

EARTH_R = 6378137.0
M_PER_DEG = math.radians(1.0) * EARTH_R      # about 111,319 m per degree


def _read_bytes(path):
    if path.lower().endswith('.kmz'):
        with zipfile.ZipFile(path) as z:
            name = next(n for n in z.namelist() if n.lower().endswith('.kml'))
            return z.read(name)
    with open(path, 'rb') as f:
        return f.read()


def _tag(el):
    return el.tag.split('}', 1)[-1]          # drop the XML namespace


def parse_coordinates(text):
    """'lon,lat,alt lon,lat,alt ...' -> [(lon, lat), ...] (ring closing point removed)."""
    pts = []
    for tok in (text or '').split():
        parts = tok.split(',')
        if len(parts) >= 2:
            pts.append((float(parts[0]), float(parts[1])))
    if len(pts) > 1 and pts[0] == pts[-1]:
        pts.pop()
    return pts


def parse_polygons(path):
    """Return [(name, [(lon, lat), ...]), ...] for every polygon outer ring in the file."""
    root = ET.fromstring(_read_bytes(path))
    found = []
    for pm in root.iter():
        if _tag(pm) != 'Placemark':
            continue
        name = ''
        for child in pm:
            if _tag(child) == 'name':
                name = (child.text or '').strip()
        for poly in pm.iter():
            if _tag(poly) != 'Polygon':
                continue
            for outer in poly.iter():
                if _tag(outer) != 'outerBoundaryIs':
                    continue
                for coords in outer.iter():
                    if _tag(coords) == 'coordinates':
                        found.append((name, parse_coordinates(coords.text)))
    return found


def to_local(points, ref_lat, ref_lon):
    """(lon, lat) degrees -> (east, north) metres from the reference point.
    A flat-earth approximation, accurate to millimetres over a few hundred metres."""
    c = math.cos(math.radians(ref_lat))
    return [((lon - ref_lon) * M_PER_DEG * c, (lat - ref_lat) * M_PER_DEG)
            for lon, lat in points]


def polygon_area(xy):
    """Shoelace formula, square metres."""
    a = 0.0
    for i in range(len(xy)):
        x1, y1 = xy[i]
        x2, y2 = xy[(i + 1) % len(xy)]
        a += x1 * y2 - x2 * y1
    return abs(a) / 2.0


def area_of_lonlat(points):
    ref_lon, ref_lat = points[0]
    return polygon_area(to_local(points, ref_lat, ref_lon))
