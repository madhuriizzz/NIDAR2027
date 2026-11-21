"""
NIDAR M1 RescueSwarm - KML Mission Area Divider
==================================================
Takes the mission-area boundary KML (whatever the organisers give you, or
a placeholder you draw yourself in Google Earth / Google My Maps for
testing) and:

  1. Parses the polygon boundary out of the KML (plain XML - no exotic
     libraries needed for reading)
  2. Splits it into N equal-width strips (one per drone), clipped to the
     ACTUAL polygon shape using shapely - so this works even if your
     mission area isn't a perfect rectangle
  3. Generates a boustrophedon (lawnmower) search path inside each drone's
     clipped sector
  4. Writes out one KML file per drone (sector boundary + search path) so
     you can load them into Google Earth / QGroundControl / Mission Planner
     to sanity-check visually before flying anything
  5. Also saves a PNG plot for a quick look without needing GIS software

Usage:
    python3 kml_area_divider.py sample_mission_area.kml --drones 3

Why this matters: this is the exact same area-division logic from
COORDINATION_DESIGN.md and swarm_simulation.py, just now operating on REAL
lat/lon coordinates parsed from a REAL boundary file instead of a made-up
rectangle in meters. This is the step that connects your coordination
algorithm to the actual competition arena.
"""

import argparse
import re
import xml.etree.ElementTree as ET
from shapely.geometry import Polygon, box
from shapely.ops import split as shapely_split
import matplotlib.pyplot as plt


def parse_kml_polygon(kml_path):
    """Extract the first Polygon's outer-boundary coordinates from a KML file.
    Returns a list of (lon, lat) tuples."""
    tree = ET.parse(kml_path)
    root = tree.getroot()

    # KML uses a namespace - handle it generically rather than hardcoding a version
    ns_match = re.match(r'\{(.*)\}', root.tag)
    ns = {'kml': ns_match.group(1)} if ns_match else {}

    coords_elem = root.find('.//kml:Polygon/kml:outerBoundaryIs/kml:LinearRing/kml:coordinates', ns)
    if coords_elem is None:
        # fallback: try without namespace (some KML exports omit it)
        coords_elem = root.find('.//Polygon/outerBoundaryIs/LinearRing/coordinates')
    if coords_elem is None:
        raise ValueError("No Polygon found in KML. Check the file has a "
                          "<Polygon><outerBoundaryIs><LinearRing><coordinates> block.")

    raw = coords_elem.text.strip()
    points = []
    for triplet in raw.split():
        parts = triplet.split(',')
        lon, lat = float(parts[0]), float(parts[1])
        points.append((lon, lat))
    return points


def divide_polygon_into_strips(polygon: Polygon, n_drones: int):
    """Splits a polygon into n equal-width vertical (longitude-wise) strips,
    clipped to the polygon's actual shape. Works for irregular polygons,
    not just rectangles."""
    minx, miny, maxx, maxy = polygon.bounds
    strip_width = (maxx - minx) / n_drones

    sectors = []
    for i in range(n_drones):
        x0 = minx + i * strip_width
        x1 = minx + (i + 1) * strip_width
        strip_box = box(x0, miny, x1, maxy)
        clipped = polygon.intersection(strip_box)
        sectors.append(clipped)
    return sectors


def generate_boustrophedon_path(sector: Polygon, n_passes=6):
    """Generates a simple lawnmower path within a sector's bounding box,
    clipped so waypoints stay reasonably within the polygon. For irregular
    sector shapes this is a simplification (bounding-box lawnmower) - good
    enough for planning/visualization; your onboard path executor should
    still respect the actual geofence polygon as the hard boundary."""
    minx, miny, maxx, maxy = sector.bounds
    path = []
    step = (maxy - miny) / n_passes if n_passes > 0 else (maxy - miny)
    y = miny
    direction = 1
    for _ in range(n_passes + 1):
        if direction == 1:
            path.append((minx, y))
            path.append((maxx, y))
        else:
            path.append((maxx, y))
            path.append((minx, y))
        y += step
        direction *= -1
    return path


def write_kml(filename, sector_polygon, path_points, drone_id):
    """Writes a per-drone KML with the sector boundary (Polygon) and the
    planned search path (LineString) - importable into Google Earth /
    QGroundControl / Mission Planner for visual sanity-checking."""
    def coords_str(coords, close=False):
        pts = list(coords)
        if close and pts[0] != pts[-1]:
            pts.append(pts[0])
        return " ".join(f"{lon},{lat},0" for lon, lat in pts)

    if sector_polygon.geom_type == "Polygon":
        boundary_coords = list(sector_polygon.exterior.coords)
    elif sector_polygon.geom_type == "MultiPolygon":
        # take the largest piece if clipping produced multiple fragments
        largest = max(sector_polygon.geoms, key=lambda p: p.area)
        boundary_coords = list(largest.exterior.coords)
    else:
        boundary_coords = []

    kml = f"""<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2">
  <Document>
    <name>Drone {drone_id} Sector</name>
    <Placemark>
      <name>Drone {drone_id} - Search Sector</name>
      <Style><LineStyle><color>ff0000ff</color><width>2</width></LineStyle>
        <PolyStyle><color>4d0000ff</color></PolyStyle></Style>
      <Polygon>
        <outerBoundaryIs>
          <LinearRing>
            <coordinates>{coords_str(boundary_coords, close=True)}</coordinates>
          </LinearRing>
        </outerBoundaryIs>
      </Polygon>
    </Placemark>
    <Placemark>
      <name>Drone {drone_id} - Search Path</name>
      <Style><LineStyle><color>ff00ff00</color><width>3</width></LineStyle></Style>
      <LineString>
        <coordinates>{coords_str(path_points)}</coordinates>
      </LineString>
    </Placemark>
  </Document>
</kml>"""
    with open(filename, 'w') as f:
        f.write(kml)


def plot_result(polygon, sectors, paths, out_png):
    fig, ax = plt.subplots(figsize=(10, 7))
    colors = ['#e74c3c', '#3498db', '#2ecc71', '#f39c12', '#9b59b6']

    x, y = polygon.exterior.xy
    ax.plot(x, y, 'k--', linewidth=1.5, label='Mission area boundary')

    for i, (sector, path) in enumerate(zip(sectors, paths)):
        c = colors[i % len(colors)]
        if sector.geom_type == "Polygon" and not sector.is_empty:
            sx, sy = sector.exterior.xy
            ax.fill(sx, sy, alpha=0.15, color=c)
        path_x = [p[0] for p in path]
        path_y = [p[1] for p in path]
        ax.plot(path_x, path_y, color=c, linewidth=1, label=f'Drone {i+1} path')

    ax.set_xlabel('Longitude')
    ax.set_ylabel('Latitude')
    ax.set_title('Mission Area Divided Into Drone Sectors')
    ax.legend(fontsize=8)
    ax.set_aspect('equal')
    plt.tight_layout()
    plt.savefig(out_png, dpi=150)
    print(f"Saved visualization to {out_png}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("kml_file", help="Path to the mission area boundary KML")
    parser.add_argument("--drones", type=int, default=3, help="Number of drones/sectors")
    parser.add_argument("--passes", type=int, default=6, help="Lawnmower passes per sector")
    args = parser.parse_args()

    print(f"Parsing {args.kml_file}...")
    raw_coords = parse_kml_polygon(args.kml_file)
    polygon = Polygon(raw_coords)
    print(f"Mission area parsed: {len(raw_coords)} boundary points, "
          f"bounds={polygon.bounds}")

    sectors = divide_polygon_into_strips(polygon, args.drones)
    paths = [generate_boustrophedon_path(s, args.passes) for s in sectors]

    for i, (sector, path) in enumerate(zip(sectors, paths), start=1):
        out_file = f"drone_{i}_sector.kml"
        write_kml(out_file, sector, path, i)
        print(f"Drone {i}: sector area ~{sector.area:.8f} deg^2, "
              f"{len(path)} waypoints -> written to {out_file}")

    plot_result(polygon, sectors, paths, "mission_area_divided.png")
