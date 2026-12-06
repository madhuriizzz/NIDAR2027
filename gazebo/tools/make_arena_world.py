#!/usr/bin/env python3
"""Generate the NIDAR reference arena (Annexure 4) for Gazebo.

Writes:
  ~/ardupilot_gazebo/models/nidar_arena/       field, pad, boundary, obstacles, 10 survivors
  ~/ardupilot_gazebo/worlds/nidar_arena.sdf    your working iris world + the arena + 2 drones
  ~/NIDAR2027/gazebo/...                        copies, and survivors_truth.json (ground truth)
Also writes ~/NIDAR2027/data/arena_boundary.kml (the mission boundary file). The pad is put
at ArduPilot's default SITL location (CMAC); pass LAT LON if your SITL starts elsewhere:
    make_arena_world.py LAT LON
Frame: origin = launch pad centre, x = east, y = north, metres.
"""
import json
import math
import os
import re
import shutil
import sys

HOME = os.path.expanduser('~')
MODELS = os.path.join(HOME, 'ardupilot_gazebo', 'models')
WORLDS = os.path.join(HOME, 'ardupilot_gazebo', 'worlds')
REPO = os.path.join(HOME, 'NIDAR2027')

FIELD = dict(e0=-200.0, e1=200.0, n0=-13.0, n1=237.0)       # 400 m x 250 m = 10 ha
PAD = 3.66

# Traced from Figure 1; the real survivor positions are undisclosed.
SURVIVORS = [(-152, 177), (-90, 158), (-20, 137), (40, 193), (100, 177),
             (160, 147), (-130, 82), (-11, 87), (74, 47), (165, 17)]
SURVIVOR_YAWS = [20, 100, 200, 310, 45, 150, 270, 10, 80, 330]        # degrees
# east, north, size east, size north, height (heights are an assumption)
OBSTACLES = [(-46, 137, 13, 8, 6), (-10, 116, 17, 10, 8), (-132, 96, 15, 9, 5),
             (33, 72, 11, 14, 6), (-118, 64, 9, 9, 4), (-82, 65, 12, 12, 5)]
# model, instance name, east, north of the spawn point (inside the 3.66 m pad)
SITL_HOME = (-35.363261, 149.165230)     # ArduPilot default SITL location 'CMAC'
DRONES = [('iris_with_ardupilot', 'iris1', -0.9, 0.0),
          ('iris_with_ardupilot_2', 'iris2', 0.9, 0.0)]

GRASS, RED, GREEN, GREY, ORANGE = ((0.30, 0.50, 0.22), (0.85, 0.10, 0.10),
                                   (0.20, 0.80, 0.20), (0.60, 0.60, 0.62), (1.0, 0.40, 0.0))


def material(rgb, emissive=0.0):
    r, g, b = rgb
    return (f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
            f'<specular>0.05 0.05 0.05 1</specular>'
            f'<emissive>{r * emissive:.2f} {g * emissive:.2f} {b * emissive:.2f} 1</emissive>'
            f'</material>')


def box(name, x, y, z, sx, sy, sz, rgb, collision=False, emissive=0.0):
    geom = f'<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
    s = (f'<visual name="{name}"><pose>{x} {y} {z} 0 0 0</pose>{geom}'
         f'{material(rgb, emissive)}</visual>\n')
    if collision:
        s += f'<collision name="{name}_col"><pose>{x} {y} {z} 0 0 0</pose>{geom}</collision>\n'
    return s


def terrain():
    e0, e1, n0, n1 = FIELD['e0'], FIELD['e1'], FIELD['n0'], FIELD['n1']
    cx, cy, w, h = (e0 + e1) / 2, (n0 + n1) / 2, e1 - e0, n1 - n0
    s = '<link name="terrain">\n'
    # the grass is the ground: it needs a collision, or everything falls through it
    s += box('grass', cx, cy, 0.005, w + 20, h + 20, 0.01, GRASS, collision=True)
    t = 0.8                                                  # boundary strip width
    s += box('fence_south', cx, n0, 0.015, w, t, 0.01, RED, emissive=0.5)
    s += box('fence_north', cx, n1, 0.015, w, t, 0.01, RED, emissive=0.5)
    s += box('fence_west', e0, cy, 0.015, t, h, 0.01, RED, emissive=0.5)
    s += box('fence_east', e1, cy, 0.015, t, h, 0.01, RED, emissive=0.5)
    for i, (e, n) in enumerate([(e0, n0), (e1, n0), (e1, n1), (e0, n1)]):
        s += box(f'post_{i}', e, n, 1.5, 0.3, 0.3, 3.0, RED)
    s += box('pad', 0, 0, 0.015, PAD, PAD, 0.01, GREEN, collision=True, emissive=0.3)
    for i, (e, n, se, sn, hgt) in enumerate(OBSTACLES, 1):
        s += box(f'obstacle_{i}', e, n, 0.01 + hgt / 2, se, sn, hgt, GREY, collision=True)
    return s + '</link>\n'


def survivor(i, e, n, yaw_deg):
    return (f'<link name="survivor_{i}"><pose>{e} {n} 0.01 0 0 {math.radians(yaw_deg):.4f}</pose>\n'
            f'<visual name="body"><pose>0 0 0.125 0 0 0</pose><geometry><box>'
            f'<size>1.7 0.5 0.25</size></box></geometry>{material(ORANGE, 0.4)}</visual>\n'
            f'<visual name="head"><pose>0.95 0 0.15 0 0 0</pose><geometry><sphere>'
            f'<radius>0.13</radius></sphere></geometry>{material(ORANGE, 0.4)}</visual>\n'
            f'</link>\n')


def write_model():
    d = os.path.join(MODELS, 'nidar_arena')
    os.makedirs(d, exist_ok=True)
    sdf = '<?xml version="1.0"?>\n<sdf version="1.9">\n<model name="nidar_arena">\n<static>true</static>\n'
    sdf += terrain()
    for i, ((e, n), yaw) in enumerate(zip(SURVIVORS, SURVIVOR_YAWS), 1):
        sdf += survivor(i, e, n, yaw)
    sdf += '</model>\n</sdf>\n'
    open(os.path.join(d, 'model.sdf'), 'w').write(sdf)
    open(os.path.join(d, 'model.config'), 'w').write(
        '<?xml version="1.0"?>\n<model><name>nidar_arena</name><version>1.0</version>'
        '<sdf version="1.9">model.sdf</sdf><description>NIDAR reference arena</description></model>\n')
    return d


def build_world():
    base = next((os.path.join(WORLDS, c) for c in
                 ('iris_runway_2.sdf.bak', 'iris_runway_2.sdf', 'iris_runway.sdf')
                 if os.path.exists(os.path.join(WORLDS, c))), None)
    if base is None:
        sys.exit('no iris_runway world found in ' + WORLDS)
    s = open(base).read()
    inc = re.compile(r'[ \t]*<include>.*?</include>[ \t]*\n?', re.S)
    s = inc.sub(lambda m: '' if re.search(
        r'model://(runway|iris_with_[A-Za-z0-9_]+|nidar_arena)', m.group(0)) else m.group(0), s)
    if 'gz-sim-sensors-system' not in s:                       # cameras need this
        m = re.search(r'<world name="[^"]*">', s)
        s = s[:m.end()] + (
            '\n    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
            '\n      <render_engine>ogre2</render_engine>\n    </plugin>\n') + s[m.end():]
    items = ('\n    <include>\n      <uri>model://nidar_arena</uri>\n'
             '      <name>nidar_arena</name>\n    </include>\n')
    for model, name, e, n in DRONES:
        items += (f'\n    <include>\n      <uri>model://{model}</uri>\n      <name>{name}</name>\n'
                  f'      <pose degrees="true">{e} {n} 0.195 0 0 90</pose>\n    </include>\n')
    idx = s.rfind('</world>')
    s = s[:idx] + items + s[idx:]
    out = os.path.join(WORLDS, 'nidar_arena.sdf')
    open(out, 'w').write(s)
    return base, out


def write_truth():
    truth = dict(
        frame='origin = launch pad centre, x east, y north, metres',
        field=FIELD,
        survivors=[dict(id=i, east=e, north=n) for i, (e, n) in enumerate(SURVIVORS, 1)],
        obstacles=[dict(east=e, north=n, size_east=se, size_north=sn, height=h)
                   for e, n, se, sn, h in OBSTACLES])
    os.makedirs(os.path.join(REPO, 'gazebo'), exist_ok=True)
    path = os.path.join(REPO, 'gazebo', 'survivors_truth.json')
    json.dump(truth, open(path, 'w'), indent=2)
    return path


def write_kml(lat0, lon0):
    m_deg = 111319.49

    def ll(e, n):
        return lon0 + e / (m_deg * math.cos(math.radians(lat0))), lat0 + n / m_deg

    f = FIELD
    ring = [(f['e0'], f['n0']), (f['e1'], f['n0']), (f['e1'], f['n1']), (f['e0'], f['n1'])]
    coords = ' '.join('%.8f,%.8f,0' % ll(e, n) for e, n in ring + [ring[0]])
    os.makedirs(os.path.join(REPO, 'data'), exist_ok=True)
    path = os.path.join(REPO, 'data', 'arena_boundary.kml')
    open(path, 'w').write(
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<kml xmlns="http://www.opengis.net/kml/2.2"><Document>\n'
        '<Placemark><name>mission boundary</name><Polygon><outerBoundaryIs><LinearRing>\n'
        f'<coordinates>{coords}</coordinates>\n'
        '</LinearRing></outerBoundaryIs></Polygon></Placemark>\n</Document></kml>\n')
    return path


if __name__ == '__main__':
    model_dir = write_model()
    base, world = build_world()
    truth = write_truth()
    os.makedirs(os.path.join(REPO, 'gazebo', 'worlds'), exist_ok=True)
    shutil.copytree(model_dir, os.path.join(REPO, 'gazebo', 'models', 'nidar_arena'),
                    dirs_exist_ok=True)
    shutil.copy(world, os.path.join(REPO, 'gazebo', 'worlds', 'nidar_arena.sdf'))
    print('model :', model_dir)
    print('world :', world, '(built from', os.path.basename(base) + ')')
    print('truth :', truth)
    lat, lon = (float(sys.argv[1]), float(sys.argv[2])) if len(sys.argv) >= 3 else SITL_HOME
    print('kml   :', write_kml(lat, lon), f'(pad at {lat:.6f}, {lon:.6f})')
    area = (FIELD['e1'] - FIELD['e0']) * (FIELD['n1'] - FIELD['n0'])
    print(f'field {area:.0f} m2 = {area / 1e4:.1f} ha, {len(SURVIVORS)} survivors, '
          f'{len(OBSTACLES)} obstacles')
