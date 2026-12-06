#!/usr/bin/env python3
"""Add a downward-facing camera to both drone models and enable sensor rendering in the world."""
import os
import re
import shutil

HOME = os.path.expanduser('~')
MODELS = os.path.join(HOME, 'ardupilot_gazebo', 'models')
WORLD = os.path.join(HOME, 'ardupilot_gazebo', 'worlds', 'iris_runway_2.sdf')
DRONES = [('iris_with_ardupilot', 'uav1'), ('iris_with_ardupilot_2', 'uav2')]

CAMERA = """
    <link name="camera_link">
      <pose>0 0 -0.06 0 1.5708 0</pose>
      <inertial>
        <mass>0.01</mass>
        <inertia><ixx>1e-6</ixx><iyy>1e-6</iyy><izz>1e-6</izz></inertia>
      </inertial>
      <sensor name="downward_camera" type="camera">
        <always_on>1</always_on>
        <update_rate>10</update_rate>
        <visualize>false</visualize>
        <topic>@NS@/camera/image_raw</topic>
        <camera>
          <horizontal_fov>1.3963</horizontal_fov>
          <image>
            <width>640</width>
            <height>480</height>
            <format>R8G8B8</format>
          </image>
          <clip><near>0.1</near><far>300</far></clip>
        </camera>
      </sensor>
    </link>
    <joint name="camera_joint" type="fixed">
      <parent>iris_with_standoffs::base_link</parent>
      <child>camera_link</child>
    </joint>
"""

SENSORS_PLUGIN = """
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
"""


def backup(path):
    if not os.path.exists(path + '.bak'):
        shutil.copy(path, path + '.bak')


def patch_model(name, ns):
    path = os.path.join(MODELS, name, 'model.sdf')
    if not os.path.exists(path):
        print(f'{name}: {path} does not exist')
        return
    s = open(path).read()
    if 'downward_camera' in s:
        print(f'{name}: camera already present')
        return
    if 'model://iris_with_standoffs' not in s and '<link name="base_link"' not in s:
        print(f'{name}: no link named base_link. Run: grep -n "<link name" {path}  and send me the output')
        return
    backup(path)
    idx = s.rfind('</model>')
    s = s[:idx] + CAMERA.replace('@NS@', ns) + s[idx:]
    open(path, 'w').write(s)
    print(f'{name}: camera added, topic /{ns}/camera/image_raw')


def patch_world():
    if not os.path.exists(WORLD):
        print('world: iris_runway_2.sdf not found (skipped; the arena generator builds its own world)')
        return
    s = open(WORLD).read()
    if 'gz-sim-sensors-system' in s:
        print('world: sensors system already present')
        return
    backup(WORLD)
    m = re.search(r'<world name="[^"]*">', s)
    s = s[:m.end()] + SENSORS_PLUGIN + s[m.end():]
    open(WORLD, 'w').write(s)
    print('world: sensors system added')


for model, ns in DRONES:
    patch_model(model, ns)
patch_world()
