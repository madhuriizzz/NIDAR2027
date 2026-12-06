"""The whole RescueSwarm mission in simulation (start the sim first: start_sim.sh).

  ros2 launch nidar_swarm sim_mission.launch.py                  # press Start on the display
  ros2 launch nidar_swarm sim_mission.launch.py auto_start:=true  # starts by itself when ready
  ros2 launch nidar_swarm sim_mission.launch.py kml:=/path/to/boundary.kml

Per drone (in its namespace): drone_agent, payload, detector, geotagger.
Ground: fleet_manager, boundary_loader, area_planner, survivor_registry,
        mission_manager, gcs_display (http://localhost:8080), scorer.
The camera bridge and camera_relay come from sim_camera.launch.py (start_sim.sh runs it).
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HOME = os.path.expanduser('~')
# namespace, flight altitude (m), spawn east (m), spawn north (m), kits on board
DRONES = [
    ('uav1', 10.0, -0.9, 0.0, 5),
    ('uav2', 14.0, 0.9, 0.0, 5),
]
TRUTH = os.path.join(HOME, 'NIDAR2027', 'gazebo', 'survivors_truth.json')


def as_bool(text):
    return str(text).strip().lower() in ('1', 'true', 'yes', 'on')


def nodes(context):
    kml = LaunchConfiguration('kml').perform(context)
    auto_start = as_bool(LaunchConfiguration('auto_start').perform(context))
    port = int(LaunchConfiguration('port').perform(context))
    score = as_bool(LaunchConfiguration('score').perform(context))
    ids = [d[0] for d in DRONES]
    out = []
    for ns, alt, east, north, kits in DRONES:
        out += [
            Node(package='nidar_swarm', executable='drone_agent', namespace=ns,
                 name='drone_agent', output='screen',
                 parameters=[{'alt': alt, 'spawn_east': east, 'spawn_north': north,
                              'drone_id': ns}]),
            Node(package='nidar_swarm', executable='payload', namespace=ns,
                 name='payload', output='screen', parameters=[{'kits': kits}]),
            Node(package='nidar_swarm', executable='detector', namespace=ns,
                 name='detector', output='screen', parameters=[{'max_fps': 5.0}]),
            Node(package='nidar_swarm', executable='geotagger', namespace=ns,
                 name='geotagger', output='screen', parameters=[{'drone_id': ns}]),
        ]
    homes = []
    for d in DRONES:
        homes += [d[2], d[3]]
    out += [
        Node(package='nidar_swarm', executable='fleet_manager', name='fleet_manager',
             output='screen', parameters=[{'drones': ids}]),
        Node(package='nidar_swarm', executable='boundary_loader', name='boundary_loader',
             output='screen',
             parameters=[{'kml_path': kml, 'ref_offset_east': DRONES[0][2],
                          'ref_offset_north': DRONES[0][3]}]),
        Node(package='nidar_swarm', executable='area_planner', name='area_planner',
             output='screen',
             parameters=[{'drones': ids, 'altitudes': [d[1] for d in DRONES]}]),
        Node(package='nidar_swarm', executable='survivor_registry', name='survivor_registry',
             output='screen', parameters=[{'drones': ids}]),
        Node(package='nidar_swarm', executable='mission_manager', name='mission_manager',
             output='screen',
             parameters=[{'drones': ids, 'homes': homes, 'auto_start': auto_start}]),
        Node(package='nidar_swarm', executable='gcs_display', name='gcs_display',
             output='screen', parameters=[{'drones': ids, 'port': port}]),
    ]
    if score and os.path.exists(TRUTH):
        out.append(Node(package='nidar_swarm', executable='scorer', name='scorer',
                        output='screen', parameters=[{'truth_path': TRUTH}]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('kml', default_value=os.path.join(
            HOME, 'NIDAR2027', 'data', 'arena_boundary.kml'),
            description='boundary file (empty: load it from the display)'),
        DeclareLaunchArgument('auto_start', default_value='false'),
        DeclareLaunchArgument('port', default_value='8080'),
        DeclareLaunchArgument('score', default_value='true',
                              description='run the scorer against survivors_truth.json'),
        OpaqueFunction(function=nodes),
    ])
