from launch import LaunchDescription
from launch_ros.actions import Node

# (namespace, flight altitude m, spawn east m, spawn north m) in the Gazebo world
DRONES = [
    ('uav1', 10.0, -0.9, 0.0),
    ('uav2', 14.0, 0.9, 0.0),
]
# east, north of each drone's target in the shared world frame
TARGETS = [20.0, 0.0, 20.0, 10.0]


def generate_launch_description():
    nodes = []
    for ns, alt, east, north in DRONES:
        nodes.append(Node(
            package='nidar_swarm', executable='drone_agent',
            namespace=ns, name='drone_agent', output='screen',
            parameters=[{'alt': alt, 'spawn_east': east, 'spawn_north': north}]))
    nodes.append(Node(
        package='nidar_swarm', executable='basic_mission',
        name='basic_mission', output='screen',
        parameters=[{'drones': [d[0] for d in DRONES], 'targets': TARGETS}]))
    return LaunchDescription(nodes)
