from launch import LaunchDescription
from launch_ros.actions import Node

DRONES = ['uav1', 'uav2']


def generate_launch_description():
    bridge_args = []
    for ns in DRONES:
        bridge_args += [
            f'/{ns}/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            f'/{ns}/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ]
    nodes = [Node(package='ros_gz_bridge', executable='parameter_bridge',
                  arguments=bridge_args, output='screen')]
    for ns in DRONES:
        nodes.append(Node(package='nidar_swarm', executable='camera_relay',
                          namespace=ns, name='camera_relay', output='screen',
                          parameters=[{'max_fps': 5.0, 'jpeg_quality': 70}]))
    return LaunchDescription(nodes)
