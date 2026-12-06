import os
from glob import glob
from setuptools import setup

package_name = 'nidar_swarm'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='madhuri',
    maintainer_email='madipadigamadhuri@gmail.com',
    description='NIDAR RescueSwarm ROS 2 mission system',
    license='MIT',
    entry_points={
        'console_scripts': [
            'drone_agent = nidar_swarm.drone_agent:main',
            'basic_mission = nidar_swarm.basic_mission:main',
            'camera_relay = nidar_swarm.camera_relay:main',
            'boundary_loader = nidar_swarm.boundary_loader:main',
            'fleet_manager = nidar_swarm.fleet_manager:main',
            'payload = nidar_swarm.payload:main',
            'area_planner = nidar_swarm.area_planner:main',
            'detector = nidar_swarm.detector:main',
            'geotagger = nidar_swarm.geotagger:main',
            'survivor_registry = nidar_swarm.survivor_registry:main',
            'mission_manager = nidar_swarm.mission_manager:main',
            'gcs_display = nidar_swarm.gcs_display:main',
            'scorer = nidar_swarm.scorer:main',
            'colour_probe = nidar_swarm.colour_probe:main',
        ],
    },
)
