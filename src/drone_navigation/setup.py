from glob import glob

from setuptools import find_packages
from setuptools import setup

package_name = 'drone_navigation'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config/scenarios', glob('config/scenarios/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tetiana Danylo',
    maintainer_email='tetiana.danylo@lpnu.ua',
    description='Autonomous maze flight with A* planning (course project, variant 6)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mission_node = drone_navigation.ros.mission_node:main',
            'tf_bridge_node = drone_navigation.ros.tf_bridge_node:main',
            'obstacle_manager = drone_navigation.ros.obstacle_manager_node:main',
        ],
    },
)
