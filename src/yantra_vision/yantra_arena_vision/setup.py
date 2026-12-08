import os
from glob import glob

from setuptools import setup

package_name = 'yantra_arena_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yantra',
    maintainer_email='altairgmrt@gmail.com',
    description='Dummy arena vision (Gazebo pose-backed) and vision-driven marathon navigator for Yantra',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dummy_arena_vision = yantra_arena_vision.dummy_vision_node:main',
            'arena_navigator = yantra_arena_vision.arena_navigator_node:main',
            'head_tracker = yantra_arena_vision.head_tracker_node:main',
        ],
    },
)
