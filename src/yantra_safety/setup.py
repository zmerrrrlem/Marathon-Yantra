import os
from glob import glob

from setuptools import setup

package_name = 'yantra_safety'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'config', 'modes'), glob('config/modes/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yantra',
    maintainer_email='altairgmrt@gmail.com',
    description='Fall detection and safety node for Yantra humanoid',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fall_detector = yantra_safety.fall_detector:main',
            'recovery_manager = yantra_safety.recovery_manager:main',
        ],
    },
)
