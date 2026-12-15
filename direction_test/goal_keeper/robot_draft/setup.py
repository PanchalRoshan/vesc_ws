import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'sabby_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'behavior_trees'), glob('behavior_trees/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sabhack',
    maintainer_email='mi.sabhack@gmail.com',
    description='Navigation helpers for Sabby Robby',
    license='MIT',
    entry_points={
        'console_scripts': [
            'twist_to_duty = sabby_nav.twist_to_duty:main',
            'scan_cleaner = sabby_nav.scan_cleaner:main',      # 2026-11-28: camera scan for the costmaps
            'goal_keeper = sabby_nav.goal_keeper:main',        # 2026-12-13: RViz goals kept away from walls
        ],
    },
)
