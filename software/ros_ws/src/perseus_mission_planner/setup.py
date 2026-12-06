from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'perseus_mission_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*.sh')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='DingoOz',
    maintainer_email='nigel.hungerfordsymes@gmail.com',
    description=(
        'Interactive SLAM mapping, waypoint mission planner, YOLO/human ISR '
        'capture, and local LLM After Action Report generator for Perseus Lite.'
    ),
    license='MIT',
    entry_points={
        'console_scripts': [
            'mission_planner_node = perseus_mission_planner.mission_planner_node:main',
            'generate_aar = perseus_mission_planner.aar_generator:main',
        ],
    },
)
