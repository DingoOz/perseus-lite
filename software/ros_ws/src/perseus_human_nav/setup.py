from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'perseus_human_nav'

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
        'Human hand/arm signal control (TC 3-21.60), safe nearest-human '
        'following, and optional terrain segmentation for Perseus Lite.'
    ),
    license='MIT',
    entry_points={
        'console_scripts': [
            'human_nav_node = perseus_human_nav.human_nav_node:main',
            'human_nav_tui = perseus_human_nav.human_nav_tui:main',
        ],
    },
)
