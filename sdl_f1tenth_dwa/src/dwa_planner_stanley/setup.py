from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'dwa_planner_stanley'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'path'), glob('path/*.npy')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='Dynamic Window Approach (DWA) path planner with Stanley controller for F1TENTH',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dwa_stanley_node = dwa_planner_stanley.dwa_stanley_node:main',
            'visualization_node = dwa_planner_stanley.visualization:main',
            'test_publisher = dwa_planner_stanley.test_publisher:main',
        ],
    },
)