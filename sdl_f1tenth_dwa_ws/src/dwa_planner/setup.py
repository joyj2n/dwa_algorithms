from setuptools import setup, find_packages
from glob import glob
import os

package_name = 'dwa_planner'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('lib', package_name), glob('scripts/dwa_planner_node')),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=False,  # Required for Cython modules
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='DWA Planner with Stanley Controller for F1TENTH',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dwa_planner_node = dwa_planner.dwa_node:main',
        ],
    },
    # Include necessary Python modules
    py_modules=['dwa_planner.dwa_pure'],
)
