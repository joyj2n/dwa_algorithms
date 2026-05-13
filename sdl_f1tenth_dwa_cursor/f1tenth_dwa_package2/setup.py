from setuptools import setup, find_packages
from setuptools.extension import Extension
from Cython.Build import cythonize
import numpy as np

package_name = 'f1tenth_dwa_package'

extensions = [
    Extension(
        "f1tenth_dwa_package.controller.algorithm.dwa_core_cy",
        ["f1tenth_dwa_package/controller/algorithm/dwa_core_cy.pyx"],
        include_dirs=[np.get_include()],
        extra_compile_args=["-O3", "-march=native", "-ffast-math"],
    ),
]

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['f1tenth_dwa_package/config/dwa_params.yaml',
                                               'f1tenth_dwa_package/config/stanley_params.yaml']),
        ('share/' + package_name + '/launch', ['f1tenth_dwa_package/launch/launch_dwa_stanley.py']),
        ('share/' + package_name + '/rviz', ['f1tenth_dwa_package/visualization/dwa_visualization.rviz']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='SDL Lab',
    maintainer_email='sdl@pusan.ac.kr',
    description='F1TENTH DWA controller with Stanley path tracking',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dwa_stanley_controller = f1tenth_dwa_package.controller.dwa_stanley_node:main',
            'rviz2_visualization = f1tenth_dwa_package.visualization.visualization_node:main',
        ],
    },
    ext_modules=cythonize(extensions, language_level=3),
) 