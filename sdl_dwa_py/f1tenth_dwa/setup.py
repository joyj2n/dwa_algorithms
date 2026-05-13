#!/usr/bin python3

# Copyright (c) 2024 System Dynamics Lab (SDL) at Pusan National University
# , South Korea (PNU)
# SDL Homepage, see <https://sites.google.com/view/sysdyn/home?authuser=0>
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.
# 
# Professor : Seunghun Baek
# Authors   : Jaewoon Lee (M.S student at SDL), email: jaewoon99@pusan.ac.kr
#             Jaewon Lee  (M.S student at SDL), email: risiowon@pusan.ac.kr

from setuptools import setup, Extension, find_packages
from Cython.Build import cythonize
import numpy as np
import os
import platform

# Detect ARM architecture (Jetson)
is_arm = platform.machine().startswith('aarch64')

# Compiler flags
extra_compile_args = ['-O3', '-ffast-math']
if is_arm:
    # ARM-specific optimizations for Jetson Orin Nano
    extra_compile_args.extend([
        '-march=armv8.2-a',
        '-mcpu=cortex-a78',
        '-mtune=cortex-a78',
        '-funsafe-math-optimizations',
        '-ftree-vectorize',
    ])

# Define Cython extensions
extensions = [
    Extension(
        "f1tenth_dwa.dwa_algorithm.dwa_core",
        ["f1tenth_dwa/dwa_algorithm/dwa_core.pyx"],
        include_dirs=[np.get_include()],
        extra_compile_args=extra_compile_args,
    ),
]

setup(
    name="f1tenth_dwa",
    version="0.1.0",
    description="F1TENTH Dynamic Window Approach Controller",
    author="Jaewoon Lee, Jaewon Lee",
    author_email="jaewoon99@pusan.ac.kr",
    packages=find_packages(),
    include_package_data=True,
    ext_modules=cythonize(
        extensions,
        compiler_directives={
            'language_level': 3,
            'boundscheck': False,
            'wraparound': False,
            'cdivision': True,
            'initializedcheck': False,
            'nonecheck': False,
        },
    ),
    install_requires=[
        'numpy>=1.21.0',
        'pynput>=1.7.3',
        'matplotlib>=3.5.0',
        'numba>=0.56.0',
    ],
    package_data={
        'f1tenth_dwa': ['config/*.yaml'],
    },
    entry_points={
        'console_scripts': [
            'dwa_controller_node=f1tenth_dwa.dwa_controller_node:main',
            'dwa_controller_realtime_node=f1tenth_dwa.dwa_controller_realtime_node:main',
        ],
    },
    python_requires='>=3.8',
) 