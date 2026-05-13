from setuptools import setup, Extension
from Cython.Build import cythonize
import numpy

# Cython extension for DWA implementation
extensions = [
    Extension(
        "dwa_planner.dwa_core",
        ["dwa_planner/dwa_core.pyx"],
        include_dirs=[numpy.get_include()],
        language="c"
    )
]

# Simple build configuration
setup(
    ext_modules=cythonize(extensions)
)