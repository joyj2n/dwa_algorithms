from setuptools import setup, Extension
from Cython.Build import cythonize
import numpy

# DWA Extension - super simple version with minimal typing
dwa_core_extension = Extension(
    "dwa_planner.dwa_core",
    ["dwa_planner/dwa_core_basic.pyx"],
    include_dirs=[numpy.get_include()],
    language="c"
)

setup(
    name="dwa_planner",
    ext_modules=cythonize(
        [dwa_core_extension],
        compiler_directives={
            'language_level': 3,
            'binding': True  # Enable Python binding mode
        }
    ),
    zip_safe=False  # Required for Cython modules
)