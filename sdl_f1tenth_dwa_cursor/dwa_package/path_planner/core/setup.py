# path_planner/core/setup.py
# build_ext --inplace
from setuptools import setup
from Cython.Build import cythonize
import numpy as np

setup(
    name="secured",
    ext_modules=cythonize("result_logger.py", compiler_directives={'language_level': "3"}),
    include_dirs=[np.get_include()],
    )
