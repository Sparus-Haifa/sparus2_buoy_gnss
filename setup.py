#!/usr/bin/env python3

from distutils.core import setup
from catkin_pkg.python_setup import generate_distutils_setup

d = generate_distutils_setup(
    packages=["sparus2_buoy_gnss"],
    package_dir={"": "src"},
)

setup(**d)
