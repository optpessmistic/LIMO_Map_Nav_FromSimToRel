from distutils.core import setup

from catkin_pkg.python_setup import generate_distutils_setup

setup(**generate_distutils_setup(
    packages=['limo_maze_ros1'],
    package_dir={'': 'src'},
))
