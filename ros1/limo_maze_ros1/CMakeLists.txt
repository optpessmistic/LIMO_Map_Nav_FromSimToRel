cmake_minimum_required(VERSION 2.8.3)
project(limo_maze_ros1)

find_package(catkin REQUIRED)
catkin_python_setup()
catkin_package()

catkin_install_python(PROGRAMS
  scripts/can_mapper.py
  scripts/annotate_map.py
  scripts/explore_maze.py
  scripts/red_rgbd_detector.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
