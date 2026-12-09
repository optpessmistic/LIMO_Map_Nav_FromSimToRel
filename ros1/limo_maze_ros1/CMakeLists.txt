cmake_minimum_required(VERSION 2.8.3)
project(limo_maze_ros1)

find_package(catkin REQUIRED)
catkin_package()

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch)
