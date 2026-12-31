cmake_minimum_required(VERSION 3.10)
project(gps_handoff)
find_package(catkin REQUIRED COMPONENTS nav_msgs rospy sensor_msgs std_msgs)
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS scripts/sim_fix.py scripts/fuse.py scripts/localize.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
