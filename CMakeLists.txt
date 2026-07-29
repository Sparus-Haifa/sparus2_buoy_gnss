cmake_minimum_required(VERSION 3.0.2)
project(sparus2_buoy_gnss)

find_package(catkin REQUIRED COMPONENTS
  rospy
  sensor_msgs
  std_msgs
  nmea_gps
)

catkin_python_setup()

catkin_package(
  CATKIN_DEPENDS rospy sensor_msgs std_msgs nmea_gps
)

catkin_install_python(PROGRAMS
  scripts/buoy_gnss_node.py
  scripts/gps_selector_node.py
  scripts/gps_nmea_tcp_diag.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_nmea_parser.py)
  catkin_add_nosetests(test/test_gps_selector.py)
endif()
