cmake_minimum_required(VERSION 3.0.2)
project(jetbot_expert)
find_package(catkin REQUIRED COMPONENTS rospy std_msgs sensor_msgs geometry_msgs)
catkin_package()
catkin_install_python(PROGRAMS
  scripts/jetbot_cmdvel.py
  scripts/start_flag_gpio.py
  scripts/jetbot_camera_node.py
  scripts/vision_line_node.py
  scripts/pd_controller.py
  scripts/api_map_client.py
  scripts/planner_a_node.py
  scripts/state_machine_a.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY launch/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch)
