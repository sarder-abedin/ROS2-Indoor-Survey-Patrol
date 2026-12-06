cmake_minimum_required(VERSION 3.16)
project(survey_patrol_bringup NONE)

find_package(ament_cmake REQUIRED)

# Data only: installed under share/survey_patrol_bringup
install(DIRECTORY config launch maps models rviz worlds
        DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/make_warehouse.py scripts/px4_rcS_drone.sh
        DESTINATION lib/${PROJECT_NAME})
# run by launch/drone_slam.launch.py from the package's share folder
install(PROGRAMS scripts/slam_activate.sh
        DESTINATION share/${PROJECT_NAME}/scripts)

ament_package()
