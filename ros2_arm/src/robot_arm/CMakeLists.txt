cmake_minimum_required(VERSION 3.8)
project(robot_arm)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/PickAndPlace.action"
  DEPENDENCIES geometry_msgs
)

install(DIRECTORY urdf worlds launch rviz config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/pick_and_place_server.py scripts/kinematics.py
        scripts/trajectory_adapter.py scripts/moveit_pick_and_place_server.py
        DESTINATION lib/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
