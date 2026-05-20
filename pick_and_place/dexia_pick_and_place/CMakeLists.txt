cmake_minimum_required(VERSION 3.8)
project(dexia_pick_and_place)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

set(DEXIA_MTC_CORE_DEPS
  geometry_msgs
  moveit_core
  moveit_msgs
  moveit_ros_planning_interface
  moveit_task_constructor_core
  rclcpp
  sensor_msgs
  shape_msgs
  tf2_ros
  tf2_eigen
  tf2_geometry_msgs
  trajectory_msgs
)

add_executable(mtc_tutorial src/mtc_node.cpp)
target_include_directories(mtc_tutorial PRIVATE
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../mtc_tutorial/include>")
target_compile_features(mtc_tutorial PUBLIC cxx_std_17)
ament_target_dependencies(mtc_tutorial ${DEXIA_MTC_CORE_DEPS})
# Set to 1 and add find_package(ros_gz_interfaces) + ament_target_dependencies if ros-humble-ros-gz-interfaces is installed.
target_compile_definitions(mtc_tutorial PRIVATE DEXIA_WITH_ROS_GZ_INTERFACES=0)

add_executable(minimal_mtc_tutorial src/minimal.cpp)
target_compile_features(minimal_mtc_tutorial PUBLIC cxx_std_17)
ament_target_dependencies(minimal_mtc_tutorial ${DEXIA_MTC_CORE_DEPS})

install(TARGETS
  mtc_tutorial
  minimal_mtc_tutorial
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  "${CMAKE_CURRENT_SOURCE_DIR}/../mtc_tutorial/src/gemini_vision_node.py"
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
