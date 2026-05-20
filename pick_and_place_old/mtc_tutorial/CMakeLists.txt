cmake_minimum_required(VERSION 3.8)
project(mtc_tutorial)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O0)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(moveit_core REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(control_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(mtc_node src/mtc_node.cpp src/mtc_ik_reinit.cpp)
add_executable(pick_place_node src/pick_place_node.cpp src/mtc_ik_reinit.cpp)
add_executable(pick_place_demo src/pick_place_demo.cpp src/mtc_ik_reinit.cpp)
target_include_directories(mtc_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(pick_place_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(pick_place_demo PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(mtc_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  mtc_node
  "moveit_core"
  "moveit_task_constructor_core"
  "rclcpp"
  "rclcpp_action"
  "std_msgs"
  "geometry_msgs"
  "shape_msgs"
  "moveit_msgs"
  "moveit_ros_planning_interface"
  "control_msgs"
)

ament_target_dependencies(
  pick_place_node
  "moveit_task_constructor_core"
  "moveit_core"
  "rclcpp"
  "std_msgs"
  "std_srvs"
  "geometry_msgs"
  "moveit_msgs"
  "moveit_ros_planning_interface"
  "tf2_eigen"
  "tf2_geometry_msgs"
  "geometric_shapes"
)
ament_target_dependencies(
  pick_place_demo
  "moveit_task_constructor_core"
  "moveit_core"
  "rclcpp"
  "geometry_msgs"
  "moveit_msgs"
  "moveit_ros_planning_interface"
  "shape_msgs"
)
target_compile_features(pick_place_demo PUBLIC cxx_std_17)

install(TARGETS mtc_node pick_place_node pick_place_demo
  DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS src/gemini_vision_node.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  )

install(DIRECTORY include/
  DESTINATION include
  )

install(DIRECTORY rviz
  DESTINATION share/${PROJECT_NAME}
  )

install(DIRECTORY meshes
  DESTINATION share/${PROJECT_NAME}
  )

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
