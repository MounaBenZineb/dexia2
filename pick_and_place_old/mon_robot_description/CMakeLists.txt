cmake_minimum_required(VERSION 3.10.2)
project(mon_robot_description)

find_package(ament_cmake REQUIRED)
find_package(Python3 COMPONENTS Interpreter REQUIRED)

# Symlink STL from ``hardware/meshes-3d/`` (ou ``3D Model/``) into ``meshes/``.
execute_process(
  COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/scripts/link_dexia_meshes.py"
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  RESULT_VARIABLE _dexia_mesh_link_rc
)
if(NOT _dexia_mesh_link_rc EQUAL 0)
  message(WARNING "link_dexia_meshes.py failed (rc=${_dexia_mesh_link_rc}); check hardware/meshes-3d/ and meshes/")
endif()

install(DIRECTORY meshes urdf launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
