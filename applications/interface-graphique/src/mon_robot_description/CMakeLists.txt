cmake_minimum_required(VERSION 3.10.2)
project(mon_robot_description)

find_package(ament_cmake REQUIRED)
find_package(Python3 COMPONENTS Interpreter REQUIRED)

# Symlink STL from workspace ``3D Model/`` into ``meshes/`` so ``package://`` resolves after install.
execute_process(
  COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/scripts/link_dexia_meshes.py"
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  RESULT_VARIABLE _dexia_mesh_link_rc
)
if(NOT _dexia_mesh_link_rc EQUAL 0)
  message(WARNING "link_dexia_meshes.py failed (rc=${_dexia_mesh_link_rc}); check 3D Model/ and meshes/")
endif()

install(DIRECTORY meshes urdf
  DESTINATION share/${PROJECT_NAME})

ament_package()
