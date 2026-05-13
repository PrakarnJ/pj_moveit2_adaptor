# Copyright 2026 Prakarn Jaroonsorn <prakarn.jrs@gmail.com>
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.5)
project(pj_moveit2_adaptor)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

#########################################################################
################# BUILD SPHINX .HTML DOCUMENTATION   ####################
set(CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/docs" ${CMAKE_MODULE_PATH})
add_subdirectory("docs")

################ BUILD DEPENDENCIES  #################
find_package(ament_cmake REQUIRED)          # c++    (optional)
find_package(rclcpp REQUIRED)               # c++    (optional)
find_package(ament_cmake_python REQUIRED)   # python (optional)
find_package(rclpy REQUIRED)                # python (optional)
######################################################
################ FIND DEPENDENCIES  ##################
find_package(std_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_ros_move_group REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_perception REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_common REQUIRED)
find_package(control_toolbox REQUIRED)
moveit_package()
find_package(rosidl_default_runtime REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)
find_package(pj_moveit2_msgs REQUIRED)
find_package(pugixml REQUIRED)
######################################################
set(DEPENDDENCIES
  rclcpp
  std_msgs
  rclcpp_action
  control_msgs
  pj_moveit2_msgs
)

set(THIS_PACKAGE_INCLUDE_DEPENDS
  rclcpp
  rclcpp_components
  std_msgs
  std_srvs
  sensor_msgs
  control_msgs
  control_toolbox
  moveit_msgs
  geometry_msgs
  tf2_eigen
  trajectory_msgs
  moveit_ros_planning
  moveit_core
  pj_moveit2_msgs
)
#######################################################
include_directories(include)

######################################################
################### INSTALL C++  #####################
add_executable(parse_srdf test/parse_srdf.cpp)
target_link_libraries(parse_srdf pugixml)
ament_target_dependencies(parse_srdf ament_index_cpp)

add_library(${PROJECT_NAME} SHARED src/${PROJECT_NAME}.cpp)
target_link_libraries(${PROJECT_NAME} pugixml)
ament_target_dependencies(${PROJECT_NAME} moveit_ros_planning_interface Boost ${DEPENDDENCIES})

add_executable(${PROJECT_NAME}_node src/${PROJECT_NAME}_node.cpp)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME})
ament_target_dependencies(${PROJECT_NAME}_node moveit_ros_planning_interface Boost ${DEPENDDENCIES})

set(SERVO_CONTROLLER_INPUT servo_controller_input)
add_library(${SERVO_CONTROLLER_INPUT} SHARED src/pj_joy_adaptor.cpp)
ament_target_dependencies(${SERVO_CONTROLLER_INPUT} ${THIS_PACKAGE_INCLUDE_DEPENDS})
rclcpp_components_register_nodes(${SERVO_CONTROLLER_INPUT} "moveit_servo::PjJoyAdaptor")

install(TARGETS 
    ${PROJECT_NAME}_node
    parse_srdf
  DESTINATION lib/${PROJECT_NAME})

####################### END ##########################
################## INSTALL Python  ###################
# ament_python_install_package(python_driver_module)
# Install Python executables
install(PROGRAMS
  scripts/devel/spherical_testing.py
  scripts/teleops/teleops_operation.py
  scripts/teleops/teleops_operation_v2.py
  scripts/teleops/teleops_operation_v3.py
  scripts/switch_controllers.py
  scripts/pointcloud_onoff.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install Libraries
install(
  TARGETS
    ${PROJECT_NAME}
    ${SERVO_CONTROLLER_INPUT}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  DESTINATION lib/${PROJECT_NAME})
####################### END ##########################
################ INSTALL LAUNCH, ETC #################
install(DIRECTORY
    launch
  DESTINATION share/${PROJECT_NAME})
####################### END ##########################

ament_package() # always required
