# Install script for directory: /home/muye/catkin_ws/FUEL9/src

# Set the install prefix
if(NOT DEFINED CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX "/home/muye/catkin_ws/FUEL9/install")
endif()
string(REGEX REPLACE "/$" "" CMAKE_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")

# Set the install configuration name.
if(NOT DEFINED CMAKE_INSTALL_CONFIG_NAME)
  if(BUILD_TYPE)
    string(REGEX REPLACE "^[^A-Za-z0-9_]+" ""
           CMAKE_INSTALL_CONFIG_NAME "${BUILD_TYPE}")
  else()
    set(CMAKE_INSTALL_CONFIG_NAME "")
  endif()
  message(STATUS "Install configuration: \"${CMAKE_INSTALL_CONFIG_NAME}\"")
endif()

# Set the component getting installed.
if(NOT CMAKE_INSTALL_COMPONENT)
  if(COMPONENT)
    message(STATUS "Install component: \"${COMPONENT}\"")
    set(CMAKE_INSTALL_COMPONENT "${COMPONENT}")
  else()
    set(CMAKE_INSTALL_COMPONENT)
  endif()
endif()

# Install shared libraries without execute permission?
if(NOT DEFINED CMAKE_INSTALL_SO_NO_EXE)
  set(CMAKE_INSTALL_SO_NO_EXE "1")
endif()

# Is this installation the result of a crosscompile?
if(NOT DEFINED CMAKE_CROSSCOMPILING)
  set(CMAKE_CROSSCOMPILING "FALSE")
endif()

# Set path to fallback-tool for dependency-resolution.
if(NOT DEFINED CMAKE_OBJDUMP)
  set(CMAKE_OBJDUMP "/usr/bin/objdump")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  
      if (NOT EXISTS "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}")
        file(MAKE_DIRECTORY "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}")
      endif()
      if (NOT EXISTS "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/.catkin")
        file(WRITE "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/.catkin" "")
      endif()
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  list(APPEND CMAKE_ABSOLUTE_DESTINATION_FILES
   "/home/muye/catkin_ws/FUEL9/install/_setup_util.py")
  if(CMAKE_WARN_ON_ABSOLUTE_INSTALL_DESTINATION)
    message(WARNING "ABSOLUTE path INSTALL DESTINATION : ${CMAKE_ABSOLUTE_DESTINATION_FILES}")
  endif()
  if(CMAKE_ERROR_ON_ABSOLUTE_INSTALL_DESTINATION)
    message(FATAL_ERROR "ABSOLUTE path INSTALL DESTINATION forbidden (by caller): ${CMAKE_ABSOLUTE_DESTINATION_FILES}")
  endif()
  file(INSTALL DESTINATION "/home/muye/catkin_ws/FUEL9/install" TYPE PROGRAM FILES "/home/muye/catkin_ws/FUEL9/build/catkin_generated/installspace/_setup_util.py")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  list(APPEND CMAKE_ABSOLUTE_DESTINATION_FILES
   "/home/muye/catkin_ws/FUEL9/install/env.sh")
  if(CMAKE_WARN_ON_ABSOLUTE_INSTALL_DESTINATION)
    message(WARNING "ABSOLUTE path INSTALL DESTINATION : ${CMAKE_ABSOLUTE_DESTINATION_FILES}")
  endif()
  if(CMAKE_ERROR_ON_ABSOLUTE_INSTALL_DESTINATION)
    message(FATAL_ERROR "ABSOLUTE path INSTALL DESTINATION forbidden (by caller): ${CMAKE_ABSOLUTE_DESTINATION_FILES}")
  endif()
  file(INSTALL DESTINATION "/home/muye/catkin_ws/FUEL9/install" TYPE PROGRAM FILES "/home/muye/catkin_ws/FUEL9/build/catkin_generated/installspace/env.sh")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  list(APPEND CMAKE_ABSOLUTE_DESTINATION_FILES
   "/home/muye/catkin_ws/FUEL9/install/setup.bash;/home/muye/catkin_ws/FUEL9/install/local_setup.bash")
  if(CMAKE_WARN_ON_ABSOLUTE_INSTALL_DESTINATION)
    message(WARNING "ABSOLUTE path INSTALL DESTINATION : ${CMAKE_ABSOLUTE_DESTINATION_FILES}")
  endif()
  if(CMAKE_ERROR_ON_ABSOLUTE_INSTALL_DESTINATION)
    message(FATAL_ERROR "ABSOLUTE path INSTALL DESTINATION forbidden (by caller): ${CMAKE_ABSOLUTE_DESTINATION_FILES}")
  endif()
  file(INSTALL DESTINATION "/home/muye/catkin_ws/FUEL9/install" TYPE FILE FILES
    "/home/muye/catkin_ws/FUEL9/build/catkin_generated/installspace/setup.bash"
    "/home/muye/catkin_ws/FUEL9/build/catkin_generated/installspace/local_setup.bash"
    )
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  list(APPEND CMAKE_ABSOLUTE_DESTINATION_FILES
   "/home/muye/catkin_ws/FUEL9/install/setup.sh;/home/muye/catkin_ws/FUEL9/install/local_setup.sh")
  if(CMAKE_WARN_ON_ABSOLUTE_INSTALL_DESTINATION)
    message(WARNING "ABSOLUTE path INSTALL DESTINATION : ${CMAKE_ABSOLUTE_DESTINATION_FILES}")
  endif()
  if(CMAKE_ERROR_ON_ABSOLUTE_INSTALL_DESTINATION)
    message(FATAL_ERROR "ABSOLUTE path INSTALL DESTINATION forbidden (by caller): ${CMAKE_ABSOLUTE_DESTINATION_FILES}")
  endif()
  file(INSTALL DESTINATION "/home/muye/catkin_ws/FUEL9/install" TYPE FILE FILES
    "/home/muye/catkin_ws/FUEL9/build/catkin_generated/installspace/setup.sh"
    "/home/muye/catkin_ws/FUEL9/build/catkin_generated/installspace/local_setup.sh"
    )
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  list(APPEND CMAKE_ABSOLUTE_DESTINATION_FILES
   "/home/muye/catkin_ws/FUEL9/install/setup.zsh;/home/muye/catkin_ws/FUEL9/install/local_setup.zsh")
  if(CMAKE_WARN_ON_ABSOLUTE_INSTALL_DESTINATION)
    message(WARNING "ABSOLUTE path INSTALL DESTINATION : ${CMAKE_ABSOLUTE_DESTINATION_FILES}")
  endif()
  if(CMAKE_ERROR_ON_ABSOLUTE_INSTALL_DESTINATION)
    message(FATAL_ERROR "ABSOLUTE path INSTALL DESTINATION forbidden (by caller): ${CMAKE_ABSOLUTE_DESTINATION_FILES}")
  endif()
  file(INSTALL DESTINATION "/home/muye/catkin_ws/FUEL9/install" TYPE FILE FILES
    "/home/muye/catkin_ws/FUEL9/build/catkin_generated/installspace/setup.zsh"
    "/home/muye/catkin_ws/FUEL9/build/catkin_generated/installspace/local_setup.zsh"
    )
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  list(APPEND CMAKE_ABSOLUTE_DESTINATION_FILES
   "/home/muye/catkin_ws/FUEL9/install/setup.fish;/home/muye/catkin_ws/FUEL9/install/local_setup.fish")
  if(CMAKE_WARN_ON_ABSOLUTE_INSTALL_DESTINATION)
    message(WARNING "ABSOLUTE path INSTALL DESTINATION : ${CMAKE_ABSOLUTE_DESTINATION_FILES}")
  endif()
  if(CMAKE_ERROR_ON_ABSOLUTE_INSTALL_DESTINATION)
    message(FATAL_ERROR "ABSOLUTE path INSTALL DESTINATION forbidden (by caller): ${CMAKE_ABSOLUTE_DESTINATION_FILES}")
  endif()
  file(INSTALL DESTINATION "/home/muye/catkin_ws/FUEL9/install" TYPE FILE FILES
    "/home/muye/catkin_ws/FUEL9/build/catkin_generated/installspace/setup.fish"
    "/home/muye/catkin_ws/FUEL9/build/catkin_generated/installspace/local_setup.fish"
    )
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  list(APPEND CMAKE_ABSOLUTE_DESTINATION_FILES
   "/home/muye/catkin_ws/FUEL9/install/.rosinstall")
  if(CMAKE_WARN_ON_ABSOLUTE_INSTALL_DESTINATION)
    message(WARNING "ABSOLUTE path INSTALL DESTINATION : ${CMAKE_ABSOLUTE_DESTINATION_FILES}")
  endif()
  if(CMAKE_ERROR_ON_ABSOLUTE_INSTALL_DESTINATION)
    message(FATAL_ERROR "ABSOLUTE path INSTALL DESTINATION forbidden (by caller): ${CMAKE_ABSOLUTE_DESTINATION_FILES}")
  endif()
  file(INSTALL DESTINATION "/home/muye/catkin_ws/FUEL9/install" TYPE FILE FILES "/home/muye/catkin_ws/FUEL9/build/catkin_generated/installspace/.rosinstall")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for each subdirectory.
  include("/home/muye/catkin_ws/FUEL9/build/uav_simulator/Utils/quadrotor_msgs/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/uav_simulator/Utils/cmake_utils/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/fuel_planner/utils/lkh_tsp_solver/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/uav_simulator/map_generator/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/fuel_planner/plan_env/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/fuel_planner/bspline/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/fuel_planner/path_searching/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/fuel_planner/active_perception/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/fuel_planner/bspline_opt/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/fuel_planner/poly_traj/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/uav_simulator/poscmd_2_odom/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/uav_simulator/Utils/pose_utils/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/obj_det/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/region_semantic_locator/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/uav_simulator/so3_disturbance_generator/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/uav_simulator/Utils/odom_visualization/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/uav_simulator/local_sensing/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/uav_simulator/so3_control/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/uav_simulator/Utils/multi_map_server/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/tracking_controller/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/fuel_planner/traj_utils/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/fuel_planner/plan_manage/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/fuel_planner/exploration_manager/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/uav_simulator/Utils/uav_utils/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/uav_simulator/so3_quadrotor_simulator/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/my_uav_simulator/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/uav_simulator/Utils/rviz_plugins/cmake_install.cmake")
  include("/home/muye/catkin_ws/FUEL9/build/fuel_planner/waypoint_generator/cmake_install.cmake")

endif()

string(REPLACE ";" "\n" CMAKE_INSTALL_MANIFEST_CONTENT
       "${CMAKE_INSTALL_MANIFEST_FILES}")
if(CMAKE_INSTALL_LOCAL_ONLY)
  file(WRITE "/home/muye/catkin_ws/FUEL9/build/install_local_manifest.txt"
     "${CMAKE_INSTALL_MANIFEST_CONTENT}")
endif()
if(CMAKE_INSTALL_COMPONENT)
  if(CMAKE_INSTALL_COMPONENT MATCHES "^[a-zA-Z0-9_.+-]+$")
    set(CMAKE_INSTALL_MANIFEST "install_manifest_${CMAKE_INSTALL_COMPONENT}.txt")
  else()
    string(MD5 CMAKE_INST_COMP_HASH "${CMAKE_INSTALL_COMPONENT}")
    set(CMAKE_INSTALL_MANIFEST "install_manifest_${CMAKE_INST_COMP_HASH}.txt")
    unset(CMAKE_INST_COMP_HASH)
  endif()
else()
  set(CMAKE_INSTALL_MANIFEST "install_manifest.txt")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  file(WRITE "/home/muye/catkin_ws/FUEL9/build/${CMAKE_INSTALL_MANIFEST}"
     "${CMAKE_INSTALL_MANIFEST_CONTENT}")
endif()
