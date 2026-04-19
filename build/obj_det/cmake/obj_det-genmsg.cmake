# generated from genmsg/cmake/pkg-genmsg.cmake.em

message(STATUS "obj_det: 2 messages, 1 services")

set(MSG_I_FLAGS "-Iobj_det:/home/muye/catkin_ws/FUEL9/src/obj_det/msg;-Isensor_msgs:/opt/ros/noetic/share/sensor_msgs/cmake/../msg;-Istd_msgs:/opt/ros/noetic/share/std_msgs/cmake/../msg;-Igeometry_msgs:/opt/ros/noetic/share/geometry_msgs/cmake/../msg")

# Find all generators
find_package(gencpp REQUIRED)
find_package(geneus REQUIRED)
find_package(genlisp REQUIRED)
find_package(gennodejs REQUIRED)
find_package(genpy REQUIRED)

add_custom_target(obj_det_generate_messages ALL)

# verify that message/service dependencies have not changed since configure



get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/Target.msg" NAME_WE)
add_custom_target(_obj_det_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "obj_det" "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/Target.msg" ""
)

get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/TargetArray.msg" NAME_WE)
add_custom_target(_obj_det_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "obj_det" "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/TargetArray.msg" "obj_det/Target:std_msgs/Header"
)

get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/srv/RequestDecision.srv" NAME_WE)
add_custom_target(_obj_det_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "obj_det" "/home/muye/catkin_ws/FUEL9/src/obj_det/srv/RequestDecision.srv" "geometry_msgs/Point:geometry_msgs/Pose:geometry_msgs/Quaternion:std_msgs/Header:geometry_msgs/PoseStamped"
)

#
#  langs = gencpp;geneus;genlisp;gennodejs;genpy
#

### Section generating for lang: gencpp
### Generating Messages
_generate_msg_cpp(obj_det
  "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/Target.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/obj_det
)
_generate_msg_cpp(obj_det
  "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/TargetArray.msg"
  "${MSG_I_FLAGS}"
  "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/Target.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/obj_det
)

### Generating Services
_generate_srv_cpp(obj_det
  "/home/muye/catkin_ws/FUEL9/src/obj_det/srv/RequestDecision.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Point.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Pose.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Quaternion.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/PoseStamped.msg"
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/obj_det
)

### Generating Module File
_generate_module_cpp(obj_det
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/obj_det
  "${ALL_GEN_OUTPUT_FILES_cpp}"
)

add_custom_target(obj_det_generate_messages_cpp
  DEPENDS ${ALL_GEN_OUTPUT_FILES_cpp}
)
add_dependencies(obj_det_generate_messages obj_det_generate_messages_cpp)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/Target.msg" NAME_WE)
add_dependencies(obj_det_generate_messages_cpp _obj_det_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/TargetArray.msg" NAME_WE)
add_dependencies(obj_det_generate_messages_cpp _obj_det_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/srv/RequestDecision.srv" NAME_WE)
add_dependencies(obj_det_generate_messages_cpp _obj_det_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(obj_det_gencpp)
add_dependencies(obj_det_gencpp obj_det_generate_messages_cpp)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS obj_det_generate_messages_cpp)

### Section generating for lang: geneus
### Generating Messages
_generate_msg_eus(obj_det
  "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/Target.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/obj_det
)
_generate_msg_eus(obj_det
  "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/TargetArray.msg"
  "${MSG_I_FLAGS}"
  "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/Target.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/obj_det
)

### Generating Services
_generate_srv_eus(obj_det
  "/home/muye/catkin_ws/FUEL9/src/obj_det/srv/RequestDecision.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Point.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Pose.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Quaternion.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/PoseStamped.msg"
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/obj_det
)

### Generating Module File
_generate_module_eus(obj_det
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/obj_det
  "${ALL_GEN_OUTPUT_FILES_eus}"
)

add_custom_target(obj_det_generate_messages_eus
  DEPENDS ${ALL_GEN_OUTPUT_FILES_eus}
)
add_dependencies(obj_det_generate_messages obj_det_generate_messages_eus)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/Target.msg" NAME_WE)
add_dependencies(obj_det_generate_messages_eus _obj_det_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/TargetArray.msg" NAME_WE)
add_dependencies(obj_det_generate_messages_eus _obj_det_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/srv/RequestDecision.srv" NAME_WE)
add_dependencies(obj_det_generate_messages_eus _obj_det_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(obj_det_geneus)
add_dependencies(obj_det_geneus obj_det_generate_messages_eus)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS obj_det_generate_messages_eus)

### Section generating for lang: genlisp
### Generating Messages
_generate_msg_lisp(obj_det
  "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/Target.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/obj_det
)
_generate_msg_lisp(obj_det
  "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/TargetArray.msg"
  "${MSG_I_FLAGS}"
  "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/Target.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/obj_det
)

### Generating Services
_generate_srv_lisp(obj_det
  "/home/muye/catkin_ws/FUEL9/src/obj_det/srv/RequestDecision.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Point.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Pose.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Quaternion.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/PoseStamped.msg"
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/obj_det
)

### Generating Module File
_generate_module_lisp(obj_det
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/obj_det
  "${ALL_GEN_OUTPUT_FILES_lisp}"
)

add_custom_target(obj_det_generate_messages_lisp
  DEPENDS ${ALL_GEN_OUTPUT_FILES_lisp}
)
add_dependencies(obj_det_generate_messages obj_det_generate_messages_lisp)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/Target.msg" NAME_WE)
add_dependencies(obj_det_generate_messages_lisp _obj_det_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/TargetArray.msg" NAME_WE)
add_dependencies(obj_det_generate_messages_lisp _obj_det_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/srv/RequestDecision.srv" NAME_WE)
add_dependencies(obj_det_generate_messages_lisp _obj_det_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(obj_det_genlisp)
add_dependencies(obj_det_genlisp obj_det_generate_messages_lisp)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS obj_det_generate_messages_lisp)

### Section generating for lang: gennodejs
### Generating Messages
_generate_msg_nodejs(obj_det
  "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/Target.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/obj_det
)
_generate_msg_nodejs(obj_det
  "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/TargetArray.msg"
  "${MSG_I_FLAGS}"
  "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/Target.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/obj_det
)

### Generating Services
_generate_srv_nodejs(obj_det
  "/home/muye/catkin_ws/FUEL9/src/obj_det/srv/RequestDecision.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Point.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Pose.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Quaternion.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/PoseStamped.msg"
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/obj_det
)

### Generating Module File
_generate_module_nodejs(obj_det
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/obj_det
  "${ALL_GEN_OUTPUT_FILES_nodejs}"
)

add_custom_target(obj_det_generate_messages_nodejs
  DEPENDS ${ALL_GEN_OUTPUT_FILES_nodejs}
)
add_dependencies(obj_det_generate_messages obj_det_generate_messages_nodejs)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/Target.msg" NAME_WE)
add_dependencies(obj_det_generate_messages_nodejs _obj_det_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/TargetArray.msg" NAME_WE)
add_dependencies(obj_det_generate_messages_nodejs _obj_det_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/srv/RequestDecision.srv" NAME_WE)
add_dependencies(obj_det_generate_messages_nodejs _obj_det_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(obj_det_gennodejs)
add_dependencies(obj_det_gennodejs obj_det_generate_messages_nodejs)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS obj_det_generate_messages_nodejs)

### Section generating for lang: genpy
### Generating Messages
_generate_msg_py(obj_det
  "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/Target.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/obj_det
)
_generate_msg_py(obj_det
  "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/TargetArray.msg"
  "${MSG_I_FLAGS}"
  "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/Target.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/obj_det
)

### Generating Services
_generate_srv_py(obj_det
  "/home/muye/catkin_ws/FUEL9/src/obj_det/srv/RequestDecision.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Point.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Pose.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/Quaternion.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/opt/ros/noetic/share/geometry_msgs/cmake/../msg/PoseStamped.msg"
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/obj_det
)

### Generating Module File
_generate_module_py(obj_det
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/obj_det
  "${ALL_GEN_OUTPUT_FILES_py}"
)

add_custom_target(obj_det_generate_messages_py
  DEPENDS ${ALL_GEN_OUTPUT_FILES_py}
)
add_dependencies(obj_det_generate_messages obj_det_generate_messages_py)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/Target.msg" NAME_WE)
add_dependencies(obj_det_generate_messages_py _obj_det_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/msg/TargetArray.msg" NAME_WE)
add_dependencies(obj_det_generate_messages_py _obj_det_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/muye/catkin_ws/FUEL9/src/obj_det/srv/RequestDecision.srv" NAME_WE)
add_dependencies(obj_det_generate_messages_py _obj_det_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(obj_det_genpy)
add_dependencies(obj_det_genpy obj_det_generate_messages_py)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS obj_det_generate_messages_py)



if(gencpp_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/obj_det)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/obj_det
    DESTINATION ${gencpp_INSTALL_DIR}
  )
endif()
if(TARGET sensor_msgs_generate_messages_cpp)
  add_dependencies(obj_det_generate_messages_cpp sensor_msgs_generate_messages_cpp)
endif()
if(TARGET std_msgs_generate_messages_cpp)
  add_dependencies(obj_det_generate_messages_cpp std_msgs_generate_messages_cpp)
endif()
if(TARGET geometry_msgs_generate_messages_cpp)
  add_dependencies(obj_det_generate_messages_cpp geometry_msgs_generate_messages_cpp)
endif()

if(geneus_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/obj_det)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/obj_det
    DESTINATION ${geneus_INSTALL_DIR}
  )
endif()
if(TARGET sensor_msgs_generate_messages_eus)
  add_dependencies(obj_det_generate_messages_eus sensor_msgs_generate_messages_eus)
endif()
if(TARGET std_msgs_generate_messages_eus)
  add_dependencies(obj_det_generate_messages_eus std_msgs_generate_messages_eus)
endif()
if(TARGET geometry_msgs_generate_messages_eus)
  add_dependencies(obj_det_generate_messages_eus geometry_msgs_generate_messages_eus)
endif()

if(genlisp_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/obj_det)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/obj_det
    DESTINATION ${genlisp_INSTALL_DIR}
  )
endif()
if(TARGET sensor_msgs_generate_messages_lisp)
  add_dependencies(obj_det_generate_messages_lisp sensor_msgs_generate_messages_lisp)
endif()
if(TARGET std_msgs_generate_messages_lisp)
  add_dependencies(obj_det_generate_messages_lisp std_msgs_generate_messages_lisp)
endif()
if(TARGET geometry_msgs_generate_messages_lisp)
  add_dependencies(obj_det_generate_messages_lisp geometry_msgs_generate_messages_lisp)
endif()

if(gennodejs_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/obj_det)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/obj_det
    DESTINATION ${gennodejs_INSTALL_DIR}
  )
endif()
if(TARGET sensor_msgs_generate_messages_nodejs)
  add_dependencies(obj_det_generate_messages_nodejs sensor_msgs_generate_messages_nodejs)
endif()
if(TARGET std_msgs_generate_messages_nodejs)
  add_dependencies(obj_det_generate_messages_nodejs std_msgs_generate_messages_nodejs)
endif()
if(TARGET geometry_msgs_generate_messages_nodejs)
  add_dependencies(obj_det_generate_messages_nodejs geometry_msgs_generate_messages_nodejs)
endif()

if(genpy_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/obj_det)
  install(CODE "execute_process(COMMAND \"/home/muye/anaconda3/envs/seman/bin/python3\" -m compileall \"${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/obj_det\")")
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/obj_det
    DESTINATION ${genpy_INSTALL_DIR}
  )
endif()
if(TARGET sensor_msgs_generate_messages_py)
  add_dependencies(obj_det_generate_messages_py sensor_msgs_generate_messages_py)
endif()
if(TARGET std_msgs_generate_messages_py)
  add_dependencies(obj_det_generate_messages_py std_msgs_generate_messages_py)
endif()
if(TARGET geometry_msgs_generate_messages_py)
  add_dependencies(obj_det_generate_messages_py geometry_msgs_generate_messages_py)
endif()
