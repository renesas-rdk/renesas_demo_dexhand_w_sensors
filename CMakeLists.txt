cmake_minimum_required(VERSION 3.8)
project(renesas_demo_dexhand_w_sensors)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(renesas_model_utils_ros2 REQUIRED)

# Product selection
if(NOT DEFINED PRODUCT AND DEFINED ENV{PRODUCT})
  set(PRODUCT "$ENV{PRODUCT}")
endif()

string(TOUPPER "${PRODUCT}" _product)
if(_product STREQUAL "V4H")
  set(DEXHAND_PLATFORM "rcar")
elseif(_product STREQUAL "V2H")
  set(DEXHAND_PLATFORM "rzv")
elseif(_product STREQUAL "")
  message(FATAL_ERROR
    "PRODUCT is not set. Set it to V2H or V4H (environment variable, or "
    "-DPRODUCT=... on the CMake command line).")
else()
  message(FATAL_ERROR "Unknown PRODUCT '${PRODUCT}'. Expected V2H or V4H.")
endif()
message(STATUS "${PROJECT_NAME}: PRODUCT=${_product} -> platform '${DEXHAND_PLATFORM}'")

# v4l2_camera is a runtime-only dependency (launch files spawn it), so a
# missing/newer version must not fail the build of the C++ nodes.
find_package(v4l2_camera QUIET)

# The model-utils public header transitively pulls in OpenCV from its own
# public header, so consumers must locate OpenCV themselves.
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

# Object-aware force threshold setter node
add_executable(object_force_threshold_setter
  src/object_force_threshold_setter_node.cpp
)
ament_target_dependencies(object_force_threshold_setter
  rclcpp
  geometry_msgs
  std_msgs
  renesas_model_utils_ros2
)
target_link_libraries(object_force_threshold_setter ${OpenCV_LIBRARIES})
target_include_directories(object_force_threshold_setter PRIVATE include ${OpenCV_INCLUDE_DIRS})

install(TARGETS object_force_threshold_setter
  DESTINATION lib/${PROJECT_NAME}
)

# Object-aware gripper-mapping setter node
add_executable(object_gripper_mapping_setter
  src/object_gripper_mapping_setter_node.cpp
)
ament_target_dependencies(object_gripper_mapping_setter
  rclcpp
  geometry_msgs
  std_msgs
  renesas_model_utils_ros2
)
target_link_libraries(object_gripper_mapping_setter ${OpenCV_LIBRARIES})
target_include_directories(object_gripper_mapping_setter PRIVATE include ${OpenCV_INCLUDE_DIRS})

install(TARGETS object_gripper_mapping_setter
  DESTINATION lib/${PROJECT_NAME}
)

# Lightweight image throttle with explicit image QoS.
add_executable(image_throttle_node
  src/image_throttle_node.cpp
)
ament_target_dependencies(image_throttle_node
  rclcpp
  sensor_msgs
)

install(TARGETS image_throttle_node
  DESTINATION lib/${PROJECT_NAME}
)

# R-Car V4H only: the three-model inference node.
if(DEXHAND_PLATFORM STREQUAL "rcar")
  find_package(diagnostic_msgs REQUIRED)
  find_package(rcar_model REQUIRED)
  find_package(rcar_yolox REQUIRED)
  find_package(rcar_mediapipe_hand REQUIRED)

  add_executable(dexhand_tri_cascade
    src/dexhand_tri_cascade_node.cpp
  )
  ament_target_dependencies(dexhand_tri_cascade
    rclcpp
    sensor_msgs
    std_msgs
    geometry_msgs
    diagnostic_msgs
    rcar_model
    rcar_yolox
    rcar_mediapipe_hand
    renesas_model_utils_ros2
  )
  target_link_libraries(dexhand_tri_cascade ${OpenCV_LIBRARIES})
  target_include_directories(dexhand_tri_cascade PRIVATE include ${OpenCV_INCLUDE_DIRS})

  install(TARGETS dexhand_tri_cascade
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

# Install config files
install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
