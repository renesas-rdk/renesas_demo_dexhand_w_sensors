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
find_package(v4l2_camera 0.8.1 EXACT REQUIRED)
# renesas_model_utils_ros2 transitively pulls in <opencv2/opencv.hpp> from its
# public header, so consumers must locate OpenCV themselves.
find_package(OpenCV REQUIRED COMPONENTS core)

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
target_include_directories(object_force_threshold_setter PRIVATE ${OpenCV_INCLUDE_DIRS})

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
target_include_directories(object_gripper_mapping_setter PRIVATE ${OpenCV_INCLUDE_DIRS})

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
