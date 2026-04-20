# *********************************************************************************************************************
# Copyright [2025] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
#
# The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
# and/or its licensors ("Renesas") and subject to statutory and contractual protections.
# *********************************************************************************************************************

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch.actions import (
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    DeclareLaunchArgument,
    OpaqueFunction,
)
from launch.launch_description_sources import FrontendLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_setup(context, *args, **kwargs):
    """
    Launch dexterous hand demo with soft object detection using composable nodes.

    Both AI nodes (hand landmark estimation + soft objects detection) run in a single
    ComposableNodeContainer with a shared DRP scheduler that serializes DRP-AI access
    with priority-based scheduling (hand tracking = High, object detection = Normal).
    """
    use_mock_hardware_value = LaunchConfiguration("use_mock_hardware").perform(context)
    hand_side_value = LaunchConfiguration("hand_side").perform(context)
    hand_speed_value = LaunchConfiguration("hand_speed").perform(context)
    serial_port_value = LaunchConfiguration("serial_port")
    landmark_model_type = LaunchConfiguration("landmark_model_type")
    hand_video_device = LaunchConfiguration("hand_video_device")
    soft_objects_model_type = LaunchConfiguration("soft_objects_model_type")
    soft_objects_video_device = LaunchConfiguration("soft_objects_video_device")

    foxglove_keypoint_pkg_dir = get_package_share_directory("foxglove_keypoint_publisher")
    rzv_demo_dexhand_w_sensors_dir = get_package_share_directory("rzv_demo_dexhand_w_sensors")
    hand_config_path = os.path.join(
        rzv_demo_dexhand_w_sensors_dir, "config/hand/inspire_rh56e2.yaml"
    )

    nodes = []

    # Set TVM threads
    nodes.append(SetEnvironmentVariable("TVM_NUM_THREADS", "2"))

    # 1. Robot bringup
    inspire_rh56e2_hand_bringup_pkg = get_package_share_directory("inspire_rh56e2_hand_bringup")
    robot_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                inspire_rh56e2_hand_bringup_pkg,
                "launch",
                "inspire_rh56e2_hand_joint_position_control.launch.py",
            )
        ),
        launch_arguments={
            "hand_side": hand_side_value,
            "use_mock_hardware": use_mock_hardware_value,
            "serial_port": serial_port_value,
            "hand_speed": hand_speed_value,
        }.items(),
    )
    nodes.append(robot_bringup_launch)

    # 2. Camera nodes — one per AI node so each gets its own frame stream

    # 2.1 Camera for hand landmark estimation
    hand_camera_node = Node(
        package="v4l2_camera",
        executable="v4l2_camera_node",
        name="hand_camera",
        parameters=[
            {
                "video_device": hand_video_device,
                "output_encoding": "yuv422_yuy2",
                "image_size": [640, 480],
            }
        ],
        remappings=[
            ("/image_raw", "/hand_camera/image_raw"),
        ],
    )
    nodes.append(hand_camera_node)

    # 2.2 Camera for soft objects detection
    soft_objects_camera_node = Node(
        package="v4l2_camera",
        executable="v4l2_camera_node",
        name="soft_objects_camera",
        parameters=[
            {
                "video_device": soft_objects_video_device,
                "output_encoding": "yuv422_yuy2",
                "image_size": [640, 480],
            }
        ],
        remappings=[
            ("/image_raw", "/soft_objects_camera/image_raw_full_rate"),
        ],
    )
    nodes.append(soft_objects_camera_node)

    # 2.3 Software throttle for soft objects camera (2 Hz to reduce DRP-AI contention)
    soft_objects_camera_throttle = Node(
        package="topic_tools",
        executable="throttle",
        name="soft_objects_camera_throttle",
        arguments=["messages", "/soft_objects_camera/image_raw_full_rate", "2.0", "/soft_objects_camera/image_raw"],
    )
    nodes.append(soft_objects_camera_throttle)

    # 3. Composable node container with both AI nodes
    #    Both nodes share the same process → shared DrpScheduler singleton
    ai_container = ComposableNodeContainer(
        name="ai_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        composable_node_descriptions=[
            # Hand landmark estimation (High priority for DRP-AI)
            ComposableNode(
                package="rzv_pose_estimation",
                plugin="rzv_pose_estimation::HandLandmarkEstimation",
                name="hand_landmark_estimation",
                parameters=[
                    {
                        "confidence_threshold": 0.7,
                        "landmark_model_type": landmark_model_type,
                        "smoothing_enabled": True,
                        "smoothing_factor": 0.6,
                        "bbox_expansion_scale": 1.5,
                        "bbox_size_threshold": 32,
                    }
                ],
                remappings=[
                    ("/image_raw", "/hand_camera/image_raw"),
                    ("/bounding_box", "/hand_landmark_estimation/bounding_box"),
                    ("/hand_landmarks", "/hand_landmark_estimation/hand_landmarks"),
                    ("/inference_timing", "/hand_landmark_estimation/inference_timing"),
                ],
            ),
            # Soft objects detection (Normal priority for DRP-AI)
            ComposableNode(
                package="rzv_soft_objects_detection",
                plugin="rzv_soft_objects_detection::Yolov8OBBObjectDetection",
                name="yolov8_soft_objects_detection",
                parameters=[
                    {
                        "model_type": soft_objects_model_type,
                        "processing_queue_size": 1,
                        "confidence_threshold": 0.7,
                        "iou_threshold": 0.45,
                    }
                ],
                remappings=[
                    ("/image_raw", "/soft_objects_camera/image_raw"),
                    ("/bounding_box", "/yolov8_soft_objects_detection/bounding_box"),
                    ("/inference_timing", "/yolov8_soft_objects_detection/inference_timing"),
                ],
            ),
        ],
        output="screen",
        arguments=["--ros-args", "--log-level", "INFO"],
    )
    nodes.append(ai_container)

    # 4. Foxglove visualization nodes

    # 4.1 Hand bounding box visualization
    bbox_config_path = os.path.join(
        foxglove_keypoint_pkg_dir, "config/poses/bounding_box.yaml"
    )
    foxglove_hand_bbox_publisher_node = Node(
        package="foxglove_keypoint_publisher",
        executable="foxglove_keypoint_publisher_node",
        name="foxglove_hand_bbox_publisher",
        parameters=[{"config_file": bbox_config_path}],
        remappings=[
            ("/keypoint_poses", "/hand_landmark_estimation/bounding_box"),
            ("/keypoint_visualization", "/hand_bbox_visualization"),
        ],
        output="screen",
    )
    nodes.append(foxglove_hand_bbox_publisher_node)

    # 4.2 Hand landmarks visualization
    landmark_config_path = os.path.join(
        foxglove_keypoint_pkg_dir, "config/poses/hand_landmarks.yaml"
    )
    foxglove_hand_landmark_publisher_node = Node(
        package="foxglove_keypoint_publisher",
        executable="foxglove_keypoint_publisher_node",
        name="foxglove_hand_landmark_publisher",
        parameters=[{"config_file": landmark_config_path}],
        remappings=[
            ("/keypoint_poses", "/hand_landmark_estimation/hand_landmarks"),
            ("/keypoint_visualization", "/landmarks_visualization"),
        ],
        output="screen",
    )
    nodes.append(foxglove_hand_landmark_publisher_node)

    # 4.3 Soft objects bounding box visualization
    foxglove_soft_obj_bbox_publisher_node = Node(
        package="foxglove_keypoint_publisher",
        executable="foxglove_keypoint_publisher_node",
        name="foxglove_soft_obj_bbox_publisher",
        parameters=[{"config_file": bbox_config_path}],
        remappings=[
            ("/keypoint_poses", "/yolov8_soft_objects_detection/bounding_box"),
            ("/keypoint_visualization", "/soft_obj_bbox_visualization"),
        ],
        output="screen",
    )
    nodes.append(foxglove_soft_obj_bbox_publisher_node)

    # 4.4 Inference timing overlay for soft objects detection
    soft_obj_inference_timing_overlay_node = Node(
        package="foxglove_keypoint_publisher",
        executable="inference_timing_overlay_node",
        name="soft_obj_inference_timing_overlay_node",
        remappings=[
            ("/inference_timing", "/yolov8_soft_objects_detection/inference_timing"),
            ("/inference_timing_visualization", "/soft_obj_inference_timing_visualization"),
        ],
        output="screen",
    )
    nodes.append(soft_obj_inference_timing_overlay_node)

    # 4.5 Inference timing overlay for hand landmark estimation
    hand_inference_timing_overlay_node = Node(
        package="foxglove_keypoint_publisher",
        executable="inference_timing_overlay_node",
        name="hand_inference_timing_overlay_node",
        remappings=[
            ("/inference_timing", "/hand_landmark_estimation/inference_timing"),
            ("/inference_timing_visualization", "/hand_inference_timing_visualization"),
        ],
        output="screen",
    )
    nodes.append(hand_inference_timing_overlay_node)

    # 5. Foxglove bridge for visualization in Foxglove Studio
    foxglove_bridge_launch = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("foxglove_bridge"),
                "launch",
                "foxglove_bridge_launch.xml",
            )
        )
    )
    nodes.append(foxglove_bridge_launch)

    # 6. Hand landmark interpreter
    # SUBSCRIBES: /hand_landmark_estimation/hand_landmarks
    # PUBLISHES:  /inspire_rh56e2_hand_joint_position_controller/commands
    hand_landmark_interpreter_node = Node(
        package="arm_hand_control",
        executable="hand_landmark_interpreter",
        name="hand_landmark_interpreter",
        output="screen",
        parameters=[
            {"config_file": hand_config_path},
            {"curl_smooth_factor": 0.8},
        ],
        remappings=[
            ("/hand_landmarks", "/hand_landmark_estimation/hand_landmarks"),
            (
                "/position_controller_command",
                "/inspire_rh56e2_hand_joint_position_controller/commands",
            ),
        ],
    )
    nodes.append(hand_landmark_interpreter_node)

    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_mock_hardware",
                default_value="true",
                description="Use mock hardware for testing",
            ),
            DeclareLaunchArgument(
                "hand_side",
                default_value="left",
                description="Hand side (left or right)",
            ),
            DeclareLaunchArgument(
                "hand_speed",
                default_value="1000",
                description="Hand speed parameter",
            ),
            DeclareLaunchArgument(
                "serial_port",
                default_value="/dev/ttyUSB0",
                description="Serial port for hand hardware",
            ),
            DeclareLaunchArgument(
                "landmark_model_type",
                default_value="mediapipe_hand_landmark",
                description="Hand landmark model type",
            ),
            DeclareLaunchArgument(
                "hand_video_device",
                default_value="/dev/video0",
                description="Video device for hand landmark camera",
            ),
            DeclareLaunchArgument(
                "soft_objects_video_device",
                default_value="/dev/video2",
                description="Video device for soft objects detection camera",
            ),
            DeclareLaunchArgument(
                "soft_objects_model_type",
                default_value="yolov8m_obb_soft_objects",
                description="Soft objects detection model type",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
