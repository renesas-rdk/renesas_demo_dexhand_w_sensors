# *********************************************************************************************************************
# Copyright [2025] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
#
# The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
# and/or its licensors ("Renesas") and subject to statutory and contractual protections.
# *********************************************************************************************************************

"""
Dual-camera, dual-model AI perception demo for the Inspire RH56E2 dexterous hand setup.

Pipeline:
    USB camera (hand)        -> hand_landmark_estimation   (rzv_pose_estimation, DRP-AI, High priority)
    USB camera (objects, 2 Hz throttle)
                             -> soft_objects_detection     (rzv_soft_objects_detection, DRP-AI, Normal priority)
    Both nodes share a single ComposableNodeContainer so they share the in-process DrpScheduler singleton, which
    serializes DRP-AI access with priority-based scheduling.

Outputs are visualized via foxglove_keypoint_publisher overlays (bounding boxes, hand landmarks, inference-timing
overlays) and exposed through foxglove_bridge.

This launch file does not bring up the hand or the tactile glove — it is a perception-only stack. Compose it with
inspire_rh56e2_hand_ssc_glove.launch.py if you need control as well.
"""

import ast
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch.actions import (
    SetEnvironmentVariable,
    DeclareLaunchArgument,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue


def _parse_string_list(value):
    if not value:
        return []
    try:
        parsed = ast.literal_eval(value)
    except (SyntaxError, ValueError):
        return [value]
    if isinstance(parsed, str):
        return [parsed]
    if isinstance(parsed, (list, tuple)) and all(isinstance(item, str) for item in parsed):
        return list(parsed)
    raise ValueError("Expected a string or list of strings.")


def launch_setup(context, *args, **kwargs):
    """
    Launch dual-camera AI perception demo using composable nodes.

    Both AI nodes (hand landmark estimation + soft objects detection) run in a single
    ComposableNodeContainer with a shared DRP scheduler that serializes DRP-AI access
    with priority-based scheduling (hand tracking = High, object detection = Normal).
    """
    landmark_model_type = LaunchConfiguration("landmark_model_type")
    hand_video_device = LaunchConfiguration("hand_video_device")
    soft_objects_model_type = LaunchConfiguration("soft_objects_model_type")
    soft_objects_video_device = LaunchConfiguration("soft_objects_video_device")
    camera_image_qos_reliability = LaunchConfiguration("camera_image_qos_reliability").perform(context)
    soft_objects_camera_ai_fps = LaunchConfiguration("soft_objects_camera_ai_fps")
    hand_camera_debug_fps = LaunchConfiguration("hand_camera_debug_fps")
    soft_objects_camera_debug_fps = LaunchConfiguration("soft_objects_camera_debug_fps")
    run_foxglove_bridge_on_target = LaunchConfiguration("run_foxglove_bridge_on_target")
    foxglove_bridge_port = LaunchConfiguration("foxglove_bridge_port")
    foxglove_best_effort_qos_topic_whitelist = _parse_string_list(
        LaunchConfiguration("foxglove_best_effort_qos_topic_whitelist").perform(context)
    )

    foxglove_keypoint_pkg_dir = get_package_share_directory("foxglove_keypoint_publisher")

    nodes = []

    # Set TVM threads
    nodes.append(SetEnvironmentVariable("TVM_NUM_THREADS", "2"))

    def make_image_throttle_node(name, input_topic, fps, output_topic):
        return Node(
            package="rzv_demo_dexhand_w_sensors",
            executable="image_throttle_node",
            name=name,
            parameters=[
                {
                    "input_topic": input_topic,
                    "output_topic": output_topic,
                    "fps": ParameterValue(fps, value_type=float),
                    "qos_depth": 1,
                    "input_qos_reliability": camera_image_qos_reliability,
                    "output_qos_reliability": camera_image_qos_reliability,
                }
            ],
        )


    # 1. Camera nodes — one per AI node so each gets its own frame stream

    # 1.1 Camera for hand landmark estimation
    hand_camera_node = Node(
        package="v4l2_camera",
        executable="v4l2_camera_node",
        name="hand_camera",
        parameters=[
            {
                "video_device": hand_video_device,
                "output_encoding": "yuv422_yuy2",
                "image_size": [640, 480],
                "qos_overrides./hand_camera/image_raw.publisher.reliability": camera_image_qos_reliability,
                "qos_overrides./hand_camera/image_raw.publisher.history": "keep_last",
                "qos_overrides./hand_camera/image_raw.publisher.depth": 1,
            }
        ],
        remappings=[
            ("/image_raw", "/hand_camera/image_raw"),
        ],
    )
    nodes.append(hand_camera_node)

    # 1.2 Camera for soft objects detection
    soft_objects_camera_node = Node(
        package="v4l2_camera",
        executable="v4l2_camera_node",
        name="soft_objects_camera",
        parameters=[
            {
                "video_device": soft_objects_video_device,
                "output_encoding": "yuv422_yuy2",
                "image_size": [640, 480],
                "qos_overrides./soft_objects_camera/image_raw_full_rate.publisher.reliability": camera_image_qos_reliability,
                "qos_overrides./soft_objects_camera/image_raw_full_rate.publisher.history": "keep_last",
                "qos_overrides./soft_objects_camera/image_raw_full_rate.publisher.depth": 1,
            }
        ],
        remappings=[
            ("/image_raw", "/soft_objects_camera/image_raw_full_rate"),
        ],
    )
    nodes.append(soft_objects_camera_node)

    # 1.3 Software throttle for soft objects camera (2 Hz to reduce DRP-AI contention)
    soft_objects_camera_throttle = make_image_throttle_node(
        name="soft_objects_camera_throttle",
        input_topic="/soft_objects_camera/image_raw_full_rate",
        fps=soft_objects_camera_ai_fps,
        output_topic="/soft_objects_camera/image_raw",
    )
    nodes.append(soft_objects_camera_throttle)

    # 1.4 Foxglove debug image streams. AI keeps using the full configured camera
    # feeds above; only the debug-view topics are throttled.
    hand_camera_debug_throttle = make_image_throttle_node(
        name="hand_camera_debug_throttle",
        input_topic="/hand_camera/image_raw",
        fps=hand_camera_debug_fps,
        output_topic="/hand_camera/image_raw_debug",
    )
    nodes.append(hand_camera_debug_throttle)

    soft_objects_camera_debug_throttle = make_image_throttle_node(
        name="soft_objects_camera_debug_throttle",
        input_topic="/soft_objects_camera/image_raw_full_rate",
        fps=soft_objects_camera_debug_fps,
        output_topic="/soft_objects_camera/image_raw_debug",
    )
    nodes.append(soft_objects_camera_debug_throttle)

    # 2. Composable node container with both AI nodes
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
                        "image_qos_reliability": "best_effort",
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
                plugin="rzv_soft_objects_detection::YoloXObjectDetection",
                name="soft_objects_detection",
                parameters=[
                    {
                        "model_type": soft_objects_model_type,
                        "processing_queue_size": 1,
                        "confidence_threshold": 0.7,
                        "iou_threshold": 0.45,
                        "image_qos_reliability": "best_effort",
                    }
                ],
                remappings=[
                    ("/image_raw", "/soft_objects_camera/image_raw"),
                    ("/bounding_box", "/soft_objects_detection/bounding_box"),
                    ("/inference_timing", "/soft_objects_detection/inference_timing"),
                ],
            ),
        ],
        output="screen",
        arguments=["--ros-args", "--log-level", "INFO"],
    )
    nodes.append(ai_container)

    # 3. Foxglove visualization nodes

    # 3.1 Hand bounding box visualization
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

    # 3.2 Hand landmarks visualization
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

    # 3.3 Soft objects bounding box visualization
    foxglove_soft_obj_bbox_publisher_node = Node(
        package="foxglove_keypoint_publisher",
        executable="foxglove_keypoint_publisher_node",
        name="foxglove_soft_obj_bbox_publisher",
        parameters=[{"config_file": bbox_config_path}],
        remappings=[
            ("/keypoint_poses", "/soft_objects_detection/bounding_box"),
            ("/keypoint_visualization", "/soft_obj_bbox_visualization"),
        ],
        output="screen",
    )
    nodes.append(foxglove_soft_obj_bbox_publisher_node)

    # 3.4 Inference timing overlay for soft objects detection
    soft_obj_inference_timing_overlay_node = Node(
        package="foxglove_keypoint_publisher",
        executable="inference_timing_overlay_node",
        name="soft_obj_inference_timing_overlay_node",
        remappings=[
            ("/inference_timing", "/soft_objects_detection/inference_timing"),
            ("/inference_timing_visualization", "/soft_obj_inference_timing_visualization"),
        ],
        output="screen",
    )
    nodes.append(soft_obj_inference_timing_overlay_node)

    # 3.5 Inference timing overlay for hand landmark estimation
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

    # 4. Foxglove bridge for visualization in Foxglove Studio
    foxglove_bridge_node = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge",
        output="screen",
        condition=IfCondition(run_foxglove_bridge_on_target),
        parameters=[
            {
                "port": ParameterValue(foxglove_bridge_port, value_type=int),
                "capabilities": ["connectionGraph", "assets"],
                "best_effort_qos_topic_whitelist": foxglove_best_effort_qos_topic_whitelist,
                "min_qos_depth": 1,
                "max_qos_depth": 1,
            }
        ],
    )
    nodes.append(foxglove_bridge_node)

    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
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
                default_value="yolox_soft_objects",
                description="Soft objects detection model type",
            ),
            DeclareLaunchArgument(
                "camera_image_qos_reliability",
                default_value="best_effort",
                description="QoS reliability for v4l2_camera image publishers: best_effort or reliable.",
            ),
            DeclareLaunchArgument(
                "soft_objects_camera_ai_fps",
                default_value="2.0",
                description="Throttle rate for /soft_objects_camera/image_raw used by soft object detection.",
            ),
            DeclareLaunchArgument(
                "hand_camera_debug_fps",
                default_value="10.0",
                description="Foxglove debug throttle rate for /hand_camera/image_raw_debug.",
            ),
            DeclareLaunchArgument(
                "soft_objects_camera_debug_fps",
                default_value="10.0",
                description="Foxglove debug throttle rate for /soft_objects_camera/image_raw_debug.",
            ),
            DeclareLaunchArgument(
                "run_foxglove_bridge_on_target",
                default_value="true",
                description="Start foxglove_bridge on this target. Set false when running the bridge externally.",
            ),
            DeclareLaunchArgument(
                "foxglove_bridge_port",
                default_value="8765",
                description="WebSocket port used when run_foxglove_bridge_on_target is true.",
            ),
            DeclareLaunchArgument(
                "foxglove_best_effort_qos_topic_whitelist",
                default_value='[".*image_raw.*"]',
                description="Python/JSON list of regexes for Foxglove BEST_EFFORT topic subscriptions.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
