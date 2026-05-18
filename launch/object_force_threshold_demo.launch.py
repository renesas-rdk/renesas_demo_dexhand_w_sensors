# *********************************************************************************************************************
# Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
#
# The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
# and/or its licensors ("Renesas") and subject to statutory and contractual protections.
# *********************************************************************************************************************

"""
Object-aware force-threshold demo for the Inspire RH56E2 dexterous hand.

Pipeline:
    USB camera
      -> rzv_soft_objects_detection (YOLOX, DRP-AI)
      -> object_force_threshold_setter (this package)
      -> /inspire_rh56e2_hand_force_threshold_controller/commands
      -> inspire_rh56e2_hand ros2_control hardware interface

This launch file only includes the nodes strictly required for the force-threshold-by-detection demo. Hand bringup
(controller_manager, robot_state_publisher, force_threshold_controller, foxglove_bridge, ...) is delegated to
inspire_rh56e2_hand_ssc_glove.launch.py.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


SOFT_OBJECTS_BBOX_TOPIC = "/soft_objects_detection/bounding_box"


def launch_setup(context, *args, **kwargs):
    soft_objects_model_type = LaunchConfiguration("soft_objects_model_type")
    soft_objects_video_device = LaunchConfiguration("soft_objects_video_device")
    soft_objects_camera_debug_fps = LaunchConfiguration("soft_objects_camera_debug_fps")
    force_threshold_config = LaunchConfiguration("force_threshold_config").perform(context)

    nodes = []

    # 0. Hand + glove bringup (controller_manager, controllers, foxglove bridge).
    bringup_share = get_package_share_directory("inspire_rh56e2_hand_ssc_glove_bringup")
    hand_glove_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, "launch", "inspire_rh56e2_hand_ssc_glove.launch.py")
        ),
        launch_arguments={
            "use_mock_hardware": LaunchConfiguration("use_mock_hardware"),
            "hand_use_mock_hardware": LaunchConfiguration("hand_use_mock_hardware"),
            "glove_use_mock_hardware": LaunchConfiguration("glove_use_mock_hardware"),
            "hand_side": LaunchConfiguration("hand_side"),
            "hand_serial_port": LaunchConfiguration("hand_serial_port"),
            "glove_transport": LaunchConfiguration("glove_transport"),
            "glove_serial_port": LaunchConfiguration("glove_serial_port"),
            "glove_spi_device": LaunchConfiguration("glove_spi_device"),
            "glove_spi_speed_hz": LaunchConfiguration("glove_spi_speed_hz"),
            "glove_spi_mode": LaunchConfiguration("glove_spi_mode"),
            "glove_calibration_file": LaunchConfiguration("glove_calibration_file"),
            "run_foxglove_bridge_on_target": LaunchConfiguration("run_foxglove_bridge_on_target"),
            "foxglove_bridge_port": LaunchConfiguration("foxglove_bridge_port"),
            "foxglove_best_effort_qos_topic_whitelist": LaunchConfiguration(
                "foxglove_best_effort_qos_topic_whitelist"
            ),
        }.items(),
    )
    nodes.append(hand_glove_bringup)

    # 1. TVM threads for DRP-AI inference.
    nodes.append(SetEnvironmentVariable("TVM_NUM_THREADS", "2"))

    # 2. USB camera feeding the YOLOX soft-objects detector.
    soft_objects_camera_node = Node(
        package="v4l2_camera",
        executable="v4l2_camera_node",
        name="soft_objects_camera",
        parameters=[
            {
                "video_device": soft_objects_video_device,
                "output_encoding": "yuv422_yuy2",
                "image_size": [640, 480],
                "qos_overrides./soft_objects_camera/image_raw.publisher.reliability": "best_effort",
                "qos_overrides./soft_objects_camera/image_raw.publisher.history": "keep_last",
                "qos_overrides./soft_objects_camera/image_raw.publisher.depth": 1,
            }
        ],
        remappings=[
            ("/image_raw", "/soft_objects_camera/image_raw"),
        ],
    )
    nodes.append(soft_objects_camera_node)

    soft_objects_camera_debug_throttle = Node(
        package="rzv_demo_dexhand_w_sensors",
        executable="image_throttle_node",
        name="soft_objects_camera_debug_throttle",
        parameters=[
            {
                "input_topic": "/soft_objects_camera/image_raw",
                "output_topic": "/soft_objects_camera/image_raw_debug",
                "fps": ParameterValue(soft_objects_camera_debug_fps, value_type=float),
                "qos_depth": 1,
                "input_qos_reliability": "best_effort",
                "output_qos_reliability": "best_effort",
            }
        ],
    )
    nodes.append(soft_objects_camera_debug_throttle)

    # 3. YOLOX soft-objects detection in a composable container.
    ai_container = ComposableNodeContainer(
        name="ai_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        composable_node_descriptions=[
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
                    ("/bounding_box", SOFT_OBJECTS_BBOX_TOPIC),
                    ("/inference_timing", "/soft_objects_detection/inference_timing"),
                ],
            ),
        ],
        output="screen",
        arguments=["--ros-args", "--log-level", "INFO"],
    )
    nodes.append(ai_container)

    # 4. Object-aware force threshold setter.
    object_force_threshold_setter_node = Node(
        package="rzv_demo_dexhand_w_sensors",
        executable="object_force_threshold_setter",
        name="object_force_threshold_setter",
        output="screen",
        parameters=[force_threshold_config],
        remappings=[
            ("detections", SOFT_OBJECTS_BBOX_TOPIC),
            (
                "force_threshold_commands",
                "/inspire_rh56e2_hand_force_threshold_controller/commands",
            ),
        ],
    )
    nodes.append(object_force_threshold_setter_node)

    # 5. Foxglove visualization for the soft-objects detector.
    foxglove_keypoint_pkg_dir = get_package_share_directory("foxglove_keypoint_publisher")
    bbox_config_path = os.path.join(
        foxglove_keypoint_pkg_dir, "config/poses/bounding_box.yaml"
    )

    # 5.1 Bounding-box overlay
    foxglove_soft_obj_bbox_publisher_node = Node(
        package="foxglove_keypoint_publisher",
        executable="foxglove_keypoint_publisher_node",
        name="foxglove_soft_obj_bbox_publisher",
        parameters=[{"config_file": bbox_config_path}],
        remappings=[
            ("/keypoint_poses", SOFT_OBJECTS_BBOX_TOPIC),
            ("/keypoint_visualization", "/soft_obj_bbox_visualization"),
        ],
        output="screen",
    )
    nodes.append(foxglove_soft_obj_bbox_publisher_node)

    # 5.2 Inference timing overlay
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

    return nodes


def generate_launch_description():
    pkg_share = get_package_share_directory("rzv_demo_dexhand_w_sensors")
    default_force_threshold_config = os.path.join(
        pkg_share, "config", "hand", "object_force_thresholds.yaml"
    )
    default_glove_calibration_file = os.path.join(
        pkg_share, "config", "hand", "rh56e2_tactile_glove_cali.default.yaml"
    )

    return LaunchDescription(
        [
            # --- Perception ---
            DeclareLaunchArgument(
                "soft_objects_model_type",
                default_value="yolox_soft_objects",
                description="Soft-objects detection model type",
            ),
            DeclareLaunchArgument(
                "soft_objects_video_device",
                default_value="/dev/video0",
                description="Video device for the soft-objects detection camera",
            ),
            DeclareLaunchArgument(
                "soft_objects_camera_debug_fps",
                default_value="10.0",
                description="Foxglove debug throttle rate for /soft_objects_camera/image_raw_debug.",
            ),
            # --- Object-aware force threshold ---
            DeclareLaunchArgument(
                "force_threshold_config",
                default_value=default_force_threshold_config,
                description="YAML file with per-object force-threshold presets",
            ),
            # --- Hand + glove bringup pass-through ---
            DeclareLaunchArgument(
                "use_mock_hardware",
                default_value="true",
                description="Shared mock-hardware default for the hand and the glove.",
            ),
            DeclareLaunchArgument(
                "hand_use_mock_hardware",
                default_value="",
                description="Per-component override for the hand (true/false). Empty falls "
                            "back to use_mock_hardware.",
            ),
            DeclareLaunchArgument(
                "glove_use_mock_hardware",
                default_value="true",
                description="Per-component override for the glove (true/false). Glove is "
                            "not used by this demo, so it defaults to mock.",
            ),
            DeclareLaunchArgument(
                "hand_side",
                default_value="left",
                description='Hand side: "left" or "right".',
            ),
            DeclareLaunchArgument(
                "hand_serial_port",
                default_value="/dev/ttyUSB0",
                description="Serial port for the Inspire RH56E2 hand.",
            ),
            DeclareLaunchArgument(
                "glove_transport",
                default_value="spi",
                description='Glove backend: "serial" goes through the EVB MCU over USB-CDC; '
                            '"spi" talks directly to the Tenaci IC over Linux spidev.',
            ),
            DeclareLaunchArgument(
                "glove_serial_port",
                default_value="/dev/ttyACM0",
                description="Serial port for the SSC tactile glove board (glove_transport=serial).",
            ),
            DeclareLaunchArgument(
                "glove_spi_device",
                default_value="/dev/spidev1.0",
                description="Linux spidev character device for the Tenaci IC (glove_transport=spi).",
            ),
            DeclareLaunchArgument(
                "glove_spi_speed_hz",
                default_value="7500000",
                description="Maximum SPI clock frequency in Hz (glove_transport=spi).",
            ),
            DeclareLaunchArgument(
                "glove_spi_mode",
                default_value="0",
                description="SPI mode 0..3 (CPOL/CPHA combinations, glove_transport=spi).",
            ),
            DeclareLaunchArgument(
                "glove_calibration_file",
                default_value=default_glove_calibration_file,
                description="YAML file with amp_upper_limit and pad_<name>_amp_ref entries "
                            "for the SSC glove.",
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
