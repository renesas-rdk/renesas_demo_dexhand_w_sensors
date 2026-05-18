# *********************************************************************************************************************
# Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
#
# The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
# and/or its licensors ("Renesas") and subject to statutory and contractual protections.
# *********************************************************************************************************************

"""
Hand-landmark teleoperation demo for the Inspire RH56E2 dexterous hand.

Pipeline:
    USB camera
      -> hand_landmark_estimation        (rzv_pose_estimation, DRP-AI)
      -> hand_landmark_gripper_retargeter (arm_hand_control)
      -> hand_gripper_action_adapter      (dexhand_utils, from bringup)
      -> inspire_rh56e2_hand_joint_position_controller

Hand + tactile glove + gripper-action adapter bringup is delegated to inspire_rh56e2_hand_ssc_glove.launch.py; this
file only adds perception and retargeting on top.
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


# Topic that the hand_gripper_action_adapter (started inside the bringup)
# subscribes to. The retargeter must publish on this topic.
GRIPPER_COMMAND_TOPIC = "gripper_command"

# Topic produced by the DRP-AI hand landmark estimation node.
HAND_LANDMARKS_TOPIC = "/hand_landmark_estimation/hand_landmarks"


def launch_setup(context, *args, **kwargs):
    landmark_model_type = LaunchConfiguration("landmark_model_type")
    hand_video_device = LaunchConfiguration("hand_video_device")
    hand_camera_debug_fps = LaunchConfiguration("hand_camera_debug_fps")

    nodes = []

    # 0. Bring up the Inspire RH56E2 hand + SSC tactile glove + gripper-action
    #    adapter. This already starts ros2_control, controller spawners,
    #    hand_gripper_action_adapter, robot_state_publisher and
    #    foxglove_bridge.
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
            "gripper_mapping": LaunchConfiguration("gripper_mapping"),
            "run_foxglove_bridge_on_target": LaunchConfiguration("run_foxglove_bridge_on_target"),
            "foxglove_bridge_port": LaunchConfiguration("foxglove_bridge_port"),
            "foxglove_best_effort_qos_topic_whitelist": LaunchConfiguration(
                "foxglove_best_effort_qos_topic_whitelist"
            ),
        }.items(),
    )
    nodes.append(hand_glove_bringup)

    # 1. TVM threads for DRP-AI inference
    nodes.append(SetEnvironmentVariable("TVM_NUM_THREADS", "2"))

    # 2. USB camera feeding the hand-landmark model
    hand_camera_node = Node(
        package="v4l2_camera",
        executable="v4l2_camera_node",
        name="hand_camera",
        parameters=[
            {
                "video_device": hand_video_device,
                "output_encoding": "yuv422_yuy2",
                "image_size": [640, 480],
                "qos_overrides./hand_camera/image_raw.publisher.reliability": "best_effort",
                "qos_overrides./hand_camera/image_raw.publisher.history": "keep_last",
                "qos_overrides./hand_camera/image_raw.publisher.depth": 1,
            }
        ],
        remappings=[
            ("/image_raw", "/hand_camera/image_raw"),
        ],
    )
    nodes.append(hand_camera_node)

    hand_camera_debug_throttle = Node(
        package="rzv_demo_dexhand_w_sensors",
        executable="image_throttle_node",
        name="hand_camera_debug_throttle",
        parameters=[
            {
                "input_topic": "/hand_camera/image_raw",
                "output_topic": "/hand_camera/image_raw_debug",
                "fps": ParameterValue(hand_camera_debug_fps, value_type=float),
                "qos_depth": 1,
                "input_qos_reliability": "best_effort",
                "output_qos_reliability": "best_effort",
            }
        ],
    )
    nodes.append(hand_camera_debug_throttle)

    # 3. DRP-AI hand landmark estimation in a composable container
    ai_container = ComposableNodeContainer(
        name="ai_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        composable_node_descriptions=[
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
                    ("/hand_landmarks", HAND_LANDMARKS_TOPIC),
                    ("/inference_timing", "/hand_landmark_estimation/inference_timing"),
                ],
            ),
        ],
        output="screen",
        arguments=["--ros-args", "--log-level", "INFO"],
    )
    nodes.append(ai_container)

    # 4. Retarget thumb / index / middle pinch geometry into a 1-DoF gripper
    #    command that the bringup's hand_gripper_action_adapter consumes.
    gripper_retargeter_node = Node(
        package="arm_hand_control",
        executable="hand_landmark_gripper_retargeter",
        name="hand_landmark_gripper_retargeter",
        output="screen",
        parameters=[
            {
                "gripper_max_width": LaunchConfiguration("gripper_max_width"),
                "pinch_open_ratio": LaunchConfiguration("pinch_open_ratio"),
                "pinch_close_ratio": LaunchConfiguration("pinch_close_ratio"),
                "gripper_smooth_factor": LaunchConfiguration("gripper_smooth_factor"),
            }
        ],
        remappings=[
            ("hand_landmarks", HAND_LANDMARKS_TOPIC),
            ("gripper_command", GRIPPER_COMMAND_TOPIC),
        ],
    )
    nodes.append(gripper_retargeter_node)

    # 5. Foxglove visualization helpers for the landmark + bbox topics
    foxglove_keypoint_pkg_dir = get_package_share_directory("foxglove_keypoint_publisher")

    bbox_config_path = os.path.join(
        foxglove_keypoint_pkg_dir, "config/poses/bounding_box.yaml"
    )
    nodes.append(
        Node(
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
    )

    landmark_config_path = os.path.join(
        foxglove_keypoint_pkg_dir, "config/poses/hand_landmarks.yaml"
    )
    nodes.append(
        Node(
            package="foxglove_keypoint_publisher",
            executable="foxglove_keypoint_publisher_node",
            name="foxglove_hand_landmark_publisher",
            parameters=[{"config_file": landmark_config_path}],
            remappings=[
                ("/keypoint_poses", HAND_LANDMARKS_TOPIC),
                ("/keypoint_visualization", "/landmarks_visualization"),
            ],
            output="screen",
        )
    )

    nodes.append(
        Node(
            package="foxglove_keypoint_publisher",
            executable="inference_timing_overlay_node",
            name="hand_inference_timing_overlay_node",
            remappings=[
                ("/inference_timing", "/hand_landmark_estimation/inference_timing"),
                ("/inference_timing_visualization", "/hand_inference_timing_visualization"),
            ],
            output="screen",
        )
    )

    return nodes


def generate_launch_description():
    pkg_share = get_package_share_directory("rzv_demo_dexhand_w_sensors")
    default_glove_calibration_file = os.path.join(
        pkg_share, "config", "hand", "rh56e2_tactile_glove_cali.default.yaml"
    )

    return LaunchDescription(
        [
            # --- Perception ---
            DeclareLaunchArgument(
                "landmark_model_type",
                default_value="mediapipe_hand_landmark",
                description="Hand landmark model type",
            ),
            DeclareLaunchArgument(
                "hand_video_device",
                default_value="/dev/video0",
                description="Video device for the hand-landmark camera",
            ),
            DeclareLaunchArgument(
                "hand_camera_debug_fps",
                default_value="10.0",
                description="Foxglove debug throttle rate for /hand_camera/image_raw_debug.",
            ),
            # --- Retargeter ---
            DeclareLaunchArgument(
                "gripper_max_width",
                default_value="0.06",
                description="Upper bound of the gripper width in metres",
            ),
            DeclareLaunchArgument(
                "pinch_open_ratio",
                default_value="1.5",
                description="pinch/palm ratio mapped to gripper_max_width",
            ),
            DeclareLaunchArgument(
                "pinch_close_ratio",
                default_value="0.15",
                description="pinch/palm ratio mapped to 0.0 m",
            ),
            DeclareLaunchArgument(
                "gripper_smooth_factor",
                default_value="0.7",
                description="EMA smoothing factor for the published width",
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
                default_value="",
                description="Per-component override for the glove (true/false). Empty falls "
                            "back to use_mock_hardware.",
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
                "gripper_mapping",
                default_value="rh56e2_gripper_joint_mapping_3finger.yaml",
                description="Gripper-to-joint mapping YAML resolved from dexhand_utils/config.",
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
