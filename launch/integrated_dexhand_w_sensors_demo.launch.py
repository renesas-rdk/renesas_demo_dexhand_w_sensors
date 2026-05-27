# *********************************************************************************************************************
# Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
#
# The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
# and/or its licensors ("Renesas") and subject to statutory and contractual protections.
# *********************************************************************************************************************

"""
Integrated Inspire RH56E2 dexterous hand + SSC tactile glove sensors demo.

This launch file combines the package's hand landmark teleoperation,
object-aware force threshold, human-touch gesture, and dual-camera dual-model
perception demos into one graph without duplicating shared components:

    - one hand + tactile glove bringup
    - one hand camera and one soft-objects camera
    - one composable AI container with hand landmarks and soft-object detection
    - one set of Foxglove overlay helper nodes
    - one foxglove_bridge instance from the shared hand/glove bringup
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


GRIPPER_COMMAND_TOPIC = "gripper_command"
HAND_LANDMARKS_TOPIC = "/hand_landmark_estimation/hand_landmarks"
SOFT_OBJECTS_BBOX_TOPIC = "/soft_objects_detection/bounding_box"


def launch_setup(context, *args, **kwargs):
    landmark_model_type = LaunchConfiguration("landmark_model_type")
    hand_video_device = LaunchConfiguration("hand_video_device")
    soft_objects_model_type = LaunchConfiguration("soft_objects_model_type")
    soft_objects_video_device = LaunchConfiguration("soft_objects_video_device")
    camera_image_qos_reliability = LaunchConfiguration("camera_image_qos_reliability").perform(context)
    soft_objects_camera_ai_fps = LaunchConfiguration("soft_objects_camera_ai_fps")
    hand_camera_debug_fps = LaunchConfiguration("hand_camera_debug_fps")
    soft_objects_camera_debug_fps = LaunchConfiguration("soft_objects_camera_debug_fps")
    gesture_config_file = LaunchConfiguration("gesture_config_file").perform(context)
    event_topic = LaunchConfiguration("event_topic").perform(context)
    force_threshold_config = LaunchConfiguration("force_threshold_config").perform(context)

    nodes = []

    # 0. Hand + glove bringup. This starts controller_manager, controllers,
    # tactile_glove_state_broadcaster, hand_gripper_action_adapter, and the
    # single foxglove_bridge instance used by this integrated demo.
    bringup_share = get_package_share_directory("inspire_rh56e2_hand_ssc_glove_bringup")
    nodes.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_share, "launch", "inspire_rh56e2_hand_ssc_glove.launch.py")
            ),
            launch_arguments={
                "use_mock_hardware": LaunchConfiguration("use_mock_hardware"),
                "hand_use_mock_hardware": LaunchConfiguration("hand_use_mock_hardware"),
                "glove_use_mock_hardware": LaunchConfiguration("glove_use_mock_hardware"),
                "hand_side": LaunchConfiguration("hand_side"),
                "hand_speed": LaunchConfiguration("hand_speed"),
                "hand_serial_port": LaunchConfiguration("hand_serial_port"),
                "glove_transport": LaunchConfiguration("glove_transport"),
                "glove_calibration_file": LaunchConfiguration("glove_calibration_file"),
                "gripper_mapping": LaunchConfiguration("gripper_mapping"),
                "run_foxglove_bridge_on_target": LaunchConfiguration(
                    "run_foxglove_bridge_on_target"
                ),
            }.items(),
        )
    )

    # 1. TVM threads for DRP-AI inference.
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

    # 2. Camera nodes. The soft-object camera is throttled before AI inference
    # to reduce DRP-AI contention with hand landmark estimation.
    nodes.append(
        Node(
            package="v4l2_camera",
            executable="v4l2_camera_node",
            name="hand_camera",
            parameters=[
                {
                    "video_device": hand_video_device,
                    "output_encoding": "yuv422_yuy2",
                    "image_size": [640, 480],
                    "qos_overrides./hand_camera/image_raw.publisher.reliability":
                        camera_image_qos_reliability,
                    "qos_overrides./hand_camera/image_raw.publisher.history": "keep_last",
                    "qos_overrides./hand_camera/image_raw.publisher.depth": 1,
                }
            ],
            remappings=[
                ("/image_raw", "/hand_camera/image_raw"),
            ],
        )
    )

    nodes.append(
        Node(
            package="v4l2_camera",
            executable="v4l2_camera_node",
            name="soft_objects_camera",
            parameters=[
                {
                    "video_device": soft_objects_video_device,
                    "output_encoding": "yuv422_yuy2",
                    "image_size": [640, 480],
                    "qos_overrides./soft_objects_camera/image_raw_full_rate.publisher.reliability":
                        camera_image_qos_reliability,
                    "qos_overrides./soft_objects_camera/image_raw_full_rate.publisher.history":
                        "keep_last",
                    "qos_overrides./soft_objects_camera/image_raw_full_rate.publisher.depth": 1,
                }
            ],
            remappings=[
                ("/image_raw", "/soft_objects_camera/image_raw_full_rate"),
            ],
        )
    )

    nodes.append(
        make_image_throttle_node(
            name="soft_objects_camera_throttle",
            input_topic="/soft_objects_camera/image_raw_full_rate",
            fps=soft_objects_camera_ai_fps,
            output_topic="/soft_objects_camera/image_raw",
        )
    )
    nodes.append(
        make_image_throttle_node(
            name="hand_camera_debug_throttle",
            input_topic="/hand_camera/image_raw",
            fps=hand_camera_debug_fps,
            output_topic="/hand_camera/image_raw_debug",
        )
    )
    nodes.append(
        make_image_throttle_node(
            name="soft_objects_camera_debug_throttle",
            input_topic="/soft_objects_camera/image_raw_full_rate",
            fps=soft_objects_camera_debug_fps,
            output_topic="/soft_objects_camera/image_raw_debug",
        )
    )

    # 3. Shared composable AI container for both DRP-AI models.
    nodes.append(
        ComposableNodeContainer(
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
    )

    # 4. Hand landmark teleoperation.
    nodes.append(
        Node(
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
    )

    # 5. Object-aware force threshold commands.
    nodes.append(
        Node(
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
    )

    # 5b. Object-aware gripper-mapping setter (hot-reloads gripper joint
    # mapping in hand_gripper_action_adapter based on the detected class).
    nodes.append(
        Node(
            package="rzv_demo_dexhand_w_sensors",
            executable="object_gripper_mapping_setter",
            name="object_gripper_mapping_setter",
            output="screen",
            parameters=[force_threshold_config],
            remappings=[
                ("detections", SOFT_OBJECTS_BBOX_TOPIC),
                (
                    "gripper_mapping_request",
                    "/inspire_rh56e2_hand_gripper/mapping_request",
                ),
            ],
        )
    )

    # 6. Human-touch gesture detection.
    nodes.append(
        Node(
            package="human_touch_gestures",
            executable="human_touch_gestures_node",
            name="human_touch_gestures",
            output="screen",
            parameters=[
                {
                    "config_file": gesture_config_file,
                    "names_topic": "/tactile_glove_state_broadcaster/names",
                    "values_topic": "/tactile_glove_state_broadcaster/values",
                    "event_topic": event_topic,
                    "pad_names": ["thumb", "index", "middle", "ring", "pinky", "palm"],
                    "key_prefix": "glove_pad_",
                    "key_suffix": "/contact",
                    "feedback_enabled": ParameterValue(
                        LaunchConfiguration("feedback_enabled"), value_type=bool
                    ),
                }
            ],
        )
    )

    # 7. Foxglove visualization helpers. The bridge itself is started by the
    # shared hand/glove bringup above, so do not create another bridge node here.
    foxglove_keypoint_pkg_dir = get_package_share_directory("foxglove_keypoint_publisher")
    bbox_config_path = os.path.join(
        foxglove_keypoint_pkg_dir, "config/poses/bounding_box.yaml"
    )
    landmark_config_path = os.path.join(
        foxglove_keypoint_pkg_dir, "config/poses/hand_landmarks.yaml"
    )

    nodes.extend(
        [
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
            ),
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
            ),
            Node(
                package="foxglove_keypoint_publisher",
                executable="foxglove_keypoint_publisher_node",
                name="foxglove_soft_obj_bbox_publisher",
                parameters=[{"config_file": bbox_config_path}],
                remappings=[
                    ("/keypoint_poses", SOFT_OBJECTS_BBOX_TOPIC),
                    ("/keypoint_visualization", "/soft_obj_bbox_visualization"),
                ],
                output="screen",
            ),
            Node(
                package="foxglove_keypoint_publisher",
                executable="inference_timing_overlay_node",
                name="soft_obj_inference_timing_overlay_node",
                remappings=[
                    ("/inference_timing", "/soft_objects_detection/inference_timing"),
                    ("/inference_timing_visualization", "/soft_obj_inference_timing_visualization"),
                ],
                output="screen",
            ),
            Node(
                package="foxglove_keypoint_publisher",
                executable="inference_timing_overlay_node",
                name="hand_inference_timing_overlay_node",
                remappings=[
                    ("/inference_timing", "/hand_landmark_estimation/inference_timing"),
                    ("/inference_timing_visualization", "/hand_inference_timing_visualization"),
                ],
                output="screen",
            ),
        ]
    )

    return nodes


def generate_launch_description():
    demo_pkg_share = get_package_share_directory("rzv_demo_dexhand_w_sensors")
    gesture_pkg_share = get_package_share_directory("human_touch_gestures")
    default_force_threshold_config = os.path.join(
        demo_pkg_share, "config", "hand", "object_force_thresholds.yaml"
    )
    default_glove_calibration_file = os.path.join(
        demo_pkg_share, "config", "hand", "rh56e2_tactile_glove_cali.palm_only.yaml"
    )
    default_gesture_config = os.path.join(
        gesture_pkg_share, "config", "gesture_definitions.yaml"
    )

    return LaunchDescription(
        [
            # --- Perception ---
            DeclareLaunchArgument(
                "landmark_model_type",
                default_value="mediapipe_hand_landmark",
                description="Hand landmark model type.",
            ),
            DeclareLaunchArgument(
                "soft_objects_model_type",
                default_value="yolox_soft_objects",
                description="Soft-objects detection model type.",
            ),
            DeclareLaunchArgument(
                "hand_video_device",
                default_value="/dev/video0",
                description="Video device for the hand-landmark camera.",
            ),
            DeclareLaunchArgument(
                "soft_objects_video_device",
                default_value="/dev/video2",
                description="Video device for the soft-objects detection camera.",
            ),
            DeclareLaunchArgument(
                "camera_image_qos_reliability",
                default_value="best_effort",
                description="QoS reliability for v4l2_camera image publishers.",
            ),
            DeclareLaunchArgument(
                "soft_objects_camera_ai_fps",
                default_value="2.0",
                description="Throttle rate for /soft_objects_camera/image_raw used by AI.",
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
            # --- Hand landmark teleoperation ---
            DeclareLaunchArgument(
                "gripper_max_width",
                default_value="0.06",
                description="Upper bound of the gripper width in metres.",
            ),
            DeclareLaunchArgument(
                "pinch_open_ratio",
                default_value="1.5",
                description="Pinch/palm ratio mapped to gripper_max_width.",
            ),
            DeclareLaunchArgument(
                "pinch_close_ratio",
                default_value="0.15",
                description="Pinch/palm ratio mapped to 0.0 m.",
            ),
            DeclareLaunchArgument(
                "gripper_smooth_factor",
                default_value="0.7",
                description="EMA smoothing factor for the published width.",
            ),
            # --- Object-aware force threshold ---
            DeclareLaunchArgument(
                "force_threshold_config",
                default_value=default_force_threshold_config,
                description="YAML file with per-object force-threshold presets.",
            ),
            # --- Human-touch gestures ---
            DeclareLaunchArgument(
                "gesture_config_file",
                default_value=default_gesture_config,
                description="YAML overrides for per-rule enabled/dwell.",
            ),
            DeclareLaunchArgument(
                "event_topic",
                default_value="/tactile_gestures/event",
                description="Output topic for human_touch_gestures/GestureEvent messages.",
            ),
            DeclareLaunchArgument(
                "feedback_enabled",
                default_value="true",
                description="Enable hand-motion feedback for detected tactile gestures.",
            ),
            # --- Hand + glove bringup pass-through ---
            DeclareLaunchArgument(
                "use_mock_hardware",
                default_value="false",
                description="Shared mock-hardware default for the hand and the glove.",
            ),
            DeclareLaunchArgument(
                "hand_use_mock_hardware",
                default_value="false",
                description="Per-component override for the hand.",
            ),
            DeclareLaunchArgument(
                "glove_use_mock_hardware",
                default_value="false",
                description="Per-component override for the glove.",
            ),
            DeclareLaunchArgument(
                "hand_side",
                default_value="right",
                description='Hand side: "left" or "right".',
            ),
            DeclareLaunchArgument(
                "hand_speed",
                default_value="500",
                description="Hand motor speed (0-1000).",
            ),
            DeclareLaunchArgument(
                "hand_serial_port",
                default_value="/dev/ttyUSB0",
                description="Serial port for the Inspire RH56E2 hand.",
            ),
            DeclareLaunchArgument(
                "glove_transport",
                default_value="spi",
                description='Glove backend: "serial" or "spi".',
            ),
            DeclareLaunchArgument(
                "glove_calibration_file",
                default_value=default_glove_calibration_file,
                description="YAML file with SSC glove calibration entries.",
            ),
            DeclareLaunchArgument(
                "gripper_mapping",
                default_value="rh56e2_gripper_joint_mapping_3finger.yaml",
                description="Gripper-to-joint mapping YAML resolved from dexhand_utils/config.",
            ),
            DeclareLaunchArgument(
                "run_foxglove_bridge_on_target",
                default_value="true",
                description="Start foxglove_bridge on this target.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
