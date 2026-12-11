# *********************************************************************************************************************
# Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
#
# The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
# and/or its licensors ("Renesas") and subject to statutory and contractual protections.
# *********************************************************************************************************************

"""
Integrated Inspire RH56E2 dexterous hand + SSC tactile glove sensors demo (R-Car V4H).

Combines hand landmark teleoperation, object-aware force thresholds,
human-touch gestures, and dual-camera perception into one graph without
duplicating shared components:

    - one hand + tactile glove bringup
    - one hand camera and one soft-objects camera
    - one three-model perception graph
    - one set of Foxglove overlay helper nodes
    - one foxglove_bridge instance from the shared hand/glove bringup

Perception is a single plain (non-composable) dexhand_tri_cascade node:
rcar_model's GraphContext is process-global, so all three models are
declared in one exec_config.json. See dual_camera_tri_model_rcar_demo.launch.py.

Foxglove reads the image_transport /compressed topics that usb_cam already
advertises (~0.08 MB/frame vs ~0.92 MB raw), so no throttled image copy is
published.
"""

import os
from typing import List

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


GRIPPER_COMMAND_TOPIC = "gripper_command"
HAND_LANDMARKS_TOPIC = "/hand_landmark_estimation/hand_landmarks"
SOFT_OBJECTS_BBOX_TOPIC = "/soft_objects_detection/bounding_box"


def make_camera_node(name: str, video_device: str, framerate: float) -> Node:
    """USB camera publishing 640x480 rgb8 at <framerate> under /<name>/image_raw.

    Both webcams share one USB 2.0 root hub (480 Mbit/s), which cannot carry
    two uncompressed 640x480 YUYV streams at once. Requesting MJPG and
    decoding to rgb8 cuts the wire bandwidth ~11x at the cost of a software
    JPEG decode. usb_cam force-applies its own control defaults; its
    brightness default of 50 visibly darkens the C922, whose own default
    is 128.

    Exposure is not set here: usb_cam 0.8.1 shells out to `v4l2-ctl -c
    exposure_auto/exposure_absolute`, names uvcvideo dropped in Linux 5.10,
    so its `autoexposure` parameter silently does nothing on this kernel.
    See make_manual_exposure_action().
    """
    return Node(
        package="usb_cam",
        executable="usb_cam_node_exe",
        name=name,
        namespace=name,
        parameters=[
            {
                "video_device": video_device,
                "image_width": 640,
                "image_height": 480,
                "framerate": framerate,
                "pixel_format": "mjpeg2rgb",
                "brightness": 128,
            }
        ],
        output="screen",
    )


def make_manual_exposure_action(video_device: str, exposure: int = 150) -> TimerAction:
    """Lock <video_device> to manual exposure once its camera node is streaming.

    Runs at t=4s, after usb_cam has opened the device and applied its own
    controls, so nothing overwrites this afterwards. The UVC driver keeps the
    values for the life of the stream. `exposure` is in 100 us units
    (C922 range 3..2047); lower it if the scene is still blown out. Keep it
    under the frame period (333 at 30 fps) or the camera drops frames.
    """
    return TimerAction(
        period=4.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    "v4l2-ctl",
                    "--device",
                    video_device,
                    "-c",
                    f"auto_exposure=1,exposure_time_absolute={exposure}",
                ],
                output="screen",
            )
        ],
    )


def launch_setup(context, *args, **kwargs) -> List:
    cascade_model_type = LaunchConfiguration("cascade_model_type").perform(context)
    hand_video_device = LaunchConfiguration("hand_video_device").perform(context)
    soft_objects_video_device = LaunchConfiguration(
        "soft_objects_video_device"
    ).perform(context)
    gesture_config_file = LaunchConfiguration("gesture_config_file").perform(context)
    event_topic = LaunchConfiguration("event_topic").perform(context)
    force_threshold_config = LaunchConfiguration("force_threshold_config").perform(
        context
    )
    hand_camera_framerate = float(
        LaunchConfiguration("hand_camera_framerate").perform(context)
    )
    soft_objects_camera_framerate = float(
        LaunchConfiguration("soft_objects_camera_framerate").perform(context)
    )

    nodes = []
    # Limit TVM to one thread. On R-Car V4H, inference runs on the accelerator,
    # and each additional TVM worker thread busy-waits on a CPU core.
    nodes.append(SetEnvironmentVariable("TVM_NUM_THREADS", "1"))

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

    # 1. Cameras
    # The hand camera runs at 30 fps like the single-camera renesas_demo_dexhand
    # demo, so landmarks follow the hand closely. Soft objects barely move and
    # need no more than 15 fps.
    nodes.append(make_camera_node("hand_camera", hand_video_device, hand_camera_framerate))
    nodes.append(
        make_camera_node(
            "soft_objects_camera", soft_objects_video_device, soft_objects_camera_framerate
        )
    )
    nodes.append(make_manual_exposure_action(hand_video_device))
    nodes.append(make_manual_exposure_action(soft_objects_video_device))

    # 2. The single three-model graph.
    nodes.append(
        Node(
            package="renesas_demo_dexhand_w_sensors",
            executable="dexhand_tri_cascade",
            name="dexhand_tri_cascade",
            parameters=[
                {
                    "cascade_model_type": cascade_model_type,
                    "confidence_threshold": 0.4,
                    "iou_threshold": 0.45,
                    "presence_threshold": 0.5,
                    "processing_queue_size": 1,
                    "landmark_queue_depth": 8,
                    "smoothing_enabled": True,
                    # EMA weight of the previous landmarks: higher is smoother but lags
                    # more. 0.3 matches renesas_demo_dexhand's R-Car demo.
                    "smoothing_factor": 0.3,
                    # Follow one hand with a tight, rotation-aligned landmark crop and run the
                    # hand detector only when the hand is lost (helps with tilted or close hands).
                    "roi_tracking_enabled": True,
                    "bbox_expansion_scale": 1.5,
                    # Keep in sync with config/hand/object_force_thresholds.yaml.
                    "soft_object_class_names": [
                        "carrot",
                        "coke",
                        "egg",
                        "pp_cup",
                        "sponge",
                    ],
                    "soft_object_confidence_threshold": 0.7,
                    "soft_object_iou_threshold": 0.45,
                }
            ],
            remappings=[
                ("hand_image_raw", "/hand_camera/image_raw"),
                ("soft_object_image_raw", "/soft_objects_camera/image_raw"),
                ("hand_bounding_box", "/hand_landmark_estimation/bounding_box"),
                ("hand_landmarks", HAND_LANDMARKS_TOPIC),
                ("soft_object_bounding_box", SOFT_OBJECTS_BBOX_TOPIC),
                ("inference_timing_hand", "/hand_landmark_estimation/inference_timing"),
                ("inference_timing_landmark", "/hand_landmark_estimation/landmark_timing"),
                ("inference_timing_soft_object", "/soft_objects_detection/inference_timing"),
            ],
            output="screen",
            arguments=["--ros-args", "--log-level", "INFO"],
        )
    )

    # 3. Hand landmark teleoperation.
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

    # 4. Object-aware force threshold commands.
    nodes.append(
        Node(
            package="renesas_demo_dexhand_w_sensors",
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

    # 4b. Object-aware grasp-profile setter (switches the active grasp
    # profile in hand_gripper_action_adapter based on the detected class).
    nodes.append(
        Node(
            package="renesas_demo_dexhand_w_sensors",
            executable="object_gripper_mapping_setter",
            name="object_gripper_mapping_setter",
            output="screen",
            parameters=[force_threshold_config],
            remappings=[
                ("detections", SOFT_OBJECTS_BBOX_TOPIC),
            ],
        )
    )

    # 5. Human-touch gesture detection.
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

    # 6. Foxglove visualization helpers. The bridge itself is started by the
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


def generate_launch_description() -> LaunchDescription:
    demo_pkg_share = get_package_share_directory("renesas_demo_dexhand_w_sensors")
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
                "cascade_model_type",
                default_value="dexhand_tri_cascade",
                description=(
                    "Key into models_config.yaml selecting the exec_config.json that "
                    "declares all three models."
                ),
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
                "hand_camera_framerate",
                default_value="30.0",
                description="Hand-landmark camera frame rate (MJPEG, fps).",
            ),
            DeclareLaunchArgument(
                "soft_objects_camera_framerate",
                default_value="15.0",
                description="Soft-objects camera frame rate (MJPEG, fps).",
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
                default_value="rh56e2_gripper_joint_mapping.yaml",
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
