# *********************************************************************************************************************
# Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
#
# The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
# and/or its licensors ("Renesas") and subject to statutory and contractual protections.
# *********************************************************************************************************************
"""
R-Car V4H perception demo: hand landmarks + soft-object detection.

    USB camera (hand)         -> in0 yolox_hand    (YOLOX 640x640)
                                   -> crops -> in1 mediapipe_landmark
    USB camera (soft objects) -> in2 yolox_soft    (YOLOX)

All three models are declared in a single exec_config.json and driven by one
plain (non-composable) node: rcar_model's GraphContext is process-global, so
the models cannot be split across composable nodes.

Topic names match the Foxglove layouts in config/foxglove/ and the downstream
nodes, which consume the same PoseArray wire format.
"""

import os
from typing import List

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def make_camera_node(name: str, video_device: str) -> Node:
    """USB camera publishing 640x480@15 rgb8 under /<name>/image_raw.

    Both webcams share one USB 2.0 root hub (480 Mbit/s), which cannot carry
    two uncompressed 640x480 YUYV streams at once. Requesting MJPG and
    decoding to rgb8 cuts the wire bandwidth ~11x at the cost of a software
    JPEG decode (~30% of one core per camera).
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
                "framerate": 15.0,
                "pixel_format": "mjpeg2rgb",
                "brightness": 128,
            }
        ],
        output="screen",
    )


def launch_setup(context, *args, **kwargs) -> List:
    hand_video_device = LaunchConfiguration("hand_video_device").perform(context)
    soft_objects_video_device = LaunchConfiguration(
        "soft_objects_video_device"
    ).perform(context)
    cascade_model_type = LaunchConfiguration("cascade_model_type").perform(context)

    demo_pkg_share = get_package_share_directory("renesas_demo_dexhand_w_sensors")
    nodes = []
    # Limit TVM to one thread. On R-Car V4H, inference runs on the accelerator,
    # and each additional TVM worker thread busy-waits on a CPU core.
    nodes.append(SetEnvironmentVariable("TVM_NUM_THREADS", "1"))

    # 1. Cameras
    nodes.append(make_camera_node("hand_camera", hand_video_device))
    nodes.append(make_camera_node("soft_objects_camera", soft_objects_video_device))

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
                    "smoothing_factor": 0.6,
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
                ("hand_landmarks", "/hand_landmark_estimation/hand_landmarks"),
                ("soft_object_bounding_box", "/soft_objects_detection/bounding_box"),
                ("inference_timing_hand", "/hand_landmark_estimation/inference_timing"),
                ("inference_timing_landmark", "/hand_landmark_estimation/landmark_timing"),
                ("inference_timing_soft_object", "/soft_objects_detection/inference_timing"),
            ],
            output="screen",
            arguments=["--ros-args", "--log-level", "INFO"],
        )
    )

    # 3. Foxglove bounding-box and hand-landmark overlays.
    fkp_share = get_package_share_directory("foxglove_keypoint_publisher")
    bbox_config = os.path.join(fkp_share, "config/poses/bounding_box.yaml")
    landmark_config = os.path.join(fkp_share, "config/poses/hand_landmarks.yaml")

    nodes.append(
        Node(
            package="foxglove_keypoint_publisher",
            executable="foxglove_keypoint_publisher_node",
            name="foxglove_hand_landmark_publisher",
            parameters=[{"config_file": landmark_config}],
            remappings=[
                ("/keypoint_poses", "/hand_landmark_estimation/hand_landmarks"),
                ("/keypoint_visualization", "/landmarks_visualization"),
            ],
            output="screen",
        )
    )

    nodes.append(
        Node(
            package="foxglove_keypoint_publisher",
            executable="foxglove_keypoint_publisher_node",
            name="foxglove_hand_bbox_publisher",
            parameters=[{"config_file": bbox_config}],
            remappings=[
                ("/keypoint_poses", "/hand_landmark_estimation/bounding_box"),
                ("/keypoint_visualization", "/hand_bbox_visualization"),
            ],
            output="screen",
        )
    )
    nodes.append(
        Node(
            package="foxglove_keypoint_publisher",
            executable="foxglove_keypoint_publisher_node",
            name="foxglove_soft_objects_bbox_publisher",
            parameters=[{"config_file": bbox_config}],
            remappings=[
                ("/keypoint_poses", "/soft_objects_detection/bounding_box"),
                ("/keypoint_visualization", "/soft_obj_bbox_visualization"),
            ],
            output="screen",
        )
    )

    # 4. Object-aware force thresholds and gripper mapping.
    thresholds_config = os.path.join(
        demo_pkg_share, "config/hand/object_force_thresholds.yaml"
    )
    nodes.append(
        Node(
            package="renesas_demo_dexhand_w_sensors",
            executable="object_force_threshold_setter",
            name="object_force_threshold_setter",
            parameters=[thresholds_config],
            remappings=[
                ("detections", "/soft_objects_detection/bounding_box"),
                (
                    "force_threshold_commands",
                    "/inspire_rh56e2_hand_force_threshold_controller/commands",
                ),
            ],
            output="screen",
        )
    )
    nodes.append(
        Node(
            package="renesas_demo_dexhand_w_sensors",
            executable="object_gripper_mapping_setter",
            name="object_gripper_mapping_setter",
            parameters=[thresholds_config],
            remappings=[
                ("detections", "/soft_objects_detection/bounding_box"),
            ],
            output="screen",
        )
    )

    # 5. Foxglove bridge for the web UI.
    nodes.append(
        Node(
            package="foxglove_bridge",
            executable="foxglove_bridge",
            name="foxglove_bridge",
            parameters=[{"port": 8765, "address": "0.0.0.0"}],
            output="screen",
        )
    )

    return nodes


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("hand_video_device", default_value="/dev/video0"),
        DeclareLaunchArgument("soft_objects_video_device", default_value="/dev/video2"),
        DeclareLaunchArgument("cascade_model_type", default_value="dexhand_tri_cascade"),
        OpaqueFunction(function=launch_setup),
    ])
