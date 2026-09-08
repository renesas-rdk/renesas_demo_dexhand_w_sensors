# *********************************************************************************************************************
# Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
#
# The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
# and/or its licensors ("Renesas") and subject to statutory and contractual protections.
# *********************************************************************************************************************

"""Static-image launch for the three-model dexhand perception graph.

Same node and exec_config as integrated_rcar_demo, but fed from two still
images instead of the two USB cameras, and without any robot / force-sensor
nodes. Lets the YOLOX-hand, MediaPipe-landmark and YOLOX-soft models be
exercised end-to-end on a board with no camera and no hand attached.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('renesas_demo_dexhand_w_sensors')
    test_dir = os.path.join(pkg_dir, 'config', 'test')
    hand_image = os.path.join(test_dir, 'hand.jpg')
    soft_image = os.path.join(test_dir, 'soft_objects.jpg')

    image_publishers = [
        Node(
            package='image_publisher',
            executable='image_publisher_node',
            name='hand_image_publisher',
            parameters=[{'filename': hand_image, 'publish_rate': 5.0}],
            remappings=[('/image_raw', '/hand_camera/image_raw')],
        ),
        Node(
            package='image_publisher',
            executable='image_publisher_node',
            name='soft_objects_image_publisher',
            parameters=[{'filename': soft_image, 'publish_rate': 5.0}],
            remappings=[('/image_raw', '/soft_objects_camera/image_raw')],
        ),
    ]

    perception = Node(
        package='renesas_demo_dexhand_w_sensors',
        executable='dexhand_tri_cascade',
        name='dexhand_tri_cascade',
        parameters=[{
            'cascade_model_type': 'dexhand_tri_cascade',
            'confidence_threshold': 0.4,
            'iou_threshold': 0.45,
            'presence_threshold': 0.5,
            'processing_queue_size': 1,
            'landmark_queue_depth': 8,
            'smoothing_enabled': True,
            'smoothing_factor': 0.6,
            # Keep in sync with config/hand/object_force_thresholds.yaml.
            'soft_object_class_names': ['carrot', 'coke', 'egg', 'pp_cup', 'sponge'],
            'soft_object_confidence_threshold': 0.7,
            'soft_object_iou_threshold': 0.45,
        }],
        remappings=[
            ('hand_image_raw', '/hand_camera/image_raw'),
            ('soft_object_image_raw', '/soft_objects_camera/image_raw'),
            ('hand_bounding_box', '/hand_landmark_estimation/bounding_box'),
            ('hand_landmarks', '/hand_landmark_estimation/hand_landmarks'),
            ('soft_object_bounding_box', '/soft_objects_detection/bounding_box'),
            ('inference_timing_hand', '/hand_landmark_estimation/inference_timing'),
            ('inference_timing_landmark', '/hand_landmark_estimation/landmark_timing'),
            ('inference_timing_soft_object', '/soft_objects_detection/inference_timing'),
        ],
        output='screen',
    )

    return LaunchDescription([*image_publishers, perception])
