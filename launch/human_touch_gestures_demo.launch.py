# *********************************************************************************************************************
# Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
#
# The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
# and/or its licensors ("Renesas") and subject to statutory and contractual protections.
# *********************************************************************************************************************

"""
Human-touch gestures demo for the Inspire RH56E2 dexterous hand + Renesas SSC 7-pad tactile glove.

Pipeline:
    SSC tactile glove
      -> ssc_tactile_glove_ros2_control hardware interface
      -> tactile_glove_state_broadcaster (/tactile_glove_state_broadcaster/{names,values})
      -> human_touch_gestures_node (/tactile_gestures/event)

The launch file delegates hand + glove bringup to inspire_rh56e2_hand_ssc_glove.launch.py and only adds the gesture
detector on top. By default the glove uses real hardware (the demo is meaningless otherwise); the hand defaults to mock
so the demo can be exercised without the physical hand connected. Override either with the *_use_mock_hardware
arguments.

When the glove is mocked, gestures can still be exercised by publishing a 6-element std_msgs/Float64MultiArray to
/fake_tactile_glove_contact in the order [thumb, index, middle, ring, pinky, palm] — see
fake_tactile_glove_broadcaster.py in inspire_rh56e2_hand_ssc_glove_bringup.

Mock-mode test example
----------------------
Click buttons from the Dexterous Hand Tactile Pads panel in the Foxglove, or

Terminal 1 — start the demo with both components mocked:

    ros2 launch rzv_demo_dexhand_w_sensors human_touch_gestures_demo.launch.py use_mock_hardware:=true

Terminal 2 — watch the gesture stream:

    ros2 topic echo /tactile_gestures/event

Terminal 3 — drive the fake tactile contact bits. The vector order is [thumb, index, middle, ring, pinky, palm].

    # Palm long-press (Tier-1 wake gesture). Hold for >0.6 s -> STARTED, then release -> ENDED.
    ros2 topic pub --rate 50 /fake_tactile_glove_contact std_msgs/Float64MultiArray "{data: [0,0,0,0,0,1]}"
    # Ctrl-C after ~1 s, then release:
    ros2 topic pub --once /fake_tactile_glove_contact std_msgs/Float64MultiArray "{data: [0,0,0,0,0,0]}"

    # Pinch hold (thumb + index, exact mask, dwell 0.4 s).
    ros2 topic pub --rate 50 /fake_tactile_glove_contact std_msgs/Float64MultiArray "{data: [1,1,0,0,0,0]}"

    # Wrap hold (palm + 3 fingertips, dwell 0.5 s).
    ros2 topic pub --rate 50 /fake_tactile_glove_contact std_msgs/Float64MultiArray "{data: [1,1,1,0,0,1]}"

    # Single-finger long-press (e.g. middle = "menu select 2").
    ros2 topic pub --rate 50 /fake_tactile_glove_contact std_msgs/Float64MultiArray "{data: [0,0,1,0,0,0]}"

Expected output on /tactile_gestures/event for the palm long-press:

    name: palm_long_press
    pads: [palm]
    pads_mask: 32
    phase: 0          # PHASE_STARTED
    duration: 0.6
    ---
    name: palm_long_press
    pads: [palm]
    pads_mask: 32
    phase: 1          # PHASE_ENDED
    duration: <total hold time>
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context, *args, **kwargs):
    gesture_config_file = LaunchConfiguration("gesture_config_file").perform(context)
    event_topic = LaunchConfiguration("event_topic").perform(context)

    nodes = []

    # 0. Hand + glove bringup (controller_manager, controllers, foxglove bridge,
    # tactile_glove_state_broadcaster).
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

    # 1. Human-touch gestures detector.
    human_touch_gestures_node = Node(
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
                # The assembled bringup names the glove's ros2_control sensors with a "glove_" prefix
                # (see inspire_rh56e2_hand_ssc_glove_bringup), so the broadcaster keys are
                # "glove_pad_<name>/contact" — both for the real and the fake broadcaster.
                "key_prefix": "glove_pad_",
                "key_suffix": "/contact",
                "feedback_enabled": ParameterValue(
                    LaunchConfiguration("feedback_enabled"), value_type=bool
                ),
            }
        ],
    )
    nodes.append(human_touch_gestures_node)

    return nodes


def generate_launch_description():
    gesture_pkg_share = get_package_share_directory("human_touch_gestures")
    demo_pkg_share = get_package_share_directory("rzv_demo_dexhand_w_sensors")
    default_gesture_config = os.path.join(
        gesture_pkg_share, "config", "gesture_definitions.yaml"
    )
    default_glove_calibration_file = os.path.join(
        demo_pkg_share, "config", "hand", "rh56e2_tactile_glove_cali.default.yaml"
    )

    return LaunchDescription(
        [
            # --- Gesture detector ---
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
                description="Enable hand-motion feedback: every detected gesture plays a "
                            "short configurable finger motion on the Inspire RH56E2 hand. "
                            "Set to 'false' to suppress motion feedback while keeping "
                            "gesture detection active.",
            ),
            # --- Hand + glove bringup pass-through ---
            DeclareLaunchArgument(
                "use_mock_hardware",
                default_value="true",
                description="Shared mock-hardware default for the hand and the glove. "
                            "Override per-component below.",
            ),
            DeclareLaunchArgument(
                "hand_use_mock_hardware",
                default_value="true",
                description="Per-component override for the hand. Defaults to mock so the "
                            "demo can run without the physical hand. Set to 'false' to drive "
                            "the real Inspire RH56E2.",
            ),
            DeclareLaunchArgument(
                "glove_use_mock_hardware",
                default_value="true",
                description="Per-component override for the glove. Defaults to real "
                            "hardware because the demo needs live tactile data. Set to "
                            "'true' to use fake_tactile_glove_broadcaster instead.",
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
                default_value="serial",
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
                default_value="1000000",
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
