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
import socket
from urllib.parse import urlparse

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


GRIPPER_COMMAND_TOPIC = "gripper_command"
HAND_LANDMARKS_TOPIC = "/hand_landmark_estimation/hand_landmarks"
SOFT_OBJECTS_BBOX_TOPIC = "/soft_objects_detection/bounding_box"
STREAMING_ENV_FILE = "/etc/r365-streaming/streaming.env"
STUNNEL_SERVICE_NAME = "r365-whip-stunnel.service"
LOCAL_PROXY_HOSTS = {"127.0.0.1", "localhost", "::1"}
TRUE_LAUNCH_VALUES = {"1", "true", "yes", "on"}
FALSE_LAUNCH_VALUES = {"0", "false", "no", "off"}


def _read_streaming_env():
    values = {}
    try:
        with open(STREAMING_ENV_FILE, "r", encoding="utf-8") as env_file:
            for raw_line in env_file:
                line = raw_line.strip()
                if not line or line.startswith("#") or "=" not in line:
                    continue
                key, value = line.split("=", 1)
                values[key.strip()] = value.strip().strip("\"'")
    except FileNotFoundError:
        pass
    return values


def _resolve_channel_id(context, launch_arg_name):
    channel_id = LaunchConfiguration(launch_arg_name).perform(context).strip()
    if not channel_id.isdigit() or int(channel_id) < 1:
        raise RuntimeError(f"{launch_arg_name} must be a positive integer.")
    return str(int(channel_id))


def _resolve_positive_int(context, launch_arg_name):
    value = int(LaunchConfiguration(launch_arg_name).perform(context))
    if value <= 0:
        raise RuntimeError(f"{launch_arg_name} must be a positive integer.")
    return value


def _resolve_non_negative_float(context, launch_arg_name):
    value = float(LaunchConfiguration(launch_arg_name).perform(context))
    if value < 0.0:
        raise RuntimeError(f"{launch_arg_name} must be non-negative.")
    return value


def _as_bool(context, launch_arg_name):
    value = LaunchConfiguration(launch_arg_name).perform(context).strip().lower()
    if value in TRUE_LAUNCH_VALUES:
        return True
    if value in FALSE_LAUNCH_VALUES:
        return False
    raise RuntimeError(f"{launch_arg_name} must be one of true/false, yes/no, on/off, or 1/0.")


def _optional_launch_value(context, launch_arg_name):
    return LaunchConfiguration(launch_arg_name).perform(context).strip()


def _format_whip_endpoint(device_uuid, proxy_port, channel_id):
    return f"http://127.0.0.1:{proxy_port}/video/push/{device_uuid}_ch{channel_id}/whip"


def _resolve_whip_endpoint(context, endpoint_arg_name, channel_arg_name):
    whip_endpoint = LaunchConfiguration(endpoint_arg_name).perform(context).strip()
    if whip_endpoint:
        return whip_endpoint

    channel_id = _resolve_channel_id(context, channel_arg_name)
    values = _read_streaming_env()
    device_uuid = values.get("DEVICE_UUID", "").strip()
    proxy_port = values.get("WHIP_PROXY_PORT", "18443").strip()
    if device_uuid:
        return _format_whip_endpoint(device_uuid, proxy_port, channel_id)

    raise RuntimeError(
        f"No {endpoint_arg_name} was provided and DEVICE_UUID is missing from "
        f"{STREAMING_ENV_FILE}. Start the proxy first with: "
        f"sudo systemctl start {STUNNEL_SERVICE_NAME}"
    )


def _check_local_whip_proxy(whip_endpoint):
    parsed = urlparse(whip_endpoint)
    host = parsed.hostname
    if host not in LOCAL_PROXY_HOSTS:
        return

    port = parsed.port
    if port is None:
        port = 443 if parsed.scheme == "https" else 80

    try:
        with socket.create_connection((host, port), timeout=0.5):
            return
    except OSError as exc:
        raise RuntimeError(
            f"WHIP endpoint resolves to local proxy {host}:{port}, but that port "
            f"is not accepting connections: {exc}. Start the proxy first with: "
            f"sudo systemctl start {STUNNEL_SERVICE_NAME}"
        ) from exc


def _build_hw_whip_pipeline(whip_endpoint, target_bitrate):
    encoder = (
        f"omxh264enc control-rate=2 target-bitrate={target_bitrate} "
        "interval-intraframes=30 periodicity-idr=1 "
        "min-force-key-unit-interval=10000000000 use-dmabuf=true !"
    )

    return " ".join(
        [
            "queue leaky=downstream max-size-buffers=2 !",
            "vspmfilter dmabuf-use=true !",
            "video/x-raw,format=NV12,width=640,height=480 !",
            encoder,
            "video/x-h264,profile=(string)high,level=(string)4 !",
            "h264parse config-interval=-1 !",
            "video/x-h264,stream-format=avc,alignment=au !",
            f"whipclientsink congestion-control=disabled signaller::whip-endpoint={whip_endpoint}",
        ]
    )


def launch_setup(context, *args, **kwargs):
    landmark_model_type = LaunchConfiguration("landmark_model_type")
    hand_video_device = LaunchConfiguration("hand_video_device")
    soft_objects_model_type = LaunchConfiguration("soft_objects_model_type")
    soft_objects_video_device = LaunchConfiguration("soft_objects_video_device")
    camera_image_qos_reliability = LaunchConfiguration("camera_image_qos_reliability").perform(context)
    hand_camera_throttle_fps = LaunchConfiguration("hand_camera_throttle_fps")
    soft_objects_camera_throttle_fps = LaunchConfiguration("soft_objects_camera_throttle_fps")
    gesture_config_file = LaunchConfiguration("gesture_config_file").perform(context)
    event_topic = LaunchConfiguration("event_topic").perform(context)
    force_threshold_config = LaunchConfiguration("force_threshold_config").perform(context)

    ch1_framerate = LaunchConfiguration("ch1_framerate").perform(context)
    ch1_max_input_framerate = float(
        LaunchConfiguration("ch1_max_input_framerate").perform(context)
    )
    ch1_target_bitrate = _resolve_positive_int(context, "ch1_target_bitrate")
    ch2_framerate = LaunchConfiguration("ch2_framerate").perform(context)
    ch2_max_input_framerate = float(
        LaunchConfiguration("ch2_max_input_framerate").perform(context)
    )
    ch2_target_bitrate = _resolve_positive_int(context, "ch2_target_bitrate")

    enable_ch1_whip = _as_bool(context, "enable_ch1_whip")
    enable_ch2_whip = _as_bool(context, "enable_ch2_whip")
    whip_startup_stagger_seconds = _resolve_non_negative_float(
        context, "whip_startup_stagger_seconds"
    )
    ch1_whip_image_topic = (
        _optional_launch_value(context, "ch1_whip_image_topic")
        or "/hand_camera/image_raw_rendered"
    )
    ch2_whip_image_topic = (
        _optional_launch_value(context, "ch2_whip_image_topic")
        or "/soft_objects_camera/image_raw_rendered"
    )

    ch1_whip_pipeline = None
    if enable_ch1_whip:
        ch1_whip_endpoint = _resolve_whip_endpoint(
            context, "ch1_whip_endpoint", "ch1_whip_channel_id"
        )
        _check_local_whip_proxy(ch1_whip_endpoint)
        ch1_whip_pipeline = _build_hw_whip_pipeline(ch1_whip_endpoint, ch1_target_bitrate)

    ch2_whip_pipeline = None
    if enable_ch2_whip:
        ch2_whip_endpoint = _resolve_whip_endpoint(
            context, "ch2_whip_endpoint", "ch2_whip_channel_id"
        )
        _check_local_whip_proxy(ch2_whip_endpoint)
        ch2_whip_pipeline = _build_hw_whip_pipeline(ch2_whip_endpoint, ch2_target_bitrate)

    nodes = [
        # The R365 graph has many separate processes and FastDDS' SHM
        # transport hits open_and_lock_file failures on fastrtps_port* lock
        # files when this many participants start at once on this target.
        # Force UDPv4-only so all processes join the ROS graph reliably.
        SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"),
        SetEnvironmentVariable("TVM_NUM_THREADS", "2"),
    ]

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

    def make_image_renderer_node(name, image_topic, rendered_image_topic, annotation_topics):
        return Node(
            package="foxglove_keypoint_publisher",
            executable="image_annotations_renderer_node",
            name=name,
            output="screen",
            parameters=[
                {
                    "image_topic": image_topic,
                    "rendered_image_topic": rendered_image_topic,
                    "annotation_topics": annotation_topics,
                    "max_annotation_age_ms": 250,
                    "image_qos_reliability": camera_image_qos_reliability,
                    "annotation_qos_reliability": "best_effort",
                    "qos_depth": 1,
                    "anti_aliasing": True,
                    "render_text": True,
                }
            ],
        )

    def make_whip_stream_node(
        name, image_topic, gst_pipeline, framerate, max_input_framerate
    ):
        return Node(
            package="ros_gst_image_bridge",
            executable="image_to_gst_node",
            name=name,
            output="screen",
            parameters=[
                {
                    "image_topic": image_topic,
                    "gst_pipeline": gst_pipeline,
                    "framerate": framerate,
                    "qos_reliability": camera_image_qos_reliability,
                    "qos_depth": 1,
                    "max_buffers": 2,
                    "leaky_type": "downstream",
                    "block": False,
                    "buffer_allocator": "mmngr_dmabuf",
                    "mmngr_pool_size": 4,
                    "max_input_framerate": max_input_framerate,
                }
            ],
        )

    # 2. Camera nodes. AI input streams are throttled before inference to
    # reduce DRP-AI contention between the two models.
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
                    "exposure_dynamic_framerate": False,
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
                    "exposure_dynamic_framerate": False,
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
            name="hand_camera_throttle",
            input_topic="/hand_camera/image_raw",
            fps=hand_camera_throttle_fps,
            output_topic="/hand_camera/image_raw_debug",
        )
    )
    nodes.append(
        make_image_throttle_node(
            name="soft_objects_camera_throttle",
            input_topic="/soft_objects_camera/image_raw_full_rate",
            fps=soft_objects_camera_throttle_fps,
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
                            "confidence_threshold": 0.85,
                            "landmark_model_type": landmark_model_type,
                            "smoothing_enabled": True,
                            "smoothing_factor": 0.4,
                            "bbox_expansion_scale": 1.4,
                            "bbox_size_threshold": 64,
                            "image_qos_reliability": "best_effort",
                        }
                    ],
                    remappings=[
                        ("/image_raw", "/hand_camera/image_raw_debug"),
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
                            "confidence_threshold": 0.85,
                            "iou_threshold": 0.45,
                            "image_qos_reliability": "best_effort",
                        }
                    ],
                    remappings=[
                        ("/image_raw", "/soft_objects_camera/image_raw_debug"),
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

    # 8. R365 WHIP output. Burn the AI overlays into each camera stream and
    # publish the rendered hand camera to channel 1 and soft-object camera to
    # channel 2 by default. The WHIP input topics can be overridden to isolate
    # raw-camera, renderer, and WebRTC behavior without editing the launch file.
    nodes.extend(
        [
            make_image_renderer_node(
                name="hand_camera_r365_renderer",
                image_topic="/hand_camera/image_raw_debug",
                rendered_image_topic="/hand_camera/image_raw_rendered",
                annotation_topics=[
                    "/hand_bbox_visualization",
                    "/landmarks_visualization",
                ],
            ),
            make_image_renderer_node(
                name="soft_objects_camera_r365_renderer",
                image_topic="/soft_objects_camera/image_raw_debug",
                rendered_image_topic="/soft_objects_camera/image_raw_rendered",
                annotation_topics=[
                    "/soft_obj_bbox_visualization",
                ],
            ),
        ]
    )

    if enable_ch1_whip:
        nodes.append(LogInfo(msg="Starting R365 WHIP channel 1 immediately."))
        nodes.append(
            make_whip_stream_node(
                name="ch1_r365_whip",
                image_topic=ch1_whip_image_topic,
                gst_pipeline=ch1_whip_pipeline,
                framerate=ch1_framerate,
                max_input_framerate=ch1_max_input_framerate,
            )
        )
    if enable_ch2_whip:
        ch2_whip_node = make_whip_stream_node(
            name="ch2_r365_whip",
            image_topic=ch2_whip_image_topic,
            gst_pipeline=ch2_whip_pipeline,
            framerate=ch2_framerate,
            max_input_framerate=ch2_max_input_framerate,
        )
        if enable_ch1_whip and whip_startup_stagger_seconds > 0.0:
            nodes.append(
                LogInfo(
                    msg=(
                        "Delaying R365 WHIP channel 2 startup by "
                        f"{whip_startup_stagger_seconds:.1f} seconds."
                    )
                )
            )
            nodes.append(
                TimerAction(
                    period=whip_startup_stagger_seconds,
                    actions=[
                        LogInfo(msg="Starting delayed R365 WHIP channel 2."),
                        ch2_whip_node,
                    ],
                )
            )
        else:
            nodes.append(LogInfo(msg="Starting R365 WHIP channel 2 immediately."))
            nodes.append(ch2_whip_node)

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
                "hand_camera_throttle_fps",
                default_value="30.0",
                description=(
                    "Throttle rate for the shared hand-camera stream used by AI, "
                    "Foxglove, renderer, and WHIP."
                ),
            ),
            DeclareLaunchArgument(
                "soft_objects_camera_throttle_fps",
                default_value="30.0",
                description=(
                    "Throttle rate for the shared soft-objects camera stream used by "
                    "AI, Foxglove, renderer, and WHIP."
                ),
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
            # --- R365 WHIP streaming ---
            DeclareLaunchArgument(
                "ch1_whip_channel_id",
                default_value="1",
                description="WHIP channel suffix for ch1, the rendered hand-camera stream.",
            ),
            DeclareLaunchArgument(
                "ch2_whip_channel_id",
                default_value="2",
                description=(
                    "WHIP channel suffix for ch2, the rendered soft-objects camera stream."
                ),
            ),
            DeclareLaunchArgument(
                "ch1_whip_endpoint",
                default_value="",
                description=(
                    "Optional explicit WHIP endpoint for ch1, the rendered hand-camera stream. "
                    "When empty, build it from DEVICE_UUID and WHIP_PROXY_PORT in "
                    f"{STREAMING_ENV_FILE}."
                ),
            ),
            DeclareLaunchArgument(
                "ch2_whip_endpoint",
                default_value="",
                description=(
                    "Optional explicit WHIP endpoint for ch2, the rendered soft-objects stream. "
                    "When empty, build it from DEVICE_UUID and WHIP_PROXY_PORT in "
                    f"{STREAMING_ENV_FILE}."
                ),
            ),
            DeclareLaunchArgument(
                "enable_ch1_whip",
                default_value="true",
                description="Start ch1, the rendered hand-camera WHIP stream.",
            ),
            DeclareLaunchArgument(
                "enable_ch2_whip",
                default_value="true",
                description="Start ch2, the rendered soft-objects-camera WHIP stream.",
            ),
            DeclareLaunchArgument(
                "ch1_whip_image_topic",
                default_value="",
                description=(
                    "Optional image topic for ch1 WHIP. Empty uses "
                    "/hand_camera/image_raw_rendered."
                ),
            ),
            DeclareLaunchArgument(
                "ch2_whip_image_topic",
                default_value="",
                description=(
                    "Optional image topic for ch2 WHIP. Empty uses "
                    "/soft_objects_camera/image_raw_rendered."
                ),
            ),
            DeclareLaunchArgument(
                "whip_startup_stagger_seconds",
                default_value="45.0",
                description=(
                    "Delay ch2 WHIP node startup by this many seconds when both "
                    "channels are enabled. The default is long enough for ch1 to "
                    "receive rendered frames first, avoiding simultaneous hardware "
                    "encoder and WHIP session initialization."
                ),
            ),
            DeclareLaunchArgument(
                "ch1_framerate",
                default_value="30/1",
                description="Nominal framerate for ch1 WHIP.",
            ),
            DeclareLaunchArgument(
                "ch1_max_input_framerate",
                default_value="30.0",
                description="Maximum input framerate accepted by the ch1 WHIP stream node.",
            ),
            DeclareLaunchArgument(
                "ch1_target_bitrate",
                default_value="1500000",
                description="Target bitrate in bits/s for ch1 WHIP.",
            ),
            DeclareLaunchArgument(
                "ch2_framerate",
                default_value="30/1",
                description="Nominal framerate for ch2 WHIP.",
            ),
            DeclareLaunchArgument(
                "ch2_max_input_framerate",
                default_value="30.0",
                description="Maximum input framerate accepted by the ch2 WHIP stream node.",
            ),
            DeclareLaunchArgument(
                "ch2_target_bitrate",
                default_value="1500000",
                description="Target bitrate in bits/s for ch2 WHIP.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
