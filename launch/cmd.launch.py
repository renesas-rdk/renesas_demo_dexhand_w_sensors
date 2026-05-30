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

R365 streaming uses the same full-rate camera frames for WHIP and Foxglove:

    - each USB camera is opened once by v4l2_camera_node
    - each AI model receives a throttled raw-image branch
    - each image_to_gst_node overlays the latest AI annotations locally
    - each channel is encoded once, then split to WHIP and CompressedVideo
"""

import os
import socket
from urllib.parse import urlparse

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


def _as_bool(context, launch_arg_name):
    value = LaunchConfiguration(launch_arg_name).perform(context).strip().lower()
    if value in TRUE_LAUNCH_VALUES:
        return True
    if value in FALSE_LAUNCH_VALUES:
        return False
    raise RuntimeError(f"{launch_arg_name} must be one of true/false, yes/no, on/off, or 1/0.")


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


def _build_shared_whip_foxglove_pipeline(whip_endpoint, target_bitrate):
    encoder = (
        f"omxh264enc control-rate=2 target-bitrate={target_bitrate} "
        "interval-intraframes=15 periodicity-idr=1 "
        "min-force-key-unit-interval=10000000000 use-dmabuf=true !"
    )

    pipeline = [
        "queue leaky=downstream max-size-buffers=2 !",
        "vspmfilter dmabuf-use=true !",
        "video/x-raw,format=NV12,width=640,height=480 !",
        encoder,
        "video/x-h264,profile=(string)high,level=(string)4 !",
        "tee name=encoded",
    ]

    if whip_endpoint:
        pipeline.extend(
            [
                "encoded. ! queue leaky=downstream max-size-buffers=2 !",
                "h264parse config-interval=-1 !",
                "video/x-h264,stream-format=avc,alignment=au !",
                "whipclientsink congestion-control=disabled "
                f"signaller::whip-endpoint={whip_endpoint}",
            ]
        )

    pipeline.extend(
        [
            "encoded. ! queue leaky=downstream max-size-buffers=2 !",
            "h264parse config-interval=-1 !",
            "video/x-h264,stream-format=byte-stream,alignment=au !",
            "appsink name=compressed_video_sink sync=false emit-signals=false max-buffers=2 drop=true",
        ]
    )
    return " ".join(pipeline)


def _normalize_absolute_topic(topic):
    if topic.startswith("/"):
        return topic
    return f"/{topic}"


def _camera_qos_overrides(topic, qos_reliability):
    absolute_topic = _normalize_absolute_topic(topic)
    return {
        f"qos_overrides.{absolute_topic}.publisher.reliability": qos_reliability,
        f"qos_overrides.{absolute_topic}.publisher.history": "keep_last",
        f"qos_overrides.{absolute_topic}.publisher.depth": 1,
    }


def launch_setup(context, *args, **kwargs):
    landmark_model_type = LaunchConfiguration("landmark_model_type")
    hand_video_device = LaunchConfiguration("hand_video_device")
    soft_objects_model_type = LaunchConfiguration("soft_objects_model_type")
    soft_objects_video_device = LaunchConfiguration("soft_objects_video_device")
    camera_image_qos_reliability = LaunchConfiguration("camera_image_qos_reliability").perform(context)
    hand_camera_ai_fps = LaunchConfiguration("hand_camera_ai_fps")
    soft_objects_camera_ai_fps = LaunchConfiguration("soft_objects_camera_ai_fps")
    gesture_config_file = LaunchConfiguration("gesture_config_file").perform(context)
    event_topic = LaunchConfiguration("event_topic").perform(context)
    force_threshold_config = LaunchConfiguration("force_threshold_config").perform(context)

    ch1_compressed_video_topic = LaunchConfiguration("ch1_compressed_video_topic").perform(context)
    ch1_framerate = LaunchConfiguration("ch1_framerate").perform(context)
    ch1_max_input_framerate = float(
        LaunchConfiguration("ch1_max_input_framerate").perform(context)
    )
    ch1_target_bitrate = _resolve_positive_int(context, "ch1_target_bitrate")
    ch2_compressed_video_topic = LaunchConfiguration("ch2_compressed_video_topic").perform(context)
    ch2_framerate = LaunchConfiguration("ch2_framerate").perform(context)
    ch2_max_input_framerate = float(
        LaunchConfiguration("ch2_max_input_framerate").perform(context)
    )
    ch2_target_bitrate = _resolve_positive_int(context, "ch2_target_bitrate")

    enable_ch1_whip = _as_bool(context, "enable_ch1_whip")
    enable_ch2_whip = _as_bool(context, "enable_ch2_whip")
    overlay_max_annotation_age_ms = int(
        LaunchConfiguration("overlay_max_annotation_age_ms").perform(context)
    )
    overlay_anti_aliasing = _as_bool(context, "overlay_anti_aliasing")
    overlay_render_text = _as_bool(context, "overlay_render_text")

    ch1_whip_endpoint = None
    if enable_ch1_whip:
        ch1_whip_endpoint = _resolve_whip_endpoint(
            context, "ch1_whip_endpoint", "ch1_whip_channel_id"
        )
        _check_local_whip_proxy(ch1_whip_endpoint)

    ch2_whip_endpoint = None
    if enable_ch2_whip:
        ch2_whip_endpoint = _resolve_whip_endpoint(
            context, "ch2_whip_endpoint", "ch2_whip_channel_id"
        )
        _check_local_whip_proxy(ch2_whip_endpoint)

    ch1_shared_pipeline = _build_shared_whip_foxglove_pipeline(
        ch1_whip_endpoint,
        ch1_target_bitrate,
    )
    ch2_shared_pipeline = _build_shared_whip_foxglove_pipeline(
        ch2_whip_endpoint,
        ch2_target_bitrate,
    )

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
                "foxglove_bridge_port": LaunchConfiguration("foxglove_bridge_port"),
                "foxglove_best_effort_qos_topic_whitelist": LaunchConfiguration(
                    "foxglove_best_effort_qos_topic_whitelist"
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

    def make_whip_foxglove_stream_node(
        name,
        image_topic,
        compressed_video_topic,
        frame_id,
        gst_pipeline,
        framerate,
        max_input_framerate,
        overlay_annotation_topics,
    ):
        return Node(
            package="ros_gst_image_bridge",
            executable="image_to_gst_node",
            name=name,
            output="screen",
            parameters=[
                {
                    "image_topic": image_topic,
                    "compressed_video_topic": compressed_video_topic,
                    "gst_pipeline": gst_pipeline,
                    "compressed_sink_name": "compressed_video_sink",
                    "compressed_video_format": "h264",
                    "frame_id": frame_id,
                    "framerate": framerate,
                    "qos_reliability": camera_image_qos_reliability,
                    "qos_depth": 1,
                    "max_buffers": 2,
                    "leaky_type": "downstream",
                    "block": False,
                    "buffer_allocator": "mmngr_dmabuf",
                    "mmngr_pool_size": 4,
                    "max_input_framerate": max_input_framerate,
                    "publish_compressed_video": True,
                    "overlay_annotation_topics": overlay_annotation_topics,
                    "overlay_annotation_qos_reliability": "best_effort",
                    "overlay_max_annotation_age_ms": overlay_max_annotation_age_ms,
                    "overlay_anti_aliasing": overlay_anti_aliasing,
                    "overlay_render_text": overlay_render_text,
                }
            ],
        )

    # 2. Camera nodes. Full-rate raw topics feed streaming; throttled branches
    # feed AI so inference load does not cap the browser/video stream FPS.
    nodes.append(
        Node(
            package="v4l2_camera",
            executable="v4l2_camera_node",
            name="hand_camera",
            output="screen",
            parameters=[
                {
                    "video_device": hand_video_device,
                    "output_encoding": "yuv422_yuy2",
                    "image_size": [640, 480],
                    "exposure_dynamic_framerate": False,
                    **_camera_qos_overrides(
                        "/hand_camera/image_raw",
                        camera_image_qos_reliability,
                    ),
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
            output="screen",
            parameters=[
                {
                    "video_device": soft_objects_video_device,
                    "output_encoding": "yuv422_yuy2",
                    "image_size": [640, 480],
                    "exposure_dynamic_framerate": False,
                    **_camera_qos_overrides(
                        "/soft_objects_camera/image_raw_full_rate",
                        camera_image_qos_reliability,
                    ),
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
            fps=hand_camera_ai_fps,
            output_topic="/hand_camera/image_raw_debug",
        )
    )
    nodes.append(
        make_image_throttle_node(
            name="soft_objects_camera_throttle",
            input_topic="/soft_objects_camera/image_raw_full_rate",
            fps=soft_objects_camera_ai_fps,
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

    # 8. Shared R365 WHIP + Foxglove compressed-video output. Each stream uses
    # the full-rate raw camera topic and overlays the latest low-rate AI
    # annotations inside image_to_gst_node before one hardware H.264 encode.
    nodes.extend(
        [
            make_whip_foxglove_stream_node(
                name="ch1_r365_whip_foxglove",
                image_topic="/hand_camera/image_raw",
                compressed_video_topic=ch1_compressed_video_topic,
                frame_id="hand_camera",
                gst_pipeline=ch1_shared_pipeline,
                framerate=ch1_framerate,
                max_input_framerate=ch1_max_input_framerate,
                overlay_annotation_topics=[
                    "/landmarks_visualization",
                ],
            ),
            make_whip_foxglove_stream_node(
                name="ch2_r365_whip_foxglove",
                image_topic="/soft_objects_camera/image_raw_full_rate",
                compressed_video_topic=ch2_compressed_video_topic,
                frame_id="soft_objects_camera",
                gst_pipeline=ch2_shared_pipeline,
                framerate=ch2_framerate,
                max_input_framerate=ch2_max_input_framerate,
                overlay_annotation_topics=[
                    "/soft_obj_bbox_visualization",
                ],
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
                "hand_camera_ai_fps",
                default_value="25.0",
                description=(
                    "Throttle rate for the hand-camera AI branch. The streamed "
                    "video still uses the full-rate raw camera topic."
                ),
            ),
            DeclareLaunchArgument(
                "soft_objects_camera_ai_fps",
                default_value="5.0",
                description=(
                    "Throttle rate for the soft-objects AI branch. The streamed "
                    "video still uses the full-rate raw camera topic."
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
            DeclareLaunchArgument(
                "foxglove_bridge_port",
                default_value="8765",
                description="WebSocket port used by the target foxglove_bridge.",
            ),
            DeclareLaunchArgument(
                "foxglove_best_effort_qos_topic_whitelist",
                default_value='[".*image_raw.*", ".*compressed_video.*"]',
                description=(
                    "Python/JSON list of regexes for Foxglove BEST_EFFORT topic "
                    "subscriptions."
                ),
            ),
            # --- R365 WHIP + Foxglove compressed streaming ---
            DeclareLaunchArgument(
                "ch1_whip_channel_id",
                default_value="1",
                description="WHIP channel suffix for ch1, the hand-camera stream.",
            ),
            DeclareLaunchArgument(
                "ch2_whip_channel_id",
                default_value="2",
                description="WHIP channel suffix for ch2, the soft-objects camera stream.",
            ),
            DeclareLaunchArgument(
                "ch1_whip_endpoint",
                default_value="",
                description=(
                    "Optional explicit WHIP endpoint for ch1, the hand-camera stream. "
                    "When empty, build it from DEVICE_UUID and WHIP_PROXY_PORT in "
                    f"{STREAMING_ENV_FILE}."
                ),
            ),
            DeclareLaunchArgument(
                "ch2_whip_endpoint",
                default_value="",
                description=(
                    "Optional explicit WHIP endpoint for ch2, the soft-objects stream. "
                    "When empty, build it from DEVICE_UUID and WHIP_PROXY_PORT in "
                    f"{STREAMING_ENV_FILE}."
                ),
            ),
            DeclareLaunchArgument(
                "enable_ch1_whip",
                default_value="true",
                description=(
                    "Add a WHIP branch to ch1. The ch1 CompressedVideo topic is "
                    "published regardless."
                ),
            ),
            DeclareLaunchArgument(
                "enable_ch2_whip",
                default_value="true",
                description=(
                    "Add a WHIP branch to ch2. The ch2 CompressedVideo topic is "
                    "published regardless."
                ),
            ),
            DeclareLaunchArgument(
                "ch1_compressed_video_topic",
                default_value="/hand_camera/compressed_video",
                description="Foxglove CompressedVideo topic for ch1.",
            ),
            DeclareLaunchArgument(
                "ch2_compressed_video_topic",
                default_value="/soft_objects_camera/compressed_video",
                description="Foxglove CompressedVideo topic for ch2.",
            ),
            DeclareLaunchArgument(
                "overlay_max_annotation_age_ms",
                default_value="1000",
                description=(
                    "Maximum age for reusing low-rate AI annotations on the "
                    "full-rate encoded streams. Use -1 to keep the latest overlay."
                ),
            ),
            DeclareLaunchArgument(
                "overlay_anti_aliasing",
                default_value="false",
                description="Enable smoother but slower overlay drawing.",
            ),
            DeclareLaunchArgument(
                "overlay_render_text",
                default_value="true",
                description="Enable overlay text drawing on the encoded streams.",
            ),
            DeclareLaunchArgument(
                "ch1_framerate",
                default_value="30/1",
                description="Nominal framerate for ch1 encoded stream.",
            ),
            DeclareLaunchArgument(
                "ch1_max_input_framerate",
                default_value="0.0",
                description=(
                    "Maximum input framerate accepted by the ch1 stream node. "
                    "0.0 disables input throttling."
                ),
            ),
            DeclareLaunchArgument(
                "ch1_target_bitrate",
                default_value="1500000",
                description="Target bitrate in bits/s for ch1 hardware encode.",
            ),
            DeclareLaunchArgument(
                "ch2_framerate",
                default_value="30/1",
                description="Nominal framerate for ch2 encoded stream.",
            ),
            DeclareLaunchArgument(
                "ch2_max_input_framerate",
                default_value="0.0",
                description=(
                    "Maximum input framerate accepted by the ch2 stream node. "
                    "0.0 disables input throttling."
                ),
            ),
            DeclareLaunchArgument(
                "ch2_target_bitrate",
                default_value="1500000",
                description="Target bitrate in bits/s for ch2 hardware encode.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
