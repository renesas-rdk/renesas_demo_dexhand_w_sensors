# Renesas Demo DexHand with Sensors

Top-level launch and configuration package for Inspire RH56E2 dexterous-hand
demos on Renesas RZ/V2H RDK and R-Car V4H platforms. The platform is selected
by the `PRODUCT` environment variable of the build environment (`V2H` or
`V4H`), which drives both the conditional dependencies in `package.xml` and the
per-platform targets in `CMakeLists.txt`.

The package wires together:

- DRP-AI hand landmark estimation (`rzv_pose_estimation`, V2H)
- DRP-AI soft-object detection (`rzv_soft_objects_detection`, V2H)
- the R-Car tri-cascade perception node (`dexhand_tri_cascade`, V4H: YOLOX
  hand detect + MediaPipe hand landmarks + YOLOX soft objects, all in a
  single process)
- Inspire RH56E2 hand + SSC tactile glove bringup
- hand-landmark gripper teleoperation
- object-aware force-threshold and gripper-mapping updates
- tactile human-touch gesture detection
- Foxglove visualization layouts and the companion dexhand panels extension
- optional R365 WHIP + Foxglove compressed-video streaming

## Launch Files

| Launch file | Platform | Purpose | Foxglove layout |
|---|---|---|---|
| `integrated_demo.launch.py` | V2H | Full local demo: dual-camera perception, hand-landmark gripper teleop, object-aware force thresholds, object-aware gripper mapping, tactile gestures, hand/glove bringup, and Foxglove overlays. | `config/foxglove/integrated_demo.json` |
| `integrated_r365_streaming_demo.launch.py` | V2H | Integrated demo plus hardware H.264 streams for R365 WHIP and Foxglove `CompressedVideo` topics. | `config/foxglove/integrated_r365_streaming_demo.json` |
| `integrated_rcar_demo.launch.py` | V4H | Full local demo on R-Car: same graph as `integrated_demo.launch.py` with perception replaced by the single `dexhand_tri_cascade` node; Foxglove reads the `usb_cam` `/compressed` topics. | `config/foxglove/integrated_rcar_demo.json` |
| `dual_camera_dual_model_demo.launch.py` | V2H | Perception-only demo with hand landmarks and soft-object detection in one composable AI container. | `config/foxglove/dual_cam_dual_model.json` |
| `dual_camera_tri_model_rcar_demo.launch.py` | V4H | Perception-only demo on R-Car: two USB cameras into the three-model `dexhand_tri_cascade` graph plus the object-aware setter nodes. | `config/foxglove/dual_cam_dual_model.json` (retarget image panels to the `/compressed` topics) |
| `hand_landmark_gripper_teleop_demo.launch.py` | V2H | Hand camera -> hand landmarks -> gripper retargeter -> RH56E2 gripper action adapter. | `config/foxglove/hand_landmark_gripper_teleop.json` |
| `object_force_threshold_demo.launch.py` | V2H | Soft-object camera -> YOLOX detections -> per-class force-threshold and gripper-mapping updates. | `config/foxglove/object_force_threshold.json` |
| `human_touch_gestures_demo.launch.py` | both | SSC tactile glove -> human-touch gesture detector -> `/tactile_gestures/event`. | `config/foxglove/human_touch_gestures.json` |

All launch files are installed on both platforms; the platform column shows
where each demo's AI/camera dependencies are available.

## Helper Nodes

This package builds three C++ helper executables on both platforms, plus one
V4H-only inference node:

| Executable | Role |
|---|---|
| `image_throttle_node` | Republishes a `sensor_msgs/Image` stream at a configured max FPS with explicit input/output QoS settings. Used for debug and soft-object AI branches. |
| `object_force_threshold_setter` | Decodes the soft-object `PoseArray`, selects the highest-confidence class above `min_confidence`, and publishes a six-value force-threshold command. |
| `object_gripper_mapping_setter` | Decodes the same detections and publishes a grasp-profile name (`full_hand`, `three_fingers`, `pinch`) on `set_grasp_profile` for `hand_gripper_action_adapter` to switch to. |
| `dexhand_tri_cascade` (V4H only) | Runs all three V4H models (YOLOX hand -> MediaPipe landmarks, plus YOLOX soft objects) from one `exec_config.json` in a single process — `rcar_model`'s GraphContext is process-global, so the models cannot be split across nodes. Publishes the same `PoseArray` wire format and topic names as the V2H components. |

The object-aware nodes use generic topic names (`detections` and
`force_threshold_commands`) and the launch files remap them to the RH56E2 hand
topics. `set_grasp_profile` is already the adapter's topic and is not remapped.

## Dependencies

| Package/key | Used by |
|---|---|
| `rclcpp`, `geometry_msgs`, `std_msgs`, `sensor_msgs` | C++ helper nodes |
| `rclcpp_components` | composable DRP-AI containers (V2H only) |
| `renesas_model_utils_ros2` | decoding soft-object detections from `PoseArray`; V4H model-config loading |
| `rzv_pose_estimation` | hand landmark model component (V2H only) |
| `rzv_soft_objects_detection` | YOLOX soft-object model component (V2H only) |
| `rcar_model`, `rcar_yolox`, `rcar_mediapipe_hand` | `dexhand_tri_cascade` inference stages (V4H only) |
| `diagnostic_msgs` | `dexhand_tri_cascade` per-stage timings (V4H only) |
| `v4l2_camera` | USB camera capture (V2H only) |
| `usb_cam` | USB camera capture, MJPG decode (V4H only) |
| `ros_gst_image_bridge` | `integrated_r365_streaming_demo.launch.py` compressed-video and WHIP streams (V2H only) |
| `foxglove_keypoint_publisher`, `foxglove_bridge` | overlay topics and Foxglove WebSocket bridge |
| `inspire_rh56e2_hand_ssc_glove_bringup` | hand, glove, controllers, gripper adapter, robot state, and bridge bringup |
| `arm_hand_control` | hand-landmark gripper retargeter |
| `human_touch_gestures` | tactile gesture detector |

## Usage

Source the workspace install before launching:

```bash
source install/setup.bash
```

### Integrated Local Demo

Use this when the hand, glove, two cameras, AI models, object-aware behavior,
gesture detector, and Foxglove bridge should run together without duplicate
camera, AI, or bridge nodes.

```bash
ros2 launch renesas_demo_dexhand_w_sensors integrated_demo.launch.py \
  hand_video_device:=/dev/video0 \
  soft_objects_video_device:=/dev/video2
```

`integrated_demo.launch.py` defaults to the real hand and real glove:

| Argument | Default |
|---|---|
| `use_mock_hardware` | `false` |
| `hand_use_mock_hardware` | `false` |
| `glove_use_mock_hardware` | `false` |
| `hand_side` | `right` |
| `hand_serial_port` | `/dev/ttyUSB0` |
| `glove_transport` | `spi` |

For a fully mocked integrated graph, override both per-component flags:

```bash
ros2 launch renesas_demo_dexhand_w_sensors integrated_demo.launch.py \
  hand_use_mock_hardware:=true \
  glove_use_mock_hardware:=true
```

The soft-object branch is throttled by `soft_objects_camera_throttle_fps`
(default `10.0`) before both AI and Foxglove debug display. Camera QoS defaults
to `best_effort`.

### R365 / Compressed-Video Demo

`integrated_r365_streaming_demo.launch.py` runs the integrated graph and adds two
`ros_gst_image_bridge/image_to_gst_node` processes:

- channel 1: `/hand_camera/image_raw` -> `/hand_camera/compressed_video`
- channel 2: `/soft_objects_camera/image_raw_full_rate` ->
  `/soft_objects_camera/compressed_video`

Each stream renders the latest AI annotations locally, encodes one H.264 stream
with the hardware encoder, and tees it to Foxglove `CompressedVideo`. When WHIP
is enabled, the same encoded stream is also pushed to R365.

```bash
ros2 launch renesas_demo_dexhand_w_sensors integrated_r365_streaming_demo.launch.py \
  hand_video_device:=/dev/video0 \
  soft_objects_video_device:=/dev/video2
```

By default, both WHIP branches are enabled. If `ch1_whip_endpoint` or
`ch2_whip_endpoint` are empty, the launch file builds local proxy endpoints
from `DEVICE_UUID` and `WHIP_PROXY_PORT` in:

```text
/etc/r365-streaming/streaming.env
```

Start the local proxy before launching when using the generated endpoints:

```bash
sudo systemctl start r365-whip-stunnel.service
```

To use the compressed Foxglove topics without WHIP, disable both WHIP branches:

```bash
ros2 launch renesas_demo_dexhand_w_sensors integrated_r365_streaming_demo.launch.py \
  hand_video_device:=/dev/video0 \
  soft_objects_video_device:=/dev/video2 \
  enable_ch1_whip:=false \
  enable_ch2_whip:=false
```

Useful streaming arguments:

| Argument | Default | Description |
|---|---|---|
| `soft_objects_camera_ai_fps` | `5.0` | Soft-object AI throttle; encoded video still uses the full-rate camera topic. |
| `ch1_whip_channel_id` / `ch2_whip_channel_id` | `1` / `2` | Channel suffixes used when endpoints are generated from `streaming.env`. |
| `ch1_whip_endpoint` / `ch2_whip_endpoint` | empty | Explicit WHIP endpoint override. |
| `enable_ch1_whip` / `enable_ch2_whip` | `true` / `true` | Enable or disable the WHIP branch per stream. |
| `ch1_compressed_video_topic` / `ch2_compressed_video_topic` | `/hand_camera/compressed_video` / `/soft_objects_camera/compressed_video` | Foxglove compressed-video topics. |
| `overlay_max_annotation_age_ms` | `1000` | Max age for reusing low-rate AI annotations on full-rate encoded streams; `-1` keeps the latest overlay. |
| `overlay_anti_aliasing` | `false` | Smoother but slower overlay drawing. |
| `overlay_render_text` | `true` | Draw overlay text on encoded streams. |
| `ch1_target_bitrate` / `ch2_target_bitrate` | `2000000` / `2000000` | H.264 target bitrate in bits/s. |

### Dual-Camera Perception Demo

This launch file does not bring up the hand or tactile glove.

```bash
ros2 launch renesas_demo_dexhand_w_sensors dual_camera_dual_model_demo.launch.py \
  hand_video_device:=/dev/video0 \
  soft_objects_video_device:=/dev/video2
```

Both AI components run in one `component_container_mt`, which lets them share
the in-process DRP-AI scheduler. The soft-object AI branch uses
`soft_objects_camera_ai_fps` (default `2.0`) to reduce contention with the
hand-landmark pipeline. Foxglove shows the JPEG copies that the cameras
publish through image_transport:

- `/hand_camera/image_raw/compressed`
- `/soft_objects_camera/image_raw/compressed`

Disable the target-side Foxglove bridge if another ROS 2 machine will run it:

```bash
ros2 launch renesas_demo_dexhand_w_sensors dual_camera_dual_model_demo.launch.py \
  run_foxglove_bridge_on_target:=false
```

### R-Car V4H Demos

Both R-Car demos run perception in the single `dexhand_tri_cascade` node
(built only when `PRODUCT=V4H`) with all three models in one
`exec_config.json`. The model shared objects live in
`config/models/dexhand_tri_cascade/` (Git LFS). Cameras run through `usb_cam`
with `mjpeg2rgb` (two uncompressed 640x480 YUYV streams do not fit one USB
2.0 root hub), and Foxglove panels read the `image_transport` `/compressed`
topics `usb_cam` already advertises.

The node sends only the largest detected hand to the landmark model. With
`roi_tracking_enabled` (off by default in the node, on in both launch files)
it then follows that hand with a square crop aligned with the hand and runs
the hand detector again only once the hand is lost, which keeps tilted or
close hands usable. `bbox_expansion_scale` sizes the square around a
detection while the hand is being acquired.

Integrated demo (hand + glove bringup, teleop, object-aware setters, tactile
gestures, overlays — same graph as the V2H integrated demo):

```bash
ros2 launch renesas_demo_dexhand_w_sensors integrated_rcar_demo.launch.py \
  hand_video_device:=/dev/video0 \
  soft_objects_video_device:=/dev/video2
```

It takes the same hand/glove pass-through, teleop, force-threshold, and
gesture arguments as the V2H integrated demo, plus `cascade_model_type`
(default `dexhand_tri_cascade`, a key in `config/models/models_config.yaml`).

Perception-only demo (no hand or glove bringup; includes the object-aware
setter nodes and its own `foxglove_bridge`):

```bash
ros2 launch renesas_demo_dexhand_w_sensors dual_camera_tri_model_rcar_demo.launch.py \
  hand_video_device:=/dev/video0 \
  soft_objects_video_device:=/dev/video2
```

### Hand-Landmark Gripper Teleop Demo

Default mode is fully mocked hand/glove hardware plus a real hand camera.

```bash
ros2 launch renesas_demo_dexhand_w_sensors hand_landmark_gripper_teleop_demo.launch.py \
  hand_video_device:=/dev/video0
```

Real hand with mocked glove:

```bash
ros2 launch renesas_demo_dexhand_w_sensors hand_landmark_gripper_teleop_demo.launch.py \
  hand_video_device:=/dev/video0 \
  hand_use_mock_hardware:=false \
  glove_use_mock_hardware:=true \
  hand_serial_port:=/dev/ttyUSB0
```

Pipeline:

```text
USB camera
  -> hand_landmark_estimation
  -> hand_landmark_gripper_retargeter
  -> hand_gripper_action_adapter
  -> inspire_rh56e2_hand_joint_position_controller
```

Retargeting arguments:

| Argument | Default |
|---|---|
| `gripper_max_width` | `0.06` |
| `pinch_open_ratio` | `1.5` |
| `pinch_close_ratio` | `0.15` |
| `gripper_smooth_factor` | `0.7` |

### Object-Aware Force Threshold Demo

Default mode uses a real soft-object camera, a mocked hand, and a mocked glove.

```bash
ros2 launch renesas_demo_dexhand_w_sensors object_force_threshold_demo.launch.py \
  soft_objects_video_device:=/dev/video0
```

Real hand with mocked glove:

```bash
ros2 launch renesas_demo_dexhand_w_sensors object_force_threshold_demo.launch.py \
  soft_objects_video_device:=/dev/video0 \
  use_mock_hardware:=false \
  hand_serial_port:=/dev/ttyUSB0
```

Pipeline:

```text
USB camera
  -> rzv_soft_objects_detection
     /soft_objects_detection/bounding_box
  -> object_force_threshold_setter
     /inspire_rh56e2_hand_force_threshold_controller/commands
  -> object_gripper_mapping_setter
     /set_grasp_profile
```

Presets live in `config/hand/object_force_thresholds.yaml`. Class keys must
match the `yolox_soft_objects` model names: `carrot`, `coke`, `egg`, `pp_cup`,
and `sponge`.

Current behavior:

- detections below `min_confidence` are ignored
- the highest-confidence remaining detection is treated as the dominant class
- empty detection frames keep the last applied threshold and mapping
- unknown classes fall back to configured defaults
- default threshold and mapping can be published once at startup
- force thresholds are clamped to `[0, 3000]` grams per joint
- repeated identical classes/mapping filenames are deduplicated

### Human-Touch Gestures Demo

Default mode uses a real SSC tactile glove and a mocked hand. This is useful
for exercising gesture detection without moving the physical hand.

```bash
ros2 launch renesas_demo_dexhand_w_sensors human_touch_gestures_demo.launch.py
```

Real hand and real glove:

```bash
ros2 launch renesas_demo_dexhand_w_sensors human_touch_gestures_demo.launch.py \
  hand_use_mock_hardware:=false \
  glove_use_mock_hardware:=false \
  hand_serial_port:=/dev/ttyUSB0
```

Fully mocked:

```bash
ros2 launch renesas_demo_dexhand_w_sensors human_touch_gestures_demo.launch.py \
  glove_use_mock_hardware:=true
```

Watch the gesture stream:

```bash
ros2 topic echo /tactile_gestures/event
```

Drive fake contact bits when the glove is mocked. The order is
`[thumb, index, middle, ring, pinky, palm]`.

```bash
ros2 topic pub --rate 50 /fake_tactile_glove_contact std_msgs/Float64MultiArray \
  "{data: [0,0,0,0,0,1]}"
```

Release:

```bash
ros2 topic pub --once /fake_tactile_glove_contact std_msgs/Float64MultiArray \
  "{data: [0,0,0,0,0,0]}"
```

Gesture detection subscribes to
`/tactile_glove_state_broadcaster/{names,values}` and publishes
`human_touch_gestures/GestureEvent` messages. Set `feedback_enabled:=false` to
keep gesture detection active without hand-motion feedback.

## Common Launch Arguments

Most hand/glove demos pass these through to
`inspire_rh56e2_hand_ssc_glove.launch.py`:

| Argument | Meaning |
|---|---|
| `use_mock_hardware` | Shared fallback for hand and glove mock modes. |
| `hand_use_mock_hardware` | Per-component override for the RH56E2 hand. Empty values fall back to `use_mock_hardware` in focused demos. |
| `glove_use_mock_hardware` | Per-component override for the SSC glove. Empty values fall back to `use_mock_hardware` in focused demos. |
| `hand_side` | `left` or `right`. |
| `hand_speed` | Hand motor speed, available in integrated launches. |
| `hand_serial_port` | Serial port for the Inspire RH56E2 hand. |
| `glove_transport` | `spi` or `serial`. |
| `glove_calibration_file` | Calibration YAML from `config/hand/`. |
| `gripper_mapping` | Multi-profile gripper-to-joint mapping YAML resolved from `dexhand_utils/config`; holds all grasp profiles. |
| `run_foxglove_bridge_on_target` | Available in launches that directly expose the bringup bridge toggle. |

## Foxglove

The demos start `foxglove_bridge` on the target by default through either the
shared hand/glove bringup or the perception-only launch. Connect Foxglove Studio
to:

```text
ws://<target-ip>:8765
```

The shipped layouts subscribe to throttled `_debug` raw image topics, to
compressed-video topics in `integrated_r365_streaming_demo.json`, or to the
`usb_cam` `image_transport` `/compressed` topics in
`integrated_rcar_demo.json`. Subscribing panels directly to full-rate raw
camera topics increases target CPU and network load.

### Install the Companion Extension

1. Open Foxglove Studio Desktop.
2. Go to `Settings -> Extensions -> Install from file`.
3. Select `config/foxglove/renesasuxsst.foxglove-dexhand-panels-1.0.0.foxe`.
4. Restart Foxglove Studio or reload the panel registry.

The extension registers the custom dexhand control, tactile pad, gripper, and
force panels used by the layouts.

## Telemetry

`config/fluentbit_ros_bridge.yaml` defines a Fluent Bit ROS bridge sink for
soft-object inference timing:

- source topic: `/soft_objects_detection/inference_timing`
- output path: `/var/log/r365/dexhand_w_sensors_inference.jsonl`
- rate limit: 10-second mean windows (`0.1 Hz`)
- constants: `source=renesas_demo_dexhand_w_sensors`, `stage=soft_objects_detection`

## Package Notes

- Build type: `ament_cmake`; the build-time `PRODUCT` variable (V2H/V4H)
  selects the platform — CMake fails if it is unset, and the
  `dexhand_tri_cascade` executable is built only for V4H
- Installed directories: `launch/` and `config/` (all launch files install on
  both platforms; the V4H model `.so` files under `config/models/` are stored
  with Git LFS)
- Runtime camera encoding: 640x480 YUY2 from `v4l2_camera` (V2H) or 640x480
  MJPG decoded to rgb8 by `usb_cam` (V4H)
- V2H AI containers use `component_container_mt`; the V4H demos use the
  single-process `dexhand_tri_cascade` node instead
- `integrated_r365_streaming_demo.launch.py` also sets
  `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` to avoid Fast DDS shared-memory lock
  issues with the larger streaming graph
