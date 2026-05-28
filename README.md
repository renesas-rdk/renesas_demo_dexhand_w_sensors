# RZ/V Demo DexHand with Sensors

Launch files for dexterous-hand demos on Renesas RZ/V2H RDK platforms. The package
ties together DRP-AI perception (hand landmarks, soft-object detection), the
Inspire RH56E2 hand bringup, the SSC tactile glove, and Foxglove visualization
into reproducible top-level launch files.

## Demos

| Launch file | Purpose |
|---|---|
| `integrated_dexhand_w_sensors_demo.launch.py` | Integrated all-features demo: dual-camera AI perception, hand-landmark gripper teleop, object-aware force threshold, human-touch gestures, hand + tactile glove bringup, and Foxglove visualization in one graph without duplicating shared nodes. |
| `integrated_dexhand_w_sensors_demo_gst.launch.py` | GST accelerated integrated demo variant: same graph as the integrated demo, with `ros_gst_image_bridge` camera capture and hardware-compressed Foxglove video topics. |
| `integrated_dexhand_w_sensors_demo_r365.launch.py` | R365 WHIP integrated demo variant: same graph as the integrated demo, with rendered AI overlay video streams published to WHIP channels 1 and 2. |
| `dual_camera_dual_model_demo.launch.py` | Dual-camera AI perception: hand landmark estimation + YOLOX soft-object detection running concurrently as composable nodes on a shared DRP-AI scheduler. |
| `hand_landmark_gripper_teleop_demo.launch.py` | Hand-landmark teleoperation: USB camera -> hand landmark estimation -> pinch retargeter -> RH56E2 hand (with SSC tactile glove). |
| `object_force_threshold_demo.launch.py` | Object-aware force threshold and gripper mapping: USB camera -> YOLOX soft-object detection -> per-class force-threshold preset and gripper mapping updates. |
| `human_touch_gestures_demo.launch.py` | Human-touch gestures: SSC tactile glove -> `human_touch_gestures` detector -> `/tactile_gestures/event` (long-press, pinch hold, wrap hold, double-tap palm, ...). |

## Dependencies

| Package | Used by |
|---|---|
| `rzv_pose_estimation` | integrated, dual-camera, teleop |
| `rzv_soft_objects_detection` | integrated, dual-camera, force-threshold |
| `rzv_model_utils_ros2` | integrated, force-threshold (decodes the YOLOX `PoseArray`) |
| `v4l2_camera` | all standard camera demos |
| `ros_gst_image_bridge` | GST integrated demo variant (raw AI images + hardware-compressed Foxglove video) |
| `foxglove_keypoint_publisher` | integrated, dual-camera, teleop, force-threshold |
| `foxglove_bridge` | all demos |
| `arm_hand_control` | integrated, teleop (gripper retargeter) |
| `inspire_rh56e2_hand_ssc_glove_bringup` | integrated, teleop, force-threshold, gestures (hand + glove + controllers) |
| `human_touch_gestures` | integrated, gestures (contact-only HRI gesture detector) |

## Usage

### Integrated all-features demo

Use the integrated launch when you want the full package demo in one process
graph: dual-camera perception, gripper teleop, object-aware force thresholds,
tactile gestures, hand/glove bringup, and Foxglove overlays.

```bash
ros2 launch rzv_demo_dexhand_w_sensors integrated_dexhand_w_sensors_demo.launch.py \
  hand_video_device:=/dev/video0 \
  soft_objects_video_device:=/dev/video2
```

The launch deliberately shares components that would otherwise be duplicated
when composing the focused demos by hand:

* One `inspire_rh56e2_hand_ssc_glove.launch.py` include for hand, glove,
  controllers, gripper action adapter, and `foxglove_bridge`.
* One hand camera and one soft-objects camera.
* One `component_container_mt` with both DRP-AI models.
* One set of Foxglove overlay helper nodes.

By default the integrated demos use the real hand and real glove. For a fully
mocked run, set the per-component mock flags to `true`:

```bash
ros2 launch rzv_demo_dexhand_w_sensors integrated_dexhand_w_sensors_demo.launch.py \
  hand_use_mock_hardware:=true \
  glove_use_mock_hardware:=true
```

### GST accelerated integrated demo

Use the `_gst` launch variant when Foxglove should consume hardware-compressed
H.264 video while the AI nodes continue to receive raw YUY2 image topics:

```bash
ros2 launch rzv_demo_dexhand_w_sensors integrated_dexhand_w_sensors_demo_gst.launch.py \
  hand_video_device:=/dev/video0 \
  soft_objects_video_device:=/dev/video2
```

Load `config/foxglove/integrated_demo_gst.json` with this launch variant. Its
image panels subscribe to `/hand_camera/compressed_video` and
`/soft_objects_camera/compressed_video` to reduce target CPU load and network
bandwidth.

### R365 WHIP integrated demo

Use the `_r365` launch variant to stream rendered AI overlay videos to R365
WHIP. By default the hand camera publishes to channel 1 and the soft-objects
camera publishes to channel 2.

```bash
ros2 launch rzv_demo_dexhand_w_sensors integrated_dexhand_w_sensors_demo_r365.launch.py \
  hand_video_device:=/dev/video0 \
  soft_objects_video_device:=/dev/video2
```

### Dual-camera AI demo

```bash
ros2 launch rzv_demo_dexhand_w_sensors dual_camera_dual_model_demo.launch.py \
  hand_video_device:=/dev/video0 \
  soft_objects_video_device:=/dev/video2
```

Both AI nodes run inside a single `component_container_mt` and share the
DRP-AI scheduler singleton. The soft-objects camera is software-throttled to
2 Hz by this package's lightweight image throttle to reduce DRP-AI contention
with the higher-priority hand-tracking pipeline.

Foxglove image panels use separate throttled debug topics by default:
`/hand_camera/image_raw_debug` and `/soft_objects_camera/image_raw_debug`.
Each defaults to 10 fps so debug viewing does not subscribe to the full-rate
AI camera feeds.

### Hand-landmark gripper teleop demo

```bash
ros2 launch rzv_demo_dexhand_w_sensors hand_landmark_gripper_teleop_demo.launch.py \
  hand_video_device:=/dev/video0 \
  use_mock_hardware:=false \
  hand_serial_port:=/dev/ttyUSB0
```

Fully mocked (no hand or glove hardware required, only the camera):

```bash
ros2 launch rzv_demo_dexhand_w_sensors hand_landmark_gripper_teleop_demo.launch.py \
  hand_video_device:=/dev/video0 \
  use_mock_hardware:=true
```

Real hand with mocked tactile glove (per-component overrides; either flag may
be set independently of `use_mock_hardware`):

```bash
ros2 launch rzv_demo_dexhand_w_sensors hand_landmark_gripper_teleop_demo.launch.py \
  hand_video_device:=/dev/video0 \
  hand_use_mock_hardware:=false \
  glove_use_mock_hardware:=true \
  hand_serial_port:=/dev/ttyUSB0
```

Pipeline:

```
USB camera
  -> hand_landmark_estimation         (rzv_pose_estimation, DRP-AI)
  -> hand_landmark_gripper_retargeter (arm_hand_control)
  -> hand_gripper_action_adapter      (dexhand_utils, from bringup)
  -> inspire_rh56e2_hand_joint_position_controller
```

The hand + tactile glove + gripper-action adapter bringup is delegated to
`inspire_rh56e2_hand_ssc_glove.launch.py`; this launch file only adds the
perception and retargeting nodes on top.

### Object-aware force threshold demo

Apply a per-finger force-threshold preset to the RH56E2 hand whenever the
YOLOX soft-object detector reports a new dominant object class. Useful for
demoing material-aware grasping (e.g. low force on `egg`, moderate force on
`coke`).

```bash
ros2 launch rzv_demo_dexhand_w_sensors object_force_threshold_demo.launch.py \
  soft_objects_video_device:=/dev/video0 \
  use_mock_hardware:=false \
  hand_serial_port:=/dev/ttyUSB0
```

Fully mocked (no hand hardware required, only a camera):

```bash
ros2 launch rzv_demo_dexhand_w_sensors object_force_threshold_demo.launch.py \
  soft_objects_video_device:=/dev/video0 \
  use_mock_hardware:=true
```

Pipeline:

```
USB camera
  -> rzv_soft_objects_detection (YOLOX, DRP-AI)
     /soft_objects_detection/bounding_box  (geometry_msgs/PoseArray)
  -> object_force_threshold_setter        (this package)
     /inspire_rh56e2_hand_force_threshold_controller/commands
     (std_msgs/Float64MultiArray, 6 doubles in grams)
  -> object_gripper_mapping_setter        (this package)
     /inspire_rh56e2_hand_gripper/mapping_request
  -> ForwardCommandController -> RH56E2 hardware interface
```

The setter nodes use generic relative topic names (`detections`,
`force_threshold_commands`, `gripper_mapping_request`) that the launch file
remaps to the concrete topics above; reuse them from another launch file by
overriding the remappings.

Behavior:

* Only publishes when the dominant detected class **changes** ("last-class
memory" dedup) so the hardware is not hammered when the same object stays
in frame.
* Empty detection frames keep the previously applied threshold (no reset).
* Unknown classes fall back to `default_thresholds`.
* Optionally publishes `default_thresholds` once at startup
(`apply_default_on_startup`).
* Values are clamped to the hardware range `[0, 3000] g` per finger.
* Gripper mapping requests use `object_gripper_mappings` from the same config.

Presets live in `config/hand/object_force_thresholds.yaml`. Class keys must
match the YOLOX `names` map in
`rzv_soft_objects_detection/config/models/models_config.yaml` and stay short
(the encoder packs at most ~15 ASCII characters across 4 poses).

Example preset block:

```yaml
object_force_threshold_setter:
  ros__parameters:
    min_confidence: 0.4
    apply_default_on_startup: true
    joints:
      - thumb_proximal_yaw_joint
      - thumb_proximal_pitch_joint
      - index_proximal_joint
      - middle_proximal_joint
      - ring_proximal_joint
      - pinky_proximal_joint
    default_thresholds:
      thumb_proximal_yaw_joint: 1000.0
      # ... per-joint defaults
    object_thresholds:
      egg:
        thumb_proximal_yaw_joint: 300.0
        # ... per-joint values for this class
```

### Human-touch gestures demo

Detect contact-only HRI gestures from the SSC tactile glove (long-press,
pinch hold, wrap hold, double-tap palm, ...) and publish them as
`human_touch_gestures/GestureEvent` messages on `/tactile_gestures/event`.
Useful as a wake / mode-switch input for higher-level demos.

Real hand + real glove:

```bash
ros2 launch rzv_demo_dexhand_w_sensors human_touch_gestures_demo.launch.py \
  hand_use_mock_hardware:=false \
  glove_use_mock_hardware:=false \
  hand_serial_port:=/dev/ttyUSB0
```

Real glove + mock hand:

```bash
ros2 launch rzv_demo_dexhand_w_sensors human_touch_gestures_demo.launch.py \
  hand_use_mock_hardware:=true \
  glove_use_mock_hardware:=false
```

Fully mocked hand + glove (no hardware required; drive contact bits via
`/fake_tactile_glove_contact`, or click pads in the *Dexterous Hand Tactile
Pads* Foxglove panel):

```bash
ros2 launch rzv_demo_dexhand_w_sensors human_touch_gestures_demo.launch.py \
  use_mock_hardware:=true \
  glove_use_mock_hardware:=true
```

Watch the gesture stream:

```bash
ros2 topic echo /tactile_gestures/event
```

Drive fake contact bits (order is `[thumb, index, middle, ring, pinky, palm]`):

```bash
# Palm long-press (Tier-1 wake): hold >0.6 s -> STARTED, release -> ENDED.
ros2 topic pub --rate 50 /fake_tactile_glove_contact std_msgs/Float64MultiArray \
  "{data: [0,0,0,0,0,1]}"
# Ctrl-C, then release:
ros2 topic pub --once /fake_tactile_glove_contact std_msgs/Float64MultiArray \
  "{data: [0,0,0,0,0,0]}"
```

Pipeline:

```
SSC tactile glove
  -> ssc_tactile_glove_ros2_control hardware interface
  -> tactile_glove_state_broadcaster
     /tactile_glove_state_broadcaster/{names,values}
  -> human_touch_gestures_node
     /tactile_gestures/event   (human_touch_gestures/GestureEvent)
```

The hand + tactile glove bringup is delegated to
`inspire_rh56e2_hand_ssc_glove.launch.py`; this launch file only adds the
gesture detector on top. The detector is parameterised with
`key_prefix: "glove_pad_"` and `key_suffix: "/contact"` to match the
broadcaster keys produced by the assembled bringup (xacro `prefix=glove_`).

See the `human_touch_gestures` package README for the full gesture catalogue,
tier definitions, and tap-cadence configuration.

## Launch arguments

### `integrated_dexhand_w_sensors_demo.launch.py`

Perception:

| Argument | Default | Description |
|----------|---------|-------------|
| `landmark_model_type` | `mediapipe_hand_landmark` | Hand landmark model type |
| `soft_objects_model_type` | `yolox_soft_objects` | Soft-objects detection model type |
| `hand_video_device` | `/dev/video0` | Video device for hand landmark camera |
| `soft_objects_video_device` | `/dev/video2` | Video device for soft objects detection camera |
| `camera_image_qos_reliability` | `best_effort` | QoS reliability for camera publishers and throttle nodes |
| `soft_objects_camera_ai_fps` | `2.0` | Throttle rate for `/soft_objects_camera/image_raw` used by soft-object detection |
| `hand_camera_debug_fps` | `10.0` | Foxglove debug throttle rate for `/hand_camera/image_raw_debug` |
| `soft_objects_camera_debug_fps` | `10.0` | Foxglove debug throttle rate for `/soft_objects_camera/image_raw_debug` |

Retargeter, force-threshold, and gestures:

| Argument | Default | Description |
|----------|---------|-------------|
| `gripper_max_width` | `0.06` | Upper bound of the gripper width in metres |
| `pinch_open_ratio` | `1.5` | pinch/palm ratio mapped to `gripper_max_width` |
| `pinch_close_ratio` | `0.15` | pinch/palm ratio mapped to the closed end |
| `gripper_smooth_factor` | `0.7` | EMA smoothing factor for the published width |
| `force_threshold_config` | `config/hand/object_force_thresholds.yaml` (in this package's share dir) | YAML file with per-object force-threshold presets |
| `gesture_config_file` | `human_touch_gestures/config/gesture_definitions.yaml` (in that package's share dir) | YAML overrides for per-rule `enabled`/`dwell_seconds` |
| `event_topic` | `/tactile_gestures/event` | Output topic for `human_touch_gestures/GestureEvent` messages |
| `feedback_enabled` | `true` | Enable hand-motion feedback for detected gestures |

Hand + glove bringup:

| Argument | Default | Description |
|----------|---------|-------------|
| `use_mock_hardware` | `false` | Shared mock-hardware default for hand and glove |
| `hand_use_mock_hardware` | `false` | Per-component override for the RH56E2 hand; set to _(empty)_ to fall back to `use_mock_hardware` |
| `glove_use_mock_hardware` | `false` | Per-component override for the SSC tactile glove; set to _(empty)_ to fall back to `use_mock_hardware` |
| `hand_side` | `right` | `left` or `right` |
| `hand_speed` | `500` | Hand motor speed (0-1000) |
| `hand_serial_port` | `/dev/ttyUSB0` | Serial port for the Inspire RH56E2 hand |
| `glove_transport` | `spi` | SSC glove backend: `serial` or `spi` |
| `glove_calibration_file` | `config/hand/rh56e2_tactile_glove_cali.palm_only.yaml` (in this package's share dir) | YAML with SSC glove calibration entries |
| `gripper_mapping` | `rh56e2_gripper_joint_mapping_3finger.yaml` | Gripper-to-joint mapping YAML in `dexhand_utils/config` |
| `run_foxglove_bridge_on_target` | `true` | Start `foxglove_bridge` from the shared hand/glove bringup; set `false` when running the bridge on another PC |

### `dual_camera_dual_model_demo.launch.py`

| Argument | Default | Description |
|----------|---------|-------------|
| `landmark_model_type` | `mediapipe_hand_landmark` | Hand landmark model type |
| `hand_video_device` | `/dev/video0` | Video device for hand landmark camera |
| `soft_objects_video_device` | `/dev/video2` | Video device for soft objects detection camera |
| `soft_objects_model_type` | `yolox_soft_objects` | Soft objects detection model type |
| `camera_image_qos_reliability` | `best_effort` | QoS reliability for `v4l2_camera` image publishers |
| `soft_objects_camera_ai_fps` | `2.0` | Throttle rate for `/soft_objects_camera/image_raw` used by soft-object detection |
| `hand_camera_debug_fps` | `10.0` | Foxglove debug throttle rate for `/hand_camera/image_raw_debug` |
| `soft_objects_camera_debug_fps` | `10.0` | Foxglove debug throttle rate for `/soft_objects_camera/image_raw_debug` |
| `run_foxglove_bridge_on_target` | `true` | Start `foxglove_bridge` on the target; set `false` when running the bridge on another PC |
| `foxglove_bridge_port` | `8765` | WebSocket port used by the target bridge |
| `foxglove_best_effort_qos_topic_whitelist` | `[".*image_raw.*"]` | Regex list for Foxglove BEST_EFFORT subscriptions |

### `hand_landmark_gripper_teleop_demo.launch.py`

Perception:

| Argument | Default | Description |
|----------|---------|-------------|
| `landmark_model_type` | `mediapipe_hand_landmark` | Hand landmark model type |
| `hand_video_device` | `/dev/video0` | Video device for the hand-landmark camera |
| `hand_camera_debug_fps` | `10.0` | Foxglove debug throttle rate for `/hand_camera/image_raw_debug` |

Retargeter (see `arm_hand_control` for calibration):

| Argument | Default | Description |
|----------|---------|-------------|
| `gripper_max_width` | `0.06` | Upper bound of the gripper width in metres |
| `pinch_open_ratio` | `1.5` | pinch/palm ratio mapped to `gripper_max_width` |
| `pinch_close_ratio` | `0.15` | pinch/palm ratio mapped to the closed end |
| `gripper_smooth_factor` | `0.7` | EMA smoothing factor for the published width |

Hand + glove bringup (passed through to `inspire_rh56e2_hand_ssc_glove.launch.py`):

| Argument | Default | Description |
|----------|---------|-------------|
| `use_mock_hardware` | `true` | Shared mock-hardware default for hand and glove |
| `hand_use_mock_hardware` | _(empty)_ | Per-component override for the hand |
| `glove_use_mock_hardware` | _(empty)_ | Per-component override for the glove |
| `hand_side` | `left` | `left` or `right` |
| `hand_serial_port` | `/dev/ttyUSB0` | Serial port for the Inspire RH56E2 hand |
| `glove_transport` | `spi` | SSC glove backend: `serial` or `spi` |
| `glove_calibration_file` | `config/hand/rh56e2_tactile_glove_cali.default.yaml` (in this package's share dir) | YAML with SSC glove calibration entries |
| `gripper_mapping` | `rh56e2_gripper_joint_mapping_3finger.yaml` | Gripper-to-joint mapping YAML in `dexhand_utils/config` |
| `run_foxglove_bridge_on_target` | `true` | Start `foxglove_bridge` on the target; set `false` when running the bridge on another PC |
| `foxglove_bridge_port` | `8765` | WebSocket port used by the target bridge |
| `foxglove_best_effort_qos_topic_whitelist` | `[".*image_raw.*"]` | Regex list for Foxglove BEST_EFFORT subscriptions |

### `object_force_threshold_demo.launch.py`

Perception:

| Argument | Default | Description |
|----------|---------|-------------|
| `soft_objects_model_type` | `yolox_soft_objects` | Soft-objects detection model type |
| `soft_objects_video_device` | `/dev/video0` | Video device for the soft-objects detection camera |
| `soft_objects_camera_debug_fps` | `10.0` | Foxglove debug throttle rate for `/soft_objects_camera/image_raw_debug` |

Force-threshold setter:

| Argument | Default | Description |
|----------|---------|-------------|
| `force_threshold_config` | `config/hand/object_force_thresholds.yaml` (in this package's share dir) | YAML file with per-object force-threshold presets |

Hand + glove bringup (passed through to `inspire_rh56e2_hand_ssc_glove.launch.py`):

| Argument | Default | Description |
|----------|---------|-------------|
| `use_mock_hardware` | `true` | Shared mock-hardware default for hand and glove |
| `hand_use_mock_hardware` | _(empty)_ | Per-component override for the hand |
| `glove_use_mock_hardware` | `true` | Glove is unused by this demo and defaults to mock |
| `hand_side` | `left` | `left` or `right` |
| `hand_serial_port` | `/dev/ttyUSB0` | Serial port for the Inspire RH56E2 hand |
| `glove_transport` | `spi` | SSC glove backend: `serial` or `spi` |
| `glove_calibration_file` | `config/hand/rh56e2_tactile_glove_cali.default.yaml` (in this package's share dir) | YAML with SSC glove calibration entries |
| `run_foxglove_bridge_on_target` | `true` | Start `foxglove_bridge` on the target; set `false` when running the bridge on another PC |
| `foxglove_bridge_port` | `8765` | WebSocket port used by the target bridge |
| `foxglove_best_effort_qos_topic_whitelist` | `[".*image_raw.*"]` | Regex list for Foxglove BEST_EFFORT subscriptions |

### `human_touch_gestures_demo.launch.py`

Gesture detector:

| Argument | Default | Description |
|----------|---------|-------------|
| `gesture_config_file` | `human_touch_gestures/config/gesture_definitions.yaml` (in that package's share dir) | YAML overrides for per-rule `enabled`/`dwell_seconds`. |
| `event_topic` | `/tactile_gestures/event` | Output topic for `human_touch_gestures/GestureEvent` messages. |
| `feedback_enabled` | `true` | Enable hand-motion feedback for detected gestures; set `false` to keep gesture detection active without moving the hand. |

Hand + glove bringup (passed through to `inspire_rh56e2_hand_ssc_glove.launch.py`):

| Argument | Default | Description |
|----------|---------|-------------|
| `use_mock_hardware` | `true` | Shared mock-hardware default for hand and glove |
| `hand_use_mock_hardware` | `true` | Per-component override for the RH56E2 hand; set `false` for the real hand |
| `glove_use_mock_hardware` | `false` | Per-component override for the SSC tactile glove; set `true` for the fake glove |
| `hand_side` | `left` | `left` or `right` |
| `hand_serial_port` | `/dev/ttyUSB0` | Serial port for the Inspire RH56E2 hand |
| `glove_transport` | `spi` | SSC glove backend: `serial` or `spi` |
| `glove_calibration_file` | `config/hand/rh56e2_tactile_glove_cali.default.yaml` (in this package's share dir) | YAML with SSC glove calibration entries |
| `run_foxglove_bridge_on_target` | `true` | Start `foxglove_bridge` on the target; set `false` when running the bridge on another PC |
| `foxglove_bridge_port` | `8765` | WebSocket port used by the target bridge |
| `foxglove_best_effort_qos_topic_whitelist` | `[".*image_raw.*"]` | Regex list for Foxglove BEST_EFFORT subscriptions |

## Foxglove visualization

The demos start `foxglove_bridge` on the target by default as a direct node on
port 8765. Connect Foxglove Studio to `ws://<target-ip>:8765` after launching,
or pass `run_foxglove_bridge_on_target:=false` if an external PC will run the
bridge instead.

Foxglove image subscriptions are configured for BEST_EFFORT QoS. By default,
Foxglove applies BEST_EFFORT to any topic matching `.*image_raw.*`; override
`foxglove_best_effort_qos_topic_whitelist` with a Python/JSON string list if a
demo uses different image topic names. Camera publishers, AI image
subscriptions, and lightweight throttle input/output QoS are configured for
BEST_EFFORT in these demos. The shipped layouts subscribe to the throttled
`_debug` image topics; subscribing Foxglove panels to full-rate raw camera
topics will increase target CPU load.

### Performance mode: external bridge

For lower target CPU load during demos, keep AI and camera nodes on the target
but run `foxglove_bridge` on another Ubuntu PC. Launch the demo on the target
with the bridge disabled and keep the Foxglove debug image topics throttled:

```bash
ros2 launch rzv_demo_dexhand_w_sensors dual_camera_dual_model_demo.launch.py \
  hand_video_device:=/dev/video0 \
  soft_objects_video_device:=/dev/video2 \
  run_foxglove_bridge_on_target:=false \
  hand_camera_debug_fps:=10.0 \
  soft_objects_camera_debug_fps:=10.0
```

On the external PC, source a ROS 2 environment that can discover the target
ROS graph, then start the bridge as a direct node:

```bash
ros2 run foxglove_bridge foxglove_bridge --ros-args \
  -p port:=8765 \
  -p capabilities:='["connectionGraph","assets"]' \
  -p best_effort_qos_topic_whitelist:='[".*image_raw.*"]' \
  -p min_qos_depth:=1 \
  -p max_qos_depth:=1
```

Connect Foxglove Studio to `ws://<external-pc-ip>:8765`. The target still
publishes `/hand_camera/image_raw_debug` and
`/soft_objects_camera/image_raw_debug`; lowering `hand_camera_debug_fps` and
`soft_objects_camera_debug_fps` reduces debug-viewing load without changing the
640x480 color streams used by AI perception.

### Layouts and companion extension

This package ships its own demo-specific layouts and a copy of the companion
extension under `config/foxglove/`:

| File | Purpose |
|---|---|
| `integrated_demo.json` | Layout for the integrated demo (dual cameras, landmarks, soft-object boxes, gesture events, hand console, tactile pads). |
| `integrated_demo_gst.json` | Layout for the GST accelerated integrated demo variant using compressed video topics. |
| `dual_cam_dual_model.json` | Layout for the dual-camera AI demo (hand landmarks + soft-object detection + inference timing). |
| `hand_landmark_gripper_teleop.json` | Layout for the hand-landmark gripper teleop demo (camera + landmarks overlay + Hand Console / Tactile Pads). |
| `renesasuxsst.foxglove-dexhand-panels-1.0.0.foxe` | Companion Foxglove extension. |

### One-time: install the extension

1. Open Foxglove Studio (Desktop).
2. *Settings → Extensions → Install from file…*
3. Pick `config/foxglove/renesasuxsst.foxglove-dexhand-panels-1.0.0.foxe`.
4. Restart Foxglove Studio (or reload the panel registry).

The extension registers two panels (*Dexterous Hand Console*, *Dexterous Hand Tactile
Pads*) and two message converters that turn `/dynamic_joint_states` and the
tactile broadcaster's `names`/`values` pair into name-keyed topics
`/inspire_hand/joints` and `/tactile_glove/pads`.

### Per-session: load the layout

1. Launch the demo (see [Usage](#usage)). It auto-starts `foxglove_bridge` on
   port 8765.
2. In Foxglove Studio, *Open connection… → Foxglove WebSocket →
   `ws://<host>:8765`*.
3. *Layout → Import from file…* and pick the layout matching the demo:
   - `config/foxglove/integrated_demo.json` for the integrated demo
   - `config/foxglove/integrated_demo_gst.json` for the GST integrated demo variant
   - `config/foxglove/dual_cam_dual_model.json` for the dual-camera demo
   - `config/foxglove/hand_landmark_gripper_teleop.json` for the teleop demo

For best contrast in the custom panels, use Foxglove in **Dark** appearance mode.
