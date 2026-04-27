# RZ/V Demo DexHand with Sensors

Launch files for dexterous-hand demos on Renesas RZ/V2H RDK platforms. The package
ties together DRP-AI perception (hand landmarks, soft-object detection), the
Inspire RH56E2 hand bringup, the SSC tactile glove, and Foxglove visualization
into reproducible top-level launch files.

## Demos

| Launch file | Purpose |
|---|---|
| `dual_camera_dual_model_demo.launch.py` | Dual-camera AI perception: hand landmark estimation + YOLOX soft-object detection running concurrently as composable nodes on a shared DRP-AI scheduler. |
| `hand_landmark_gripper_teleop_demo.launch.py` | Hand-landmark teleoperation: USB camera -> hand landmark estimation -> pinch retargeter -> RH56E2 hand (with SSC tactile glove). |

## Dependencies

| Package | Used by |
|---|---|
| `rzv_pose_estimation` | both demos |
| `rzv_soft_objects_detection` | dual-camera demo |
| `v4l2_camera` | both demos |
| `topic_tools` | dual-camera demo (2 Hz throttle) |
| `foxglove_keypoint_publisher` | both demos |
| `foxglove_bridge` | both demos |
| `arm_hand_control` | teleop demo (gripper retargeter) |
| `inspire_rh56e2_hand_ssc_glove_bringup` | teleop demo (hand + glove + gripper-action adapter) |

## Usage

### Dual-camera AI demo

```bash
ros2 launch rzv_demo_dexhand_w_sensors dual_camera_dual_model_demo.launch.py \
  hand_video_device:=/dev/video0 \
  soft_objects_video_device:=/dev/video2
```

Both AI nodes run inside a single `component_container_mt` and share the
DRP-AI scheduler singleton. The soft-objects camera is software-throttled to
2 Hz via `topic_tools throttle` to reduce DRP-AI contention with the
higher-priority hand-tracking pipeline.

### Hand-landmark gripper teleop demo

```bash
ros2 launch rzv_demo_dexhand_w_sensors hand_landmark_gripper_teleop_demo.launch.py \
  hand_video_device:=/dev/video0 \
  use_mock_hardware:=false \
  hand_serial_port:=/dev/ttyUSB0 \
  glove_serial_port:=/dev/ttyUSB1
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

## Launch arguments

### `dual_camera_dual_model_demo.launch.py`

| Argument | Default | Description |
|----------|---------|-------------|
| `landmark_model_type` | `mediapipe_hand_landmark` | Hand landmark model type |
| `hand_video_device` | `/dev/video0` | Video device for hand landmark camera |
| `soft_objects_video_device` | `/dev/video2` | Video device for soft objects detection camera |
| `soft_objects_model_type` | `yolox_soft_objects` | Soft objects detection model type |

### `hand_landmark_gripper_teleop_demo.launch.py`

Perception:

| Argument | Default | Description |
|----------|---------|-------------|
| `landmark_model_type` | `mediapipe_hand_landmark` | Hand landmark model type |
| `hand_video_device` | `/dev/video0` | Video device for the hand-landmark camera |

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
| `glove_serial_port` | `/dev/ttyUSB1` | Serial port for the SSC tactile glove |
| `gripper_mapping` | `rh56e2_gripper_joint_mapping_3finger.yaml` | Gripper-to-joint mapping YAML in `dexhand_utils/config` |

## Foxglove visualization

Both demos start `foxglove_bridge` (single instance, port 8765) for live
visualization. Connect Foxglove Studio to `ws://<host>:8765` after launching.

### Layouts and companion extension

This package ships its own demo-specific layouts and a copy of the companion
extension under `config/foxglove/`:

| File | Purpose |
|---|---|
| `dual_cam_dual_model.json` | Layout for the dual-camera AI demo (hand landmarks + soft-object detection + inference timing). |
| `hand_landmark_gripper_teleop.json` | Layout for the hand-landmark gripper teleop demo (camera + landmarks overlay + Hand Console / Tactile Pads). |
| `renesasuxsst.foxglove-inspire-hand-panels-1.0.0.foxe` | Companion Foxglove extension. |

### One-time: install the extension

1. Open Foxglove Studio (Desktop).
2. *Settings → Extensions → Install from file…*
3. Pick `config/foxglove/renesasuxsst.foxglove-inspire-hand-panels-1.0.0.foxe`.
4. Restart Foxglove Studio (or reload the panel registry).

The extension registers two panels (*Inspire Hand Console*, *Inspire Tactile
Pads*) and two message converters that turn `/dynamic_joint_states` and the
tactile broadcaster's `names`/`values` pair into name-keyed topics
`/inspire_hand/joints` and `/tactile_glove/pads`.

### Per-session: load the layout

1. Launch the demo (see [Usage](#usage)). It auto-starts `foxglove_bridge` on
   port 8765.
2. In Foxglove Studio, *Open connection… → Foxglove WebSocket →
   `ws://<host>:8765`*.
3. *Layout → Import from file…* and pick the layout matching the demo:
   - `config/foxglove/dual_cam_dual_model.json` for the dual-camera demo
   - `config/foxglove/hand_landmark_gripper_teleop.json` for the teleop demo

For best contrast in the custom panels, use Foxglove in **Dark** appearance mode.
