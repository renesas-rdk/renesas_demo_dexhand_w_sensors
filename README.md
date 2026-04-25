# RZ/V Demo DexHand with Sensors

This package provides launch files for demonstrating dexterous hand control on Renesas RZ/V platforms. It combines hand landmark estimation and YOLOX soft object detection running concurrently via a shared DRP-AI scheduler.

## Overview

The demo launches:
- **Hand landmark estimation** — detects hand pose from a dedicated camera and drives the dexterous hand
- **Soft objects detection** — detects deformable objects from a second camera using YOLOX
- **Hand landmark interpreter** — translates detected hand landmarks into joint commands for the Inspire RH56E2 hand
- **Foxglove visualization** — bounding boxes, hand landmarks, inference timing overlay, and Foxglove bridge

Both AI nodes run as composable components in a single `component_container_mt` process, sharing the DRP scheduler singleton.

The soft objects camera is software-throttled to 2 Hz via `topic_tools throttle` to reduce DRP-AI contention with the higher-priority hand tracking pipeline.

## Dependencies

| Package | Description |
|---------|-------------|
| `rzv_pose_estimation` | Hand landmark estimation (composable component) |
| `rzv_soft_objects_detection` | YOLOX soft objects detection (composable component) |
| `arm_hand_control` | Hand landmark interpreter for joint command generation |
| `inspire_rh56e2_hand_bringup` | Robot bringup (ros2_control, URDF, controllers) |
| `v4l2_camera` | USB camera driver |
| `topic_tools` | Software throttle for soft objects camera (2 Hz) |
| `foxglove_keypoint_publisher` | Keypoint and bounding box visualization |
| `foxglove_bridge` | WebSocket bridge for Foxglove Studio |

## Usage

### Virtual hand (mock hardware)

```bash
ros2 launch rzv_demo_dexhand_w_sensors demo_dexhand_w_sensors.launch.py use_mock_hardware:=true
```

### Physical hand

```bash
ros2 launch rzv_demo_dexhand_w_sensors demo_dexhand_w_sensors.launch.py \
  use_mock_hardware:=false \
  serial_port:=/dev/ttyUSB0 \
  hand_video_device:=/dev/video0 \
  soft_objects_video_device:=/dev/video2
```

## Launch Arguments

### `demo_dexhand_w_sensors.launch.py`

| Argument | Default | Description |
|----------|---------|-------------|
| `use_mock_hardware` | `true` | Use mock hardware for testing |
| `hand_side` | `left` | Hand side (`left` or `right`) |
| `hand_speed` | `1000` | Target motor speed (0–1000) |
| `serial_port` | `/dev/ttyUSB0` | Serial port for hand hardware |
| `landmark_model_type` | `mediapipe_hand_landmark` | Hand landmark model type |
| `hand_video_device` | `/dev/video0` | Video device for hand landmark camera |
| `soft_objects_video_device` | `/dev/video2` | Video device for soft objects detection camera |
| `soft_objects_model_type` | `yolox_soft_objects` | Soft objects detection model type |
