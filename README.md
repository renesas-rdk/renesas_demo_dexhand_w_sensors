# RZ/V Demo DexHand with Sensors

This package provides a dual-camera AI perception demo on Renesas RZ/V platforms. It combines hand landmark estimation and YOLOX soft object detection running concurrently via a shared DRP-AI scheduler.

## Overview

The demo launches:
- **Hand landmark estimation** — detects hand pose from a dedicated camera
- **Soft objects detection** — detects deformable objects from a second camera using YOLOX
- **Foxglove visualization** — bounding boxes, hand landmarks, inference timing overlay, and Foxglove bridge

Both AI nodes run as composable components in a single `component_container_mt` process, sharing the DRP scheduler singleton.

The soft objects camera is software-throttled to 2 Hz via `topic_tools throttle` to reduce DRP-AI contention with the higher-priority hand tracking pipeline.

## Dependencies

| Package | Description |
|---------|-------------|
| `rzv_pose_estimation` | Hand landmark estimation (composable component) |
| `rzv_soft_objects_detection` | YOLOX soft objects detection (composable component) |
| `v4l2_camera` | USB camera driver |
| `topic_tools` | Software throttle for soft objects camera (2 Hz) |
| `foxglove_keypoint_publisher` | Keypoint and bounding box visualization |
| `foxglove_bridge` | WebSocket bridge for Foxglove Studio |

## Usage

### Run the demo

```bash
ros2 launch rzv_demo_dexhand_w_sensors dexhand_dual_camera_dual_model_demo.launch.py \
  hand_video_device:=/dev/video0 \
  soft_objects_video_device:=/dev/video2
```

## Launch Arguments

### `dexhand_dual_camera_dual_model_demo.launch.py`

| Argument | Default | Description |
|----------|---------|-------------|
| `landmark_model_type` | `mediapipe_hand_landmark` | Hand landmark model type |
| `hand_video_device` | `/dev/video0` | Video device for hand landmark camera |
| `soft_objects_video_device` | `/dev/video2` | Video device for soft objects detection camera |
| `soft_objects_model_type` | `yolox_soft_objects` | Soft objects detection model type |
