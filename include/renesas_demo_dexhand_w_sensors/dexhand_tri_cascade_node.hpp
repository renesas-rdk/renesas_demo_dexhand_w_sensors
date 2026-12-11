// ********************************************************************************************************************
// Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
//
// The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
// and/or its licensors ("Renesas") and subject to statutory and contractual protections.
// ********************************************************************************************************************
#pragma once

#include <chrono>
#include <cstddef>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <memory>
#include <mutex>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <string>
#include <vector>

#include "rcar_model/frame_source.hpp"
#include "rcar_model/graph_runner.hpp"
#include "rcar_model/model_input.hpp"
#include "rcar_model/model_result.hpp"
#include "rcar_yolox/yolox_model.hpp"
#include "renesas_model_utils_ros2/model_utils.hpp"

namespace renesas_demo_dexhand_w_sensors
{

// Hand-detection lane: keeps the source frame so on_hand_result crops from
// the exact image the detector ran on.
struct HandTag
{
  cv::Mat source_image;
  std_msgs::msg::Header header;
};

// Landmark lane: each crop carries its source-frame bbox + header so
// on_landmark_result can offset keypoints into source-frame space.
struct LandmarkTag
{
  cv::Rect source_bbox;
  std_msgs::msg::Header header;
  // Set when the input is a rotated square patch instead of an axis-aligned crop: keypoints are
  // then mapped back to the source frame with patch_to_image instead of the bbox offset.
  bool rotated{false};
  cv::Matx23f patch_to_image;
  // The patch came from following the hand's previous landmarks, not from a detection.
  bool tracked{false};
  cv::Size frame_size;
};

// Square region of the camera image that is cropped, rotated and handed to the landmark model.
struct HandRoi
{
  cv::Point2f center;  // image pixels
  float side{0.0f};    // image pixels
  cv::Point2f up{0.0f, -1.0f};  // unit vector: image direction that becomes "up" in the crop
};

// Soft-object lane: only the header is needed - no downstream crop.
struct SoftObjectTag
{
  std_msgs::msg::Header header;
};

// Three-model graph for the dexhand demo, in one ROS 2 node.
//
// Lanes (all inside a single exec_config, one GraphHandle):
//   lane 0 - in0 -> yolox_hand         (hand detector)
//   lane 1 - in1 -> mediapipe_landmark (hand landmarks)
//   lane 2 - in2 -> yolox_soft         (soft-object detector)
//
// Lanes 0 and 1 form the hand-landmark cascade (detector feeds crops to the
// landmark model); lane 2 is independent and driven by its own camera.
class DexhandTriCascade : public rclcpp::Node
{
public:
  DexhandTriCascade();
  ~DexhandTriCascade() override;

private:
  void start_graph();
  void on_hand_image(sensor_msgs::msg::Image::ConstSharedPtr msg);
  void on_soft_object_image(sensor_msgs::msg::Image::ConstSharedPtr msg);
  void on_hand_result(std::unique_ptr<rcar_model::ModelResult> r);
  void on_landmark_result(std::unique_ptr<rcar_model::ModelResult> r);
  void on_soft_object_result(std::unique_ptr<rcar_model::ModelResult> r);

  // Crop the rotated square `roi` out of `frame` and queue it for the landmark model.
  bool push_roi_patch(
    const cv::Mat & frame, const HandRoi & roi, const std_msgs::msg::Header & header,
    bool tracked);

  geometry_msgs::msg::PoseArray to_bbox_pose_array(
    const std::vector<rcar_yolox::YOLOXDetection> & dets,
    const std_msgs::msg::Header & header) const;

  // params
  std::string cascade_model_type_;
  float presence_threshold_{0.5f};
  std::size_t landmark_queue_depth_{8};
  std::vector<std::string> soft_object_class_names_;
  float soft_object_confidence_threshold_{0.4f};
  float soft_object_iou_threshold_{0.45f};

  // EMA smoothing of landmarks across consecutive frames, applied in
  // source-frame space after the bbox offset.
  bool smoothing_enabled_{true};
  double smoothing_factor_{0.7};
  std::vector<rcar_model::KeyPoint> prev_landmarks_;

  // Hand tracking: after a landmark result with the hand present, the next frame's landmark
  // crop is taken from where those landmarks were, as a square aligned with the hand, and the
  // hand detector only runs again once the hand is lost.
  bool roi_tracking_enabled_{false};
  // Size of the square around a detection, relative to the box's longer side, while acquiring.
  double bbox_expansion_scale_{1.0};
  std::string hand_class_;     // label for the box published while tracking
  std::mutex tracking_mutex_;  // image callback and graph result threads share the state below
  HandRoi tracked_roi_;
  bool tracked_roi_valid_{false};
  // One tracked patch at a time, so the landmark lane never falls behind the camera.
  bool tracking_in_flight_{false};
  std::chrono::steady_clock::time_point tracking_pushed_at_;
  // Crop orientation tried for the next detection; advances until the hand is recognised.
  unsigned int acquisition_attempt_{0};

  renesas_model_utils::V4HModelConfig cfg_;

  // ROS I/O
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr hand_image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr soft_object_image_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr hand_bbox_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr keypoint_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr soft_object_bbox_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr timing_pub_hand_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr timing_pub_landmark_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr timing_pub_soft_object_;

  std::shared_ptr<rcar_model::TaggedFrameSource<HandTag>> hand_frame_source_;
  std::shared_ptr<rcar_model::TaggedFrameSource<LandmarkTag>> landmark_frame_source_;
  std::shared_ptr<rcar_model::TaggedFrameSource<SoftObjectTag>> soft_object_frame_source_;
  std::unique_ptr<rcar_model::GraphHandle> graph_;
};

}  // namespace renesas_demo_dexhand_w_sensors
