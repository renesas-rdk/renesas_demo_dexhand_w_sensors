// ********************************************************************************************************************
// Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
//
// The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
// and/or its licensors ("Renesas") and subject to statutory and contractual protections.
// ********************************************************************************************************************
#include "renesas_demo_dexhand_w_sensors/dexhand_tri_cascade_node.hpp"

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rcar_mediapipe_hand/mediapipe_hand_landmark_model.hpp"

namespace renesas_demo_dexhand_w_sensors
{

DexhandTriCascade::DexhandTriCascade() : rclcpp::Node("dexhand_tri_cascade")
{
  cascade_model_type_ = declare_parameter<std::string>("cascade_model_type", "dexhand_tri_cascade");

  const double confidence_param = declare_parameter<double>("confidence_threshold", 0.4);
  const double iou_param = declare_parameter<double>("iou_threshold", 0.45);
  const double presence_param = declare_parameter<double>("presence_threshold", 0.5);
  const int processing_queue_size =
    static_cast<int>(declare_parameter<int>("processing_queue_size", 1));
  const int landmark_queue_depth_param =
    static_cast<int>(declare_parameter<int>("landmark_queue_depth", 8));
  smoothing_enabled_ = declare_parameter<bool>("smoothing_enabled", true);
  smoothing_factor_ = declare_parameter<double>("smoothing_factor", 0.7);

  // Lane 2 has its own class list and thresholds; the shared config's
  // class_names belongs to the hand lane.
  soft_object_class_names_ = declare_parameter<std::vector<std::string>>(
    "soft_object_class_names",
    std::vector<std::string>{"carrot", "coke", "egg", "pp_cup", "sponge"});
  soft_object_confidence_threshold_ =
    static_cast<float>(declare_parameter<double>("soft_object_confidence_threshold", 0.4));
  soft_object_iou_threshold_ =
    static_cast<float>(declare_parameter<double>("soft_object_iou_threshold", 0.45));

  cfg_ = renesas_model_utils::load_v4h_model_config(
    "renesas_demo_dexhand_w_sensors", cascade_model_type_);
  if (cfg_.exec_config.empty()) {
    RCLCPP_FATAL(
      get_logger(), "cascade_model_type='%s' has no exec_config in models_config.yaml",
      cascade_model_type_.c_str());
    throw std::runtime_error("missing cascade exec_config");
  }

  cfg_.confidence_threshold = static_cast<float>(confidence_param);
  cfg_.iou_threshold = static_cast<float>(iou_param);
  presence_threshold_ = static_cast<float>(presence_param);
  landmark_queue_depth_ =
    landmark_queue_depth_param > 0 ? static_cast<std::size_t>(landmark_queue_depth_param) : 8u;

  const std::size_t hand_depth =
    processing_queue_size > 0 ? static_cast<std::size_t>(processing_queue_size) : 1u;

  hand_frame_source_ = std::make_shared<rcar_model::TaggedFrameSource<HandTag>>();
  hand_frame_source_->set_max_depth(hand_depth);

  landmark_frame_source_ = std::make_shared<rcar_model::TaggedFrameSource<LandmarkTag>>();
  landmark_frame_source_->set_max_depth(landmark_queue_depth_);

  soft_object_frame_source_ = std::make_shared<rcar_model::TaggedFrameSource<SoftObjectTag>>();
  soft_object_frame_source_->set_max_depth(hand_depth);

  rclcpp::QoS img_qos{rclcpp::KeepLast(hand_depth)};
  img_qos.reliable().durability_volatile();
  hand_image_sub_ = create_subscription<sensor_msgs::msg::Image>(
    "hand_image_raw", img_qos,
    std::bind(&DexhandTriCascade::on_hand_image, this, std::placeholders::_1));
  soft_object_image_sub_ = create_subscription<sensor_msgs::msg::Image>(
    "soft_object_image_raw", img_qos,
    std::bind(&DexhandTriCascade::on_soft_object_image, this, std::placeholders::_1));

  hand_bbox_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("hand_bounding_box", 10);
  keypoint_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("hand_landmarks", 10);
  soft_object_bbox_pub_ =
    create_publisher<geometry_msgs::msg::PoseArray>("soft_object_bounding_box", 10);

  rclcpp::QoS timing_qos{rclcpp::KeepLast(1)};
  timing_qos.best_effort().durability_volatile();
  timing_pub_hand_ =
    create_publisher<diagnostic_msgs::msg::DiagnosticStatus>("inference_timing_hand", timing_qos);
  timing_pub_landmark_ = create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
    "inference_timing_landmark", timing_qos);
  timing_pub_soft_object_ = create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
    "inference_timing_soft_object", timing_qos);

  start_graph();
}

DexhandTriCascade::~DexhandTriCascade()
{
  if (hand_frame_source_) hand_frame_source_->stop();
  if (landmark_frame_source_) landmark_frame_source_->stop();
  if (soft_object_frame_source_) soft_object_frame_source_->stop();
  graph_.reset();  // joins runner thread
}

void DexhandTriCascade::start_graph()
{
  rcar_model::GraphSession session;

  const auto hand_classes = cfg_.class_names;
  const float hand_conf_t = cfg_.confidence_threshold;
  const float hand_iou_t = cfg_.iou_threshold;
  const float presence_t = presence_threshold_;
  const bool bgr_input = (cfg_.input_order == "bgr");
  const auto soft_classes = soft_object_class_names_;
  const float soft_conf_t = soft_object_confidence_threshold_;
  const float soft_iou_t = soft_object_iou_threshold_;

  // Dispatch on the stage name declared in the exec_config.
  session.make_model =
    [hand_classes, hand_conf_t, hand_iou_t, presence_t, bgr_input, soft_classes, soft_conf_t,
     soft_iou_t](const std::string & name) -> std::unique_ptr<rcar_model::BaseModel> {
    if (name == "yolox_hand") {
      auto m = std::make_unique<rcar_yolox::YoloxModel>();
      m->set_class_names(hand_classes);
      m->set_confidence_threshold(hand_conf_t);
      m->set_iou_threshold(hand_iou_t);
      m->set_bgr_input(bgr_input);
      return m;
    }
    if (name == "mediapipe_landmark") {
      auto m = std::make_unique<rcar_mediapipe_hand::MediapipeDspModel>();
      m->set_presence_threshold(presence_t);
      m->set_bgr_input(bgr_input);
      return m;
    }
    if (name == "yolox_soft") {
      auto m = std::make_unique<rcar_yolox::YoloxModel>();
      m->set_class_names(soft_classes);
      m->set_confidence_threshold(soft_conf_t);
      m->set_iou_threshold(soft_iou_t);
      m->set_bgr_input(bgr_input);
      return m;
    }
    return nullptr;
  };

  // Each input port maps to its own FrameSource.
  auto hand_src = hand_frame_source_;
  auto landmark_src = landmark_frame_source_;
  auto soft_src = soft_object_frame_source_;
  session.make_input =
    [hand_src, landmark_src,
     soft_src](const std::string & input_name) -> std::shared_ptr<rcar_model::FrameSource> {
    if (input_name == "in0") return hand_src;
    if (input_name == "in1") return landmark_src;
    if (input_name == "in2") return soft_src;
    return nullptr;
  };

  session.on_result =
    [this](const std::string & model_name, std::unique_ptr<rcar_model::ModelResult> r) {
      if (model_name == "yolox_hand") {
        on_hand_result(std::move(r));
      } else if (model_name == "mediapipe_landmark") {
        on_landmark_result(std::move(r));
      } else if (model_name == "yolox_soft") {
        on_soft_object_result(std::move(r));
      }
    };

  graph_ = rcar_model::start_graph(cfg_.exec_config, std::move(session));
}

void DexhandTriCascade::on_hand_image(sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  cv::Mat frame = renesas_model_utils::UtilsROS::ros_image_to_bgr(msg);
  if (frame.empty()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000, "Unsupported hand image encoding: %s",
      msg->encoding.c_str());
    return;
  }

  // Clone: on_hand_result needs to crop from this frame after the ROS
  // message buffer is gone.
  cv::Mat snapshot = frame.clone();

  rcar_model::ModelInput input;
  input.image = snapshot;  // shallow ref shared with the tag below
  input.roi = cv::Rect(0, 0, input.image.cols, input.image.rows);

  HandTag tag;
  tag.source_image = std::move(snapshot);
  tag.header = msg->header;

  hand_frame_source_->push(std::move(input), std::move(tag));
}

void DexhandTriCascade::on_soft_object_image(sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  cv::Mat frame = renesas_model_utils::UtilsROS::ros_image_to_bgr(msg);
  if (frame.empty()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000, "Unsupported soft-object image encoding: %s",
      msg->encoding.c_str());
    return;
  }

  rcar_model::ModelInput input;
  input.image = frame.clone();
  input.roi = cv::Rect(0, 0, input.image.cols, input.image.rows);

  SoftObjectTag tag;
  tag.header = msg->header;

  soft_object_frame_source_->push(std::move(input), std::move(tag));
}

geometry_msgs::msg::PoseArray DexhandTriCascade::to_bbox_pose_array(
  const std::vector<rcar_yolox::YOLOXDetection> & dets, const std_msgs::msg::Header & header) const
{
  geometry_msgs::msg::PoseArray out;
  out.header = header;
  out.poses.reserve(dets.size() * 8);
  for (const auto & d : dets) {
    renesas_model_utils::UtilsROS::encode_bounding_box_to_poses(
      out, d.bbox, d.class_name, d.class_id, d.confidence);
  }
  return out;
}

void DexhandTriCascade::on_hand_result(std::unique_ptr<rcar_model::ModelResult> r)
{
  auto * yolox = dynamic_cast<rcar_yolox::YOLOXDetectionResult *>(r.get());
  if (!yolox) return;

  HandTag tag;
  const bool have_tag = hand_frame_source_->consume_in_flight_tag(&tag);

  auto stat = renesas_model_utils::UtilsROS::encode_inference_timing_diagnostic(
    "rcar_yolox_hand", yolox->preprocess_ms, yolox->inference_ms, yolox->postprocess_ms);
  if (stat) timing_pub_hand_->publish(*stat);

  // Warmup passes have no tag; publish timing only.
  if (!have_tag || tag.source_image.empty()) return;

  std_msgs::msg::Header header = tag.header;
  if (header.stamp.sec == 0 && header.stamp.nanosec == 0) {
    header.stamp = now();
  }

  std::vector<rcar_yolox::YOLOXDetection> valid;
  valid.reserve(yolox->detections.size());
  for (const auto & d : yolox->detections)
    if (d.is_valid) valid.push_back(d);
  if (!valid.empty())
    hand_bbox_pub_->publish(to_bbox_pose_array(valid, header));
  else
    prev_landmarks_.clear();  // hand lost - drop the smoothing anchor

  // Crop from the same frame the detector inferred on so the landmark lane
  // sees pixels consistent with the bbox.
  const cv::Mat & frame_snap = tag.source_image;
  const cv::Rect frame_rect{0, 0, frame_snap.cols, frame_snap.rows};
  // Only the largest hand goes to the landmark lane. The landmarks are smoothed and published
  // as a single stream, so feeding every detection blended the hands into each other.
  const auto largest = std::max_element(
    valid.begin(), valid.end(),
    [](const rcar_yolox::YOLOXDetection & a, const rcar_yolox::YOLOXDetection & b) {
      return a.bbox.area() < b.bbox.area();
    });
  if (largest == valid.end()) return;

  const cv::Rect bbox = largest->bbox & frame_rect;  // clamp to image bounds
  if (bbox.width < 8 || bbox.height < 8) return;

  rcar_model::ModelInput in;
  in.image = frame_snap(bbox).clone();  // own across queue boundary
  in.roi = cv::Rect(0, 0, in.image.cols, in.image.rows);

  // Tag travels with the crop through the lane queue, so a drop-oldest
  // discard cannot leave bbox/header behind to mispair with a later crop.
  LandmarkTag lm_tag;
  lm_tag.source_bbox = bbox;
  lm_tag.header = header;
  landmark_frame_source_->push(std::move(in), std::move(lm_tag));
}

void DexhandTriCascade::on_landmark_result(std::unique_ptr<rcar_model::ModelResult> r)
{
  auto * kp = dynamic_cast<rcar_model::KeyPointResult *>(r.get());
  if (!kp) return;

  LandmarkTag lm_tag;
  const bool have_tag = landmark_frame_source_->consume_in_flight_tag(&lm_tag);

  auto stat = renesas_model_utils::UtilsROS::encode_inference_timing_diagnostic(
    "rcar_mediapipe", kp->preprocess_ms, kp->inference_ms, kp->postprocess_ms);
  if (stat) timing_pub_landmark_->publish(*stat);

  // Warmup passes have no in-flight tag.
  if (!have_tag) return;

  if (kp->keypoints.empty()) {
    prev_landmarks_.clear();  // presence below threshold - reset smoothing
    return;
  }

  // Offset keypoints into source-frame space, then EMA-blend with the
  // previous frame.
  std::vector<rcar_model::KeyPoint> cur;
  cur.reserve(kp->keypoints.size());
  for (const auto & k : kp->keypoints) {
    rcar_model::KeyPoint sk = k;
    sk.x = k.x + static_cast<float>(lm_tag.source_bbox.x);
    sk.y = k.y + static_cast<float>(lm_tag.source_bbox.y);
    cur.push_back(sk);
  }

  // The largest hand can change from one frame to the next. When the wrist lands further away
  // than the size of its own box, it is another hand: start over instead of blending the two.
  if (prev_landmarks_.size() == cur.size() && !cur.empty()) {
    const float dx = cur.front().x - prev_landmarks_.front().x;
    const float dy = cur.front().y - prev_landmarks_.front().y;
    const float limit = static_cast<float>(
      std::max(lm_tag.source_bbox.width, lm_tag.source_bbox.height));
    if (dx * dx + dy * dy > limit * limit) {
      prev_landmarks_.clear();
    }
  }

  if (smoothing_enabled_ && prev_landmarks_.size() == cur.size()) {
    const float a = static_cast<float>(smoothing_factor_);
    for (std::size_t i = 0; i < cur.size(); ++i) {
      cur[i].x = a * prev_landmarks_[i].x + (1.0f - a) * cur[i].x;
      cur[i].y = a * prev_landmarks_[i].y + (1.0f - a) * cur[i].y;
    }
  }
  prev_landmarks_ = cur;

  geometry_msgs::msg::PoseArray msg;
  msg.header = lm_tag.header;
  msg.poses.reserve(cur.size());
  for (const auto & k : cur) {
    geometry_msgs::msg::Pose p;
    p.position.x = static_cast<double>(k.x);
    p.position.y = static_cast<double>(k.y);
    p.position.z = 0.0;
    p.orientation.w = 1.0;
    msg.poses.push_back(p);
  }
  keypoint_pub_->publish(msg);
}

void DexhandTriCascade::on_soft_object_result(std::unique_ptr<rcar_model::ModelResult> r)
{
  auto * yolox = dynamic_cast<rcar_yolox::YOLOXDetectionResult *>(r.get());
  if (!yolox) return;

  SoftObjectTag tag;
  const bool have_tag = soft_object_frame_source_->consume_in_flight_tag(&tag);

  auto stat = renesas_model_utils::UtilsROS::encode_inference_timing_diagnostic(
    "rcar_yolox_soft", yolox->preprocess_ms, yolox->inference_ms, yolox->postprocess_ms);
  if (stat) timing_pub_soft_object_->publish(*stat);

  if (!have_tag) return;

  std_msgs::msg::Header header = tag.header;
  if (header.stamp.sec == 0 && header.stamp.nanosec == 0) {
    header.stamp = now();
  }

  std::vector<rcar_yolox::YOLOXDetection> valid;
  valid.reserve(yolox->detections.size());
  for (const auto & d : yolox->detections)
    if (d.is_valid) valid.push_back(d);

  // Publish even when empty so downstream can tell "no detections" from a
  // stalled lane.
  soft_object_bbox_pub_->publish(to_bbox_pose_array(valid, header));
}

}  // namespace renesas_demo_dexhand_w_sensors

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<renesas_demo_dexhand_w_sensors::DexhandTriCascade>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
