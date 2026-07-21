// ********************************************************************************************************************
// Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
//
// The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
// and/or its licensors ("Renesas") and subject to statutory and contractual protections.
// ********************************************************************************************************************

// Object-aware gripper-mapping setter for the Inspire RH56E2 dexterous hand.
//
// Subscribes to YOLOX soft-object detections published as a
// geometry_msgs::msg::PoseArray (each detection is encoded across 8 poses by
// renesas_model_utils::UtilsROS::encode_bounding_box_to_poses), looks up a per-class
// gripper-mapping YAML filename in a YAML-loaded parameter set, and
// publishes the filename as a std_msgs::msg::String on the
// `gripper_mapping_request` topic so that `hand_gripper_action_adapter` (in
// dexhand_utils) can hot-reload its joint-mapping table.
//
// To avoid hammering the adapter with redundant reloads the node only
// publishes when the resolved filename differs from the last published one
// ("last-filename memory" dedup). This is keyed on the filename string
// rather than the class name so that classes mapping to the same gesture
// (e.g. pp_cup and carrot both 3finger) don't republish identical files.

#include <geometry_msgs/msg/pose_array.hpp>
#include <map>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <renesas_model_utils_ros2/model_utils.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>

namespace renesas_demo_dexhand_w_sensors
{

class ObjectGripperMappingSetter : public rclcpp::Node
{
public:
  explicit ObjectGripperMappingSetter(const rclcpp::NodeOptions & options)
  : rclcpp::Node("object_gripper_mapping_setter", options)
  {
    // ---- Parameters ----------------------------------------------------
    min_confidence_ = this->declare_parameter<double>("min_confidence", 0.4);
    apply_default_on_startup_ = this->declare_parameter<bool>("apply_default_on_startup", true);

    // Per-object gripper-mapping presets: parameter prefix
    // "object_gripper_mappings.<class>" (string, dexhand_utils config filename).
    // The reserved class name "default" is hoisted into default_mapping_file_.
    load_object_gripper_mappings();

    // ---- Pub / Sub -----------------------------------------------------
    // Topics use generic names ("detections" and "gripper_mapping_request")
    // and are intended to be remapped at launch time to concrete topics
    // (e.g. /soft_objects_detection/bounding_box and
    // /inspire_rh56e2_hand_gripper/mapping_request).
    //
    // transient_local so the adapter can latch the latest mapping even if
    // it joins after we publish (one-shot publishes per class change).
    auto cmd_qos = rclcpp::QoS(1).transient_local().reliable();
    mapping_pub_ =
      this->create_publisher<std_msgs::msg::String>("gripper_mapping_request", cmd_qos);

    auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    detection_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
      "detections", sub_qos,
      std::bind(&ObjectGripperMappingSetter::on_detections, this, std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "object_gripper_mapping_setter ready: detections='%s' mapping='%s' presets=%zu default='%s'",
      detection_sub_->get_topic_name(), mapping_pub_->get_topic_name(),
      object_gripper_mappings_.size(), default_mapping_file_.c_str());

    if (apply_default_on_startup_ && !default_mapping_file_.empty()) {
      publish_mapping(default_mapping_file_, "<default>");
    }
  }

private:
  // ---------------------------------------------------------------------
  // Parameter loading helper
  // ---------------------------------------------------------------------

  // Discover all `object_gripper_mappings.<class>` overrides supplied via
  // YAML and build a class -> filename map. The reserved key "default" is
  // stored separately for use at startup and as a fallback for unknown
  // classes.
  void load_object_gripper_mappings()
  {
    const auto & overrides = this->get_node_parameters_interface()->get_parameter_overrides();
    const std::string prefix = "object_gripper_mappings.";

    for (const auto & [name, value] : overrides) {
      if (name.rfind(prefix, 0) != 0) {
        continue;
      }
      if (value.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
        continue;
      }
      const std::string class_name = name.substr(prefix.size());
      const std::string filename = value.get<std::string>();
      if (class_name == "default") {
        default_mapping_file_ = filename;
      } else {
        object_gripper_mappings_.emplace(class_name, filename);
      }
    }
  }

  // ---------------------------------------------------------------------
  // Detection callback
  // ---------------------------------------------------------------------

  void on_detections(const geometry_msgs::msg::PoseArray::ConstSharedPtr msg)
  {
    const auto detections = renesas_model_utils::UtilsROS::decode_detections_from_poses(*msg);
    RCLCPP_INFO_ONCE(
      this->get_logger(), "First detection message received (%zu poses, %zu detections decoded).",
      msg->poses.size(), detections.size());
    if (detections.empty()) {
      // Keep the last applied mapping; do not reset last_published_filename_.
      return;
    }

    // Pick the highest-confidence detection above min_confidence_.
    const renesas_model_utils::DetectionMeta * best = nullptr;
    for (const auto & d : detections) {
      if (d.confidence < static_cast<float>(min_confidence_)) {
        continue;
      }
      if (best == nullptr || d.confidence > best->confidence) {
        best = &d;
      }
    }
    if (best == nullptr || best->class_name.empty()) {
      return;
    }

    const auto it = object_gripper_mappings_.find(best->class_name);
    std::string filename;
    if (it != object_gripper_mappings_.end()) {
      filename = it->second;
    } else if (!default_mapping_file_.empty()) {
      RCLCPP_INFO(
        this->get_logger(), "Class '%s' has no gripper-mapping preset; using default '%s'.",
        best->class_name.c_str(), default_mapping_file_.c_str());
      filename = default_mapping_file_;
    } else {
      RCLCPP_WARN_ONCE(
        this->get_logger(),
        "Class '%s' has no gripper-mapping preset and no default is configured; skipping.",
        best->class_name.c_str());
      return;
    }

    publish_mapping(filename, best->class_name);
  }

  void publish_mapping(const std::string & filename, const std::string & label)
  {
    if (filename == last_published_filename_) {
      RCLCPP_DEBUG(
        this->get_logger(), "Skipping repeat mapping '%s' (label='%s')", filename.c_str(),
        label.c_str());
      return;
    }

    std_msgs::msg::String msg;
    msg.data = filename;
    mapping_pub_->publish(msg);
    last_published_filename_ = filename;

    RCLCPP_INFO(
      this->get_logger(), "Applied gripper mapping for '%s': %s", label.c_str(), filename.c_str());
  }

  // ---- State ---------------------------------------------------------
  double min_confidence_ = 0.4;
  bool apply_default_on_startup_ = true;

  std::string default_mapping_file_;
  std::map<std::string, std::string> object_gripper_mappings_;
  std::string last_published_filename_;

  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr detection_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mapping_pub_;
};

}  // namespace renesas_demo_dexhand_w_sensors

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node =
    std::make_shared<renesas_demo_dexhand_w_sensors::ObjectGripperMappingSetter>(rclcpp::NodeOptions{});
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
