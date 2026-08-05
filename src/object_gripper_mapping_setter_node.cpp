// ********************************************************************************************************************
// Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
//
// The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
// and/or its licensors ("Renesas") and subject to statutory and contractual protections.
// ********************************************************************************************************************

// Object-aware grasp-profile setter for the Inspire RH56E2 dexterous hand.
//
// Subscribes to YOLOX soft-object detections published as a
// geometry_msgs::msg::PoseArray (each detection is encoded across 8 poses by
// UtilsROS::encode_bounding_box_to_poses), looks up a per-class grasp-profile
// name in a YAML-loaded parameter set, and publishes the name as a
// std_msgs::msg::String on the `set_grasp_profile` topic so that
// `hand_gripper_action_adapter` (in dexhand_utils) switches to that profile.
//
// Profile names must exist under `profiles:` in the adapter's multi-profile
// mapping file (rh56e2_gripper_joint_mapping.yaml): full_hand, three_fingers,
// pinch. The adapter ignores unknown names.
//
// To avoid hammering the adapter with redundant switches the node only
// publishes when the resolved profile differs from the last published one
// ("last-profile memory" dedup). This is keyed on the profile name rather
// than the class name so that classes sharing a gesture (e.g. pp_cup and
// carrot, both three_fingers) don't republish identical requests.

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

    // Per-object grasp-profile presets: parameter prefix
    // "object_grasp_profiles.<class>" (string, profile name).
    // The reserved class name "default" is hoisted into default_profile_.
    load_object_grasp_profiles();

    // ---- Pub / Sub -----------------------------------------------------
    // "detections" is generic and remapped at launch time to the concrete
    // detection topic (e.g. /soft_objects_detection/bounding_box).
    // "set_grasp_profile" matches the adapter's default profile_topic, which
    // it subscribes to with a plain depth-10 reliable (volatile) QoS.
    auto cmd_qos = rclcpp::QoS(10).reliable();
    profile_pub_ = this->create_publisher<std_msgs::msg::String>("set_grasp_profile", cmd_qos);

    auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    detection_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
      "detections", sub_qos,
      std::bind(&ObjectGripperMappingSetter::on_detections, this, std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "object_gripper_mapping_setter ready: detections='%s' profile='%s' presets=%zu default='%s'",
      detection_sub_->get_topic_name(), profile_pub_->get_topic_name(),
      object_grasp_profiles_.size(), default_profile_.c_str());

    if (apply_default_on_startup_ && !default_profile_.empty()) {
      publish_profile(default_profile_, "<default>");
    }
  }

private:
  // ---------------------------------------------------------------------
  // Parameter loading helper
  // ---------------------------------------------------------------------

  // Discover all `object_grasp_profiles.<class>` overrides supplied via
  // YAML and build a class -> profile-name map. The reserved key "default"
  // is stored separately for use at startup and as a fallback for unknown
  // classes.
  void load_object_grasp_profiles()
  {
    const auto & overrides = this->get_node_parameters_interface()->get_parameter_overrides();
    const std::string prefix = "object_grasp_profiles.";

    for (const auto & [name, value] : overrides) {
      if (name.rfind(prefix, 0) != 0) {
        continue;
      }
      if (value.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
        continue;
      }
      const std::string class_name = name.substr(prefix.size());
      const std::string profile = value.get<std::string>();
      if (class_name == "default") {
        default_profile_ = profile;
      } else {
        object_grasp_profiles_.emplace(class_name, profile);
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
      // Keep the last applied profile; do not reset last_published_profile_.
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

    const auto it = object_grasp_profiles_.find(best->class_name);
    std::string profile;
    if (it != object_grasp_profiles_.end()) {
      profile = it->second;
    } else if (!default_profile_.empty()) {
      RCLCPP_INFO(
        this->get_logger(), "Class '%s' has no grasp-profile preset; using default '%s'.",
        best->class_name.c_str(), default_profile_.c_str());
      profile = default_profile_;
    } else {
      RCLCPP_WARN_ONCE(
        this->get_logger(),
        "Class '%s' has no grasp-profile preset and no default is configured; skipping.",
        best->class_name.c_str());
      return;
    }

    publish_profile(profile, best->class_name);
  }

  void publish_profile(const std::string & profile, const std::string & label)
  {
    if (profile == last_published_profile_) {
      RCLCPP_DEBUG(
        this->get_logger(), "Skipping repeat profile '%s' (label='%s')", profile.c_str(),
        label.c_str());
      return;
    }

    std_msgs::msg::String msg;
    msg.data = profile;
    profile_pub_->publish(msg);
    last_published_profile_ = profile;

    RCLCPP_INFO(
      this->get_logger(), "Requested grasp profile for '%s': %s", label.c_str(), profile.c_str());
  }

  // ---- State ---------------------------------------------------------
  double min_confidence_ = 0.4;
  bool apply_default_on_startup_ = true;

  std::string default_profile_;
  std::map<std::string, std::string> object_grasp_profiles_;
  std::string last_published_profile_;

  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr detection_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr profile_pub_;
};

}  // namespace renesas_demo_dexhand_w_sensors

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<renesas_demo_dexhand_w_sensors::ObjectGripperMappingSetter>(
    rclcpp::NodeOptions{});
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
