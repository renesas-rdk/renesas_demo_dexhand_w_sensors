// ********************************************************************************************************************
// Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
//
// The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
// and/or its licensors ("Renesas") and subject to statutory and contractual protections.
// ********************************************************************************************************************

// Object-aware force threshold setter for the Inspire RH56E2 dexterous hand.
//
// Subscribes to YOLOX soft-object detections published as a
// geometry_msgs::msg::PoseArray (each detection is encoded across 8
// consecutive poses by UtilsROS::encode_bounding_box_to_poses),
// looks up a per-finger force-threshold preset for the dominant detected
// class in a YAML-loaded parameter set, and republishes a
// std_msgs::msg::Float64MultiArray on the
// inspire_rh56e2_hand_force_threshold_controller's /commands topic.
//
// To avoid hammering the hardware with repeated identical writes, the node
// only publishes when the dominant detected class differs from the last
// applied class ("last-class memory" dedup). Empty detection frames do not
// reset that memory.

#include <algorithm>
#include <geometry_msgs/msg/pose_array.hpp>
#include <map>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <renesas_model_utils_ros2/model_utils.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <string>
#include <vector>

namespace renesas_demo_dexhand_w_sensors
{

class ObjectForceThresholdSetter : public rclcpp::Node
{
public:
  explicit ObjectForceThresholdSetter(const rclcpp::NodeOptions & options)
  : rclcpp::Node("object_force_threshold_setter", options)
  {
    // ---- Parameters ----------------------------------------------------
    joint_names_ = this->declare_parameter<std::vector<std::string>>(
      "joints", {"thumb_proximal_yaw_joint", "thumb_proximal_pitch_joint", "index_proximal_joint",
                 "middle_proximal_joint", "ring_proximal_joint", "pinky_proximal_joint"});

    min_confidence_ = this->declare_parameter<double>("min_confidence", 0.4);
    apply_default_on_startup_ = this->declare_parameter<bool>("apply_default_on_startup", true);

    // Per-finger default thresholds (used at startup and for unknown classes).
    // Resolved against `joints` to a 6-vector at load time.
    default_thresholds_ = resolve_threshold_vector("default_thresholds", 1000.0);

    // Per-object thresholds: parameter prefix "object_thresholds.<class>".
    // Discovered by listing parameter prefixes; each one is a per-finger map
    // keyed by joint name.
    load_object_thresholds();

    // ---- Pub / Sub -----------------------------------------------------
    // Topics use generic names ("detections" and "force_threshold_commands")
    // and are intended to be remapped at launch time to the concrete topics
    // (e.g. /soft_objects_detection/bounding_box and
    // /inspire_rh56e2_hand_force_threshold_controller/commands).
    //
    // transient_local so the controller can latch the latest threshold even
    // if it joins after we publish (one-shot publishes per class change).
    auto cmd_qos = rclcpp::QoS(1).transient_local().reliable();
    command_pub_ =
      this->create_publisher<std_msgs::msg::Float64MultiArray>("force_threshold_commands", cmd_qos);

    auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    detection_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
      "detections", sub_qos,
      std::bind(&ObjectForceThresholdSetter::on_detections, this, std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "object_force_threshold_setter ready: detections='%s' commands='%s' presets=%zu",
      detection_sub_->get_topic_name(), command_pub_->get_topic_name(), object_thresholds_.size());

    if (apply_default_on_startup_) {
      publish_thresholds(default_thresholds_, "<default>");
      last_applied_class_ = "<default>";
    }
  }

private:
  // ---------------------------------------------------------------------
  // Parameter loading helpers
  // ---------------------------------------------------------------------

  // Read a per-finger threshold map from the parameter `<key>.<joint_name>`
  // and produce a vector ordered to match `joint_names_`. Missing per-joint
  // entries fall back to `fallback`.
  std::vector<double> resolve_threshold_vector(const std::string & key, double fallback)
  {
    std::vector<double> out;
    out.reserve(joint_names_.size());
    for (const auto & joint : joint_names_) {
      const std::string param_name = key + "." + joint;
      double value = fallback;
      if (this->has_parameter(param_name)) {
        value = this->get_parameter(param_name).as_double();
      } else {
        value = this->declare_parameter<double>(param_name, fallback);
      }
      out.push_back(std::max(0.0, std::min(3000.0, value)));
    }
    return out;
  }

  // Discover all `object_thresholds.<class>` sub-trees, build per-class
  // 6-vectors keyed by class name.
  void load_object_thresholds()
  {
    // Iterate raw parameter overrides supplied via YAML so we can discover
    // class names without pre-declaring them. Each override has the shape:
    //   object_thresholds.<class>.<joint_name>  (double, grams)
    const auto & overrides = this->get_node_parameters_interface()->get_parameter_overrides();
    const std::string prefix = "object_thresholds.";

    std::map<std::string, std::map<std::string, double>> per_class_per_joint;
    for (const auto & [name, value] : overrides) {
      if (name.rfind(prefix, 0) != 0) {
        continue;
      }
      const std::string remainder = name.substr(prefix.size());
      const auto dot = remainder.find('.');
      if (dot == std::string::npos) {
        continue;
      }
      const std::string class_name = remainder.substr(0, dot);
      const std::string joint_name = remainder.substr(dot + 1);
      double v = 0.0;
      if (value.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        v = value.get<double>();
      } else if (value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        v = static_cast<double>(value.get<int64_t>());
      } else {
        continue;
      }
      per_class_per_joint[class_name][joint_name] = v;
    }

    for (const auto & [class_name, joint_map] : per_class_per_joint) {
      std::vector<double> vec;
      vec.reserve(joint_names_.size());
      for (size_t i = 0; i < joint_names_.size(); ++i) {
        const auto it = joint_map.find(joint_names_[i]);
        const double value = (it != joint_map.end()) ? it->second : default_thresholds_[i];
        vec.push_back(std::max(0.0, std::min(3000.0, value)));
      }
      object_thresholds_.emplace(class_name, std::move(vec));
    }
  }

  // ---------------------------------------------------------------------
  // Detection callback
  // ---------------------------------------------------------------------

  void on_detections(const geometry_msgs::msg::PoseArray::ConstSharedPtr msg)
  {
    const auto detections = renesas_model_utils::UtilsROS::decode_detections_from_poses(*msg);
    RCLCPP_INFO_ONCE(
      this->get_logger(),
      "First detection message received (%zu poses, %zu detections decoded).",
      msg->poses.size(), detections.size());
    if (detections.empty()) {
      // Keep the last applied threshold; do not reset last_applied_class_.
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

    if (best->class_name == last_applied_class_) {
      RCLCPP_DEBUG(
        this->get_logger(), "Skipping repeat class '%s' (conf=%.2f)", best->class_name.c_str(),
        best->confidence);
      return;
    }

    const auto it = object_thresholds_.find(best->class_name);
    if (it != object_thresholds_.end()) {
      publish_thresholds(it->second, best->class_name);
    } else {
      RCLCPP_INFO(
        this->get_logger(), "Class '%s' has no preset; falling back to default thresholds.",
        best->class_name.c_str());
      publish_thresholds(default_thresholds_, best->class_name);
    }
    last_applied_class_ = best->class_name;
  }

  void publish_thresholds(const std::vector<double> & values, const std::string & label)
  {
    std_msgs::msg::Float64MultiArray msg;
    msg.data = values;
    command_pub_->publish(msg);

    std::string formatted;
    for (size_t i = 0; i < values.size(); ++i) {
      if (i) {
        formatted += ", ";
      }
      formatted += std::to_string(static_cast<int>(values[i]));
    }
    RCLCPP_INFO(
      this->get_logger(), "Applied force thresholds for '%s' [g]: %s", label.c_str(),
      formatted.c_str());
  }

  // ---- State ---------------------------------------------------------
  std::vector<std::string> joint_names_;
  double min_confidence_ = 0.4;
  bool apply_default_on_startup_ = true;

  std::vector<double> default_thresholds_;
  std::map<std::string, std::vector<double>> object_thresholds_;
  std::string last_applied_class_;

  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr detection_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr command_pub_;
};

}  // namespace renesas_demo_dexhand_w_sensors

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node =
    std::make_shared<renesas_demo_dexhand_w_sensors::ObjectForceThresholdSetter>(rclcpp::NodeOptions{});
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
