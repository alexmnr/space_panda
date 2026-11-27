#include "space_panda_link/space_panda_link.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace space_panda_link
{
  // --- Setup: Setup Parameters 
  void SpacePandaLink::setup_parameters() {
    // General parameters
    this->declare_parameter("enabled", true);
    enabled_ = this->get_parameter("enabled").as_bool();
    this->declare_parameter("leader_ns", "panda");
    leader_ns_ = this->get_parameter("leader_ns").as_string();
    leader_tf_prefix_ = "";
    if (leader_ns_ != "") {
      leader_tf_prefix_ = leader_ns_ + "_";
      leader_ns_ = "/" + leader_ns_;
    }
    this->declare_parameter("follower_ns", "ur20");
    follower_ns_ = this->get_parameter("follower_ns").as_string();
    follower_tf_prefix_ = "";
    if (follower_ns_ != "") {
      follower_tf_prefix_ = follower_ns_ + "_";
      follower_ns_ = "/" + follower_ns_;
    }

    // Damping
    this->declare_parameter("damping.enabled", false);
    damping_enabled_ = this->get_parameter("damping.enabled").as_bool();
    this->declare_parameter("damping.value", 100.0);
    damping_value_ = this->get_parameter("damping.value").as_double();
    this->declare_parameter("damping.force_threshold", 20.0);
    damping_force_threshold_ = this->get_parameter("damping.force_threshold").as_double();

    // Wrench passthrough parameters
    this->declare_parameter("wrench_passthrough.enabled", false);
    wrench_passthrough_enabled_ = this->get_parameter("wrench_passthrough.enabled").as_bool();
    this->declare_parameter("wrench_passthrough.filter_alpha", 0.1);
    wrench_filter_alpha_ = this->get_parameter("wrench_passthrough.filter_alpha").as_double();
    this->declare_parameter("wrench_passthrough.force_scale", 0.3);
    wrench_force_scale_ = this->get_parameter("wrench_passthrough.force_scale").as_double();
    this->declare_parameter("wrench_passthrough.torque_scale", 0.3);
    wrench_torque_scale_ = this->get_parameter("wrench_passthrough.torque_scale").as_double();

    // Mimicing parameters
    this->declare_parameter("mimicing.enabled", false);
    mimicing_enabled_ = this->get_parameter("mimicing.enabled").as_bool();
    this->declare_parameter("mimicing.scale", 1.0);
    mimicing_scale_ = this->get_parameter("mimicing.scale").as_double();
    setup_admittance_parameters();

  }

  void SpacePandaLink::setup_admittance_parameters() {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    descriptor.description = "Six admittance axes [Fx, Fy, Fz, Tx, Ty, Tz]; restart to change.";
    auto read_array = [this, &descriptor](const std::string &name,
        const std::vector<double> &defaults, auto &destination, bool positive = false) {
      const auto values = this->declare_parameter<std::vector<double>>(
          "admittance." + name, defaults, descriptor);
      if (values.size() != 6) {
        throw std::invalid_argument("admittance." + name + " must contain exactly six values");
      }
      for (double value : values) {
        if (!std::isfinite(value) || (name != "target_wrench" &&
            (positive ? value <= 0.0 : value < 0.0))) {
          throw std::invalid_argument("Invalid value in admittance." + name);
        }
      }
      std::copy(values.begin(), values.end(), destination.begin());
    };
    std::array<double, 6> wrench;
    read_array("target_wrench", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, wrench);
    admittance_config_.target_wrench.force.x = wrench[0];
    admittance_config_.target_wrench.force.y = wrench[1];
    admittance_config_.target_wrench.force.z = wrench[2];
    admittance_config_.target_wrench.torque.x = wrench[3];
    admittance_config_.target_wrench.torque.y = wrench[4];
    admittance_config_.target_wrench.torque.z = wrench[5];
    const auto selection = this->declare_parameter<std::vector<bool>>(
        "admittance.selection_vector", {true, true, true, false, false, false}, descriptor);
    if (selection.size() != 6) {
      throw std::invalid_argument("admittance.selection_vector must contain exactly six values");
    }
    std::copy(selection.begin(), selection.end(), admittance_config_.selection_vector.begin());
    read_array("mass", {40.0, 40.0, 40.0, 0.5, 0.5, 0.5}, admittance_config_.mass, true);
    read_array("damping", {300.0, 300.0, 300.0, 2.0, 2.0, 2.0}, admittance_config_.damping);
    read_array("stiffness", {200.0, 200.0, 200.0, 20.0, 20.0, 20.0}, admittance_config_.stiffness);
    read_array("max_velocity", {0.1, 0.1, 0.1, 0.5, 0.5, 0.5}, admittance_config_.max_velocity);
  }

  // --- Setup: Setup ROS Interfaces 
  void SpacePandaLink::setup_ros_interfaces() {
    // Callback Groups
    interface_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = interface_callback_group_;
    rclcpp::QoS services_qos = rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_services_default));

    // Follower Wrench Subscription
    follower_wrench_subscriber_ = this->create_subscription<WrenchStamped>(
        follower_ns_ + "/wrench",
        // "/fake_wrench",
        rclcpp::SensorDataQoS(),
        std::bind(&SpacePandaLink::follower_wrench_callback, this, std::placeholders::_1),
        sub_options
        );
    // Leader Wrench Publisher
    leader_wrench_publisher_ = this->create_publisher<WrenchStamped>(
        leader_ns_ + "/space_panda_controller/command_wrench", 10
        );
    // Follower robot-manager admittance services
    follower_admittance_start_client_ = this->create_client<StartAdmittancePoseServo>(
        follower_ns_ + "/start_admittance_pose_servo",
        services_qos,
        interface_callback_group_
        );
    follower_admittance_stop_client_ = this->create_client<Trigger>(
        follower_ns_ + "/stop_admittance_pose_servo",
        services_qos,
        interface_callback_group_
        );
    // Follower desired pose publisher
    follower_pose_publisher_ = this->create_publisher<PoseServo>(
        follower_ns_ + "/admittance_pose_servo", 10
        );
    // TF
    tf_static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    tf_dynamic_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  }

  // --- Setup: On Parameter Change Callback
  rcl_interfaces::msg::SetParametersResult SpacePandaLink::on_parameter_change(const std::vector<rclcpp::Parameter> &parameters) {
    std::lock_guard<std::recursive_mutex> lock(control_mutex_);
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    result.reason = "success";
    ready_ = false;
    for (const auto &param : parameters) {
      const std::string &name = param.get_name();
      // General
      if (name == "enabled") {
        enabled_ = param.as_bool();
        RCLCPP_INFO(this->get_logger(), "Updated Parameter: enabled -> %s", 
            enabled_ ? "true" : "false");
      } 
      // Damping
      if (name == "damping.enabled") {
        damping_enabled_ = param.as_bool();
        RCLCPP_INFO(this->get_logger(), "Updated Parameter: damping.enabled -> %s", 
            damping_enabled_ ? "true" : "false");
      } 
      if (name == "damping.value") {
        damping_value_ = param.as_double();
        RCLCPP_INFO(this->get_logger(), "Updated Parameter: damping.value -> %.2f", damping_value_);
      } 
      if (name == "damping.force_threshold") {
        damping_force_threshold_ = param.as_double();
        RCLCPP_INFO(this->get_logger(), "Updated Parameter: damping.force_threshold -> %.2f", damping_force_threshold_);
      } 
      // Wrench passthrough
      if (name == "wrench_passthrough.enabled") {
        wrench_passthrough_enabled_ = param.as_bool();
        RCLCPP_INFO(this->get_logger(), "Updated Parameter: wrench_passthrough.enabled -> %s", 
            wrench_passthrough_enabled_ ? "true" : "false");
      } 
      if (name == "wrench_passthrough.filter_alpha") {
        wrench_filter_alpha_ = param.as_double();
        RCLCPP_INFO(this->get_logger(), "Updated Parameter: wrench_passthrough.filter_alpha -> %.2f", wrench_filter_alpha_);
      } 
      if (name == "wrench_passthrough.force_scale") {
        wrench_force_scale_ = param.as_double();
        RCLCPP_INFO(this->get_logger(), "Updated Parameter: wrench_passthrough.force_scale -> %.2f", wrench_force_scale_);
      } 
      if (name == "wrench_passthrough.torque_scale") {
        wrench_torque_scale_ = param.as_double();
        RCLCPP_INFO(this->get_logger(), "Updated Parameter: wrench_passthrough.torque_scale -> %.2f", wrench_torque_scale_);
      } 
      // Mimicing changes
      if (name == "mimicing.enabled") {
        mimicing_enabled_ = param.as_bool();
        RCLCPP_INFO(this->get_logger(), "Updated Parameter: mimicing.enabled -> %s", 
            mimicing_enabled_ ? "true" : "false");
      } 
      if (name == "mimicing.scale") {
        mimicing_scale_ = param.as_double();
        RCLCPP_INFO(this->get_logger(), "Updated Parameter: mimicing.scale -> %.2f", mimicing_scale_);
      }
    }
    setup();

    return result;
  }

}  // namespace space_panda_link
