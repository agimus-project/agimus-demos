#include "agimus_demo_07_tiago_pro_deburring_ported/force_sensor_filter.hpp"

#include <cmath>
#include <linear_feedback_controller_msgs/msg/contact.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/math/rpy.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial/force.hpp>
#include <pinocchio/spatial/skew.hpp>
#include <stdexcept>
#include <thread>

namespace agimus_demo_07_tiago_pro_deburring_ported {

void Biquad::set_coefficients(const std::array<double, 2>& a,
                              const std::array<double, 3>& b) {
  a_ = a;
  b_ = b;
}

double Biquad::update(const double x) {
  const double y =
      b_[0] * x + b_[1] * x1_ + b_[2] * x2_ - a_[0] * y1_ - a_[1] * y2_;
  x2_ = x1_;
  x1_ = x;
  y2_ = y1_;
  y1_ = y;
  return y;
}

void butterworth2(const double cutoff_hz, const double sample_rate_hz,
                  std::array<double, 2>& a, std::array<double, 3>& b) {
  const double k = std::tan(M_PI * cutoff_hz / sample_rate_hz);
  const double q = M_SQRT2;
  const double norm = 1.0 / (1.0 + q * k + k * k);
  b[0] = k * k * norm;
  b[1] = 2.0 * b[0];
  b[2] = b[0];
  a[0] = 2.0 * (k * k - 1.0) * norm;
  a[1] = (1.0 - q * k + k * k) * norm;
}

namespace {
Eigen::Vector3d to_vector3d(const std::vector<double>& v) {
  return Eigen::Vector3d(v[0], v[1], v[2]);
}

Vector6d from_wrench_msg(const geometry_msgs::msg::Wrench& msg) {
  Vector6d wrench;
  wrench << msg.force.x, msg.force.y, msg.force.z, msg.torque.x, msg.torque.y,
      msg.torque.z;
  return wrench;
}

geometry_msgs::msg::Wrench to_wrench_msg(const Vector6d& wrench) {
  geometry_msgs::msg::Wrench msg;
  msg.force.x = wrench[0];
  msg.force.y = wrench[1];
  msg.force.z = wrench[2];
  msg.torque.x = wrench[3];
  msg.torque.y = wrench[4];
  msg.torque.z = wrench[5];
  return msg;
}
}  // namespace

ForceSensorFilterNode::ForceSensorFilterNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("force_sensor_filter", options) {
  param_listener_ = std::make_shared<force_sensor_filter::ParamListener>(
      get_node_parameters_interface());
  params_ = param_listener_->get_params();

  // Vector sizes and value ranges are checked by the generated validation.
  if (params_.filter_cutoff_hz >= 0.5 * params_.filter_sample_rate_hz) {
    throw std::invalid_argument(
        "filter_cutoff_hz must be below half of filter_sample_rate_hz.");
  }
  if (params_.contact_detection.lower_threshold >
      params_.contact_detection.upper_threshold) {
    throw std::invalid_argument(
        "contact_detection.lower_threshold must not exceed "
        "contact_detection.upper_threshold.");
  }

  bias_measurements_ = Matrix6Xd(6, params_.bias_measurement_samples);
  g_ = to_vector3d(params_.gravity_vector);
  const auto& calib = params_.calibration.measurement_frame;
  const Eigen::Vector3d xyz = to_vector3d(calib.xyz);
  calibration_ = pinocchio::SE3(
      pinocchio::rpy::rpyToMatrix(calib.rpy[0], calib.rpy[1], calib.rpy[2]),
      xyz);
  calibration_trans_.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity();
  calibration_trans_.bottomLeftCorner<3, 3>() = pinocchio::skew(xyz);

  std::array<double, 2> a;
  std::array<double, 3> b;
  butterworth2(params_.filter_cutoff_hz, params_.filter_sample_rate_hz, a, b);
  for (auto& f : filters_) {
    f.set_coefficients(a, b);
  }
  RCLCPP_INFO(get_logger(),
              "Butterworth Fc=%.1f Hz, Fs=%.1f Hz: a=[%.6f, %.6f] "
              "b=[%.6f, %.6f, %.6f]",
              params_.filter_cutoff_hz, params_.filter_sample_rate_hz, a[0],
              a[1], b[0], b[1], b[2]);

  configure_contact_detector();

  const auto latched = rclcpp::QoS(1).transient_local().reliable();
  const auto sensor_qos = rclcpp::QoS(10).best_effort();
  urdf_sub_ = create_subscription<std_msgs::msg::String>(
      "/robot_description", latched,
      [this](const std_msgs::msg::String& msg) { urdf_cb(msg); });
  js_sub_ = create_subscription<control_msgs::msg::DynamicJointState>(
      "/joint_torque_state_broadcaster/dynamic_joint_states", 10,
      [this](const control_msgs::msg::DynamicJointState& msg) { js_cb(msg); });
  wrench_sub_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
      params_.wrench_topic, 10,
      [this](const geometry_msgs::msg::WrenchStamped& msg) { wrench_cb(msg); });
  sensor_sub_ =
      create_subscription<linear_feedback_controller_msgs::msg::Sensor>(
          "sensor", sensor_qos,
          [this](linear_feedback_controller_msgs::msg::Sensor::UniquePtr msg) {
            sensor_cb(std::move(msg));
          });
  pub_ = create_publisher<linear_feedback_controller_msgs::msg::Sensor>(
      "sensor_with_force", sensor_qos);
  wrench_pub_ = create_publisher<geometry_msgs::msg::WrenchStamped>(
      "~/wrench", rclcpp::SystemDefaultsQoS());
  contact_pub_ = create_publisher<std_msgs::msg::Bool>(
      "~/contact", rclcpp::SystemDefaultsQoS());

  // The service waits for the wrench callback to compute the bias, so it
  // runs in its own callback group.
  calibrate_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  calibrate_service_ = create_service<std_srvs::srv::Trigger>(
      "~/calibrate",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        calibrate_sensor_cb(request, response);
      },
      rmw_qos_profile_services_default, calibrate_group_);

  RCLCPP_INFO(get_logger(),
              "Force sensor filter ready - waiting for robot_description.");
}

void ForceSensorFilterNode::configure_contact_detector() {
  const auto& cd = params_.contact_detection;
  contact_detector_.set_hysteresis_samples(
      static_cast<unsigned int>(cd.hysteresis_samples));
  contact_detector_.set_lower_threshold(cd.lower_threshold);
  contact_detector_.set_upper_threshold(cd.upper_threshold);
  contact_detector_.set_axis_mask(cd.axis_mask);
}

void ForceSensorFilterNode::urdf_cb(const std_msgs::msg::String& msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (model_) {
    return;
  }
  const auto& frame_name = params_.measurement_frame_id;
  auto model = std::make_unique<pinocchio::Model>();
  pinocchio::urdf::buildModelFromXML(msg.data, *model);
  if (!model->existFrame(frame_name)) {
    RCLCPP_ERROR(get_logger(), "Frame '%s' not found in the model.",
                 frame_name.c_str());
    return;
  }
  frame_id_ = model->getFrameId(frame_name);
  data_ = std::make_unique<pinocchio::Data>(*model);
  q_ = pinocchio::neutral(*model);
  chain_seen_.clear();
  for (const auto j : model->supports[model->frames[frame_id_].parentJoint]) {
    if (j != 0 && model->joints[j].nq() == 1) {
      chain_seen_[j] = false;
    }
  }
  model_ = std::move(model);
  RCLCPP_INFO(get_logger(), "Model loaded - measurement frame '%s'.",
              frame_name.c_str());
}

void ForceSensorFilterNode::js_cb(
    const control_msgs::msg::DynamicJointState& msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!model_) {
    return;
  }
  for (std::size_t i = 0; i < msg.joint_names.size(); i++) {
    const auto& name = msg.joint_names[i];
    if (!model_->existJointName(name)) {
      continue;
    }
    const auto joint_id = model_->getJointId(name);
    const auto& joint = model_->joints[joint_id];
    if (joint.nq() != 1) {
      continue;
    }
    // Prefer the output shaft encoder (absolute_position) when available.
    const auto& iv = msg.interface_values[i];
    std::optional<double> value;
    for (std::size_t k = 0; k < iv.interface_names.size(); k++) {
      if (iv.interface_names[k] == "absolute_position") {
        value = iv.values[k];
        break;
      }
      if (iv.interface_names[k] == "position") {
        value = iv.values[k];
      }
    }
    if (value && std::isfinite(*value)) {
      q_[joint.idx_q()] = *value;
      const auto it = chain_seen_.find(joint_id);
      if (it != chain_seen_.end()) {
        it->second = true;
      }
    }
  }
  has_state_ = true;
  for (const auto& [j, seen] : chain_seen_) {
    has_state_ = has_state_ && seen;
  }
}

void ForceSensorFilterNode::calibrate_sensor_cb(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
  RCLCPP_INFO(get_logger(), "Calibrating sensor bias.");

  // Time expected for the calibration, with some slack.
  const double calibration_time_slack = 1.05;
  const auto timeout = std::chrono::duration<double>(
      params_.bias_measurement_samples / params_.filter_sample_rate_hz *
      calibration_time_slack);
  const auto start_time = std::chrono::steady_clock::now();

  bias_computed_ = false;
  while (!bias_computed_ &&
         std::chrono::steady_clock::now() - start_time < timeout) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  response->success = bias_computed_;
  if (bias_computed_) {
    response->message = "Calibration succeeded.";
  } else {
    response->message = "Calibration failed! Timeout reached!";
    RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
  }
}

bool ForceSensorFilterNode::update_bias(const Vector6d& wrench) {
  if (bias_computed_) {
    return true;
  }
  if (bias_buffer_cnt_ < static_cast<std::size_t>(bias_measurements_.cols())) {
    bias_measurements_.col(bias_buffer_cnt_) = wrench;
    bias_buffer_cnt_++;
    return false;
  }
  avg_bias_ = bias_measurements_.rowwise().mean();
  bias_computed_ = true;
  bias_buffer_cnt_ = 0;
  RCLCPP_INFO(get_logger(),
              "Bias computation finished. Bias Values are:\n"
              "\tforce.x:  %3.2fN\n"
              "\tforce.y:  %3.2fN\n"
              "\tforce.z:  %3.2fN\n"
              "\ttorque.x: %3.2fNm\n"
              "\ttorque.y: %3.2fNm\n"
              "\ttorque.z: %3.2fNm",
              avg_bias_[0], avg_bias_[1], avg_bias_[2], avg_bias_[3],
              avg_bias_[4], avg_bias_[5]);
  return false;
}

void ForceSensorFilterNode::wrench_cb(
    const geometry_msgs::msg::WrenchStamped& msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (param_listener_->is_old(params_)) {
    params_ = param_listener_->get_params();
    configure_contact_detector();
    RCLCPP_INFO(get_logger(), "Parameters were updated");
  }
  if (!model_ || !has_state_) {
    return;
  }
  Vector6d force = from_wrench_msg(msg.wrench);
  if (!force.allFinite()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "Non finite wrench sample ignored.");
    return;
  }
  last_wrench_time_ = std::chrono::steady_clock::now();
  if (params_.invert_forces) {
    force = -force;
  }

  pinocchio::forwardKinematics(*model_, *data_, q_);
  const pinocchio::SE3& T_frame =
      pinocchio::updateFramePlacement(*model_, *data_, frame_id_);
  const double m = params_.calibration.com.mass;
  const Vector6d f_gravity =
      calibration_trans_ * (m * calibration_.rotation().transpose() *
                            T_frame.rotation().transpose() * g_);

  // Values are frozen while the bias is computed.
  if (!update_bias(force - f_gravity)) {
    return;
  }

  Vector6d f_out = force - avg_bias_ - f_gravity;
  for (std::size_t i = 0; i < 6; i++) {
    f_out[i] = filters_[i].update(f_out[i]);
  }
  filtered_wrench_ = f_out;

  geometry_msgs::msg::WrenchStamped wrench_msg;
  wrench_msg.header.stamp = msg.header.stamp;
  wrench_msg.header.frame_id = params_.measurement_frame_id;
  wrench_msg.wrench = to_wrench_msg(f_out);
  wrench_pub_->publish(wrench_msg);

  contact_detector_.update(pinocchio::Force(f_out));
  in_contact_ = contact_detector_.in_contact();
  std_msgs::msg::Bool contact_msg;
  contact_msg.data = in_contact_;
  contact_pub_->publish(contact_msg);
}

bool ForceSensorFilterNode::is_wrench_fresh() const {
  return last_wrench_time_ &&
         std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                       *last_wrench_time_)
                 .count() < params_.wrench_timeout;
}

void ForceSensorFilterNode::sensor_cb(
    linear_feedback_controller_msgs::msg::Sensor::UniquePtr msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (filtered_wrench_) {
    if (is_wrench_fresh()) {
      linear_feedback_controller_msgs::msg::Contact contact;
      contact.active = in_contact_;
      contact.name = params_.contact_name;
      contact.wrench = to_wrench_msg(*filtered_wrench_);
      msg->contacts.push_back(contact);
    } else {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "No wrench for more than %.3f s: contact dropped.",
                            params_.wrench_timeout);
      contact_detector_ = agimus_demos_controllers::ContactDetector();
      configure_contact_detector();
      in_contact_ = false;
    }
  }
  pub_->publish(std::move(msg));
}

}  // namespace agimus_demo_07_tiago_pro_deburring_ported
