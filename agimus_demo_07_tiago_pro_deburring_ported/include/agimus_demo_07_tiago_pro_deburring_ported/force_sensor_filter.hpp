#ifndef AGIMUS_DEMO_07_TIAGO_PRO_DEBURRING_PORTED__FORCE_SENSOR_FILTER_HPP_
#define AGIMUS_DEMO_07_TIAGO_PRO_DEBURRING_PORTED__FORCE_SENSOR_FILTER_HPP_

#include <agimus_demos_controllers/contact_detector.hpp>
#include <array>
#include <atomic>
#include <chrono>
#include <control_msgs/msg/dynamic_joint_state.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <linear_feedback_controller_msgs/msg/sensor.hpp>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/spatial/se3.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "agimus_demo_07_tiago_pro_deburring_ported/force_sensor_filter_parameters.hpp"

namespace agimus_demo_07_tiago_pro_deburring_ported {

using Vector6d = Eigen::Matrix<double, 6, 1>;
using Matrix63d = Eigen::Matrix<double, 6, 3>;
using Matrix6Xd = Eigen::Matrix<double, 6, Eigen::Dynamic>;

// 2nd order IIR filter:
//   y[n] = b0 x[n] + b1 x[n-1] + b2 x[n-2] - a1 y[n-1] - a2 y[n-2]
// agimus_demos_controllers::ButterworthFilter is not used, as it overwrites
// y[n-1] before it is shifted to y[n-2].
class Biquad {
 public:
  void set_coefficients(const std::array<double, 2>& a,
                        const std::array<double, 3>& b);
  double update(const double x);

 private:
  std::array<double, 2> a_{0.0, 0.0};
  std::array<double, 3> b_{1.0, 0.0, 0.0};
  double x1_ = 0.0, x2_ = 0.0, y1_ = 0.0, y2_ = 0.0;
};

// 2nd order Butterworth low-pass, same as scipy.signal.butter(2, fc, fs=fs).
void butterworth2(const double cutoff_hz, const double sample_rate_hz,
                  std::array<double, 2>& a, std::array<double, 3>& b);

// Topic based version of agimus_demos_controllers::FTCalibrationFilter.
// Removes the sensor bias and the tool weight from the F/T sensor wrench,
// low-pass filters it, detects the contact and adds it to the LFC `Sensor`
// message republished on `sensor_with_force`.
class ForceSensorFilterNode : public rclcpp::Node {
 public:
  explicit ForceSensorFilterNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  void urdf_cb(const std_msgs::msg::String& msg);
  void js_cb(const control_msgs::msg::DynamicJointState& msg);
  void wrench_cb(const geometry_msgs::msg::WrenchStamped& msg);
  void sensor_cb(linear_feedback_controller_msgs::msg::Sensor::UniquePtr msg);
  void calibrate_sensor_cb(
      const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  void configure_contact_detector();
  // Returns true once the bias is estimated.
  bool update_bias(const Vector6d& wrench);
  bool is_wrench_fresh() const;

  std::shared_ptr<force_sensor_filter::ParamListener> param_listener_;
  force_sensor_filter::Params params_;
  Eigen::Vector3d g_;
  pinocchio::SE3 calibration_;
  Matrix63d calibration_trans_;

  std::mutex mutex_;
  std::unique_ptr<pinocchio::Model> model_;
  std::unique_ptr<pinocchio::Data> data_;
  pinocchio::FrameIndex frame_id_ = 0;
  Eigen::VectorXd q_;
  bool has_state_ = false;
  // Joints moving the measurement frame and whether their position was
  // received. The gravity compensation is valid only once all were received.
  std::map<pinocchio::JointIndex, bool> chain_seen_;
  std::atomic_bool bias_computed_ = false;
  std::size_t bias_buffer_cnt_ = 0;
  Matrix6Xd bias_measurements_;
  Vector6d avg_bias_ = Vector6d::Zero();
  std::array<Biquad, 6> filters_;
  agimus_demos_controllers::ContactDetector contact_detector_;
  bool in_contact_ = false;
  std::optional<Vector6d> filtered_wrench_;
  std::optional<std::chrono::steady_clock::time_point> last_wrench_time_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr urdf_sub_;
  rclcpp::Subscription<control_msgs::msg::DynamicJointState>::SharedPtr js_sub_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr
      wrench_sub_;
  rclcpp::Subscription<linear_feedback_controller_msgs::msg::Sensor>::SharedPtr
      sensor_sub_;
  rclcpp::Publisher<linear_feedback_controller_msgs::msg::Sensor>::SharedPtr
      pub_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr contact_pub_;
  rclcpp::CallbackGroup::SharedPtr calibrate_group_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calibrate_service_;
};

}  // namespace agimus_demo_07_tiago_pro_deburring_ported

#endif  // AGIMUS_DEMO_07_TIAGO_PRO_DEBURRING_PORTED__FORCE_SENSOR_FILTER_HPP_
