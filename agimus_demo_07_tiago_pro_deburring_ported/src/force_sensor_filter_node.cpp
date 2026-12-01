// Force sensor filter node for the TIAGo Pro right arm F/T sensor.
//
// C++ reimplementation of
// agimus_demo_07_fixed_tiago_pro_deburring/scripts/force_sensor_filter.py,
// configured like the Panda `ft_calibration_filter`
// (agimus_demos_controllers/src/ft_calibration_filter.cpp):
//
//   1. raw wrench -> remove tool weight (FK + CoM/mass) and a startup bias,
//   2. 2nd order Butterworth low-pass per axis (Fc = 18 Hz, Fs = 1 kHz),
//   3. optional inversion of the sign (`invert_forces`, as on Panda),
//   4. contact detection with hysteresis on the sensor local axes
//      (agimus_demos_controllers::ContactDetector) with a quasi-static gate
//      on the joint speed,
//   5. rotation of the wrench to the world aligned frame (LOCAL_WORLD_ALIGNED
//      in the OCP), and republication of the LFC `Sensor` message with
//      `contacts` filled.
//
// Subscriptions:
//   /robot_description                                   std_msgs/String (latched)
//   /joint_torque_state_broadcaster/dynamic_joint_states control_msgs/DynamicJointState
//   <wrench_topic>                                       geometry_msgs/WrenchStamped
//   sensor                                               linear_feedback_controller_msgs/Sensor
// Publications:
//   sensor_with_force                                    linear_feedback_controller_msgs/Sensor

#include <agimus_demos_controllers/contact_detector.hpp>
#include <array>
#include <cmath>
#include <control_msgs/msg/dynamic_joint_state.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <linear_feedback_controller_msgs/msg/contact.hpp>
#include <linear_feedback_controller_msgs/msg/sensor.hpp>
#include <memory>
#include <mutex>
#include <optional>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/math/rpy.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial/force.hpp>
#include <pinocchio/spatial/se3.hpp>
#include <pinocchio/spatial/skew.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <vector>

namespace agimus_demo_07_tiago_pro_deburring_ported {

// 2nd order IIR low-pass filter:
//   y[n] = b0 x[n] + b1 x[n-1] + b2 x[n-2] - a1 y[n-1] - a2 y[n-2]
// agimus_demos_controllers::ButterworthFilter is not used, as it overwrites
// its y[n-1] history before the next step, which breaks the recursion (see
// the fixed demo force_sensor_filter.py).
class Biquad {
 public:
  void set_coefficients(const std::array<double, 2>& a,
                        const std::array<double, 3>& b) {
    a_ = a;
    b_ = b;
  }

  double update(const double x) {
    const double y = b_[0] * x + b_[1] * x1_ + b_[2] * x2_ - a_[0] * y1_ -
                     a_[1] * y2_;
    x2_ = x1_;
    x1_ = x;
    y2_ = y1_;
    y1_ = y;
    return y;
  }

 private:
  std::array<double, 2> a_{0.0, 0.0};
  std::array<double, 3> b_{1.0, 0.0, 0.0};
  double x1_ = 0.0, x2_ = 0.0, y1_ = 0.0, y2_ = 0.0;
};

// Butterworth 2nd order low-pass design with the bilinear transform
// (same result as scipy.signal.butter(2, fc, fs=fs)).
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

class ForceSensorFilterNode : public rclcpp::Node {
 public:
  ForceSensorFilterNode() : rclcpp::Node("force_sensor_filter") {
    wrench_topic_ = declare_parameter<std::string>(
        "wrench_topic", "/ft_sensor_right_controller/wrench");
    measurement_frame_ = declare_parameter<std::string>(
        "measurement_frame_id", "wrist_right_ft_sensor_link");
    contact_name_ = declare_parameter<std::string>(
        "contact_name", "wrist_right_ft_sensor_link");
    const auto g = declare_parameter<std::vector<double>>(
        "gravity_vector", std::vector<double>{0.0, 0.0, 9.81});
    bias_samples_ = static_cast<std::size_t>(
        declare_parameter<int>("bias_measurement_samples", 50));
    const auto calib_xyz = declare_parameter<std::vector<double>>(
        "calibration.measurement_frame.xyz", std::vector<double>{0.0, 0.0, 0.0});
    const auto calib_rpy = declare_parameter<std::vector<double>>(
        "calibration.measurement_frame.rpy", std::vector<double>{0.0, 0.0, 0.0});
    const auto com_xyz = declare_parameter<std::vector<double>>(
        "calibration.com.xyz", std::vector<double>{0.0, 0.0, 0.0});
    com_mass_ = declare_parameter<double>("calibration.com.mass", 0.0);
    invert_forces_ = declare_parameter<bool>("invert_forces", true);
    world_aligned_ = declare_parameter<bool>("world_aligned_output", true);
    const double cutoff = declare_parameter<double>("filter_cutoff_hz", 18.0);
    const double sample_rate =
        declare_parameter<double>("filter_sample_rate_hz", 1000.0);
    const auto axis_mask =
        declare_parameter<std::string>("contact_detection.axis_mask", "z");
    const double lower =
        declare_parameter<double>("contact_detection.lower_threshold", 4.0);
    const double upper =
        declare_parameter<double>("contact_detection.upper_threshold", 6.0);
    const int hysteresis =
        declare_parameter<int>("contact_detection.hysteresis_samples", 5);
    contact_max_qdot_ =
        declare_parameter<double>("contact_detection.max_qdot", 0.2);

    if (g.size() != 3 || calib_xyz.size() != 3 || calib_rpy.size() != 3 ||
        com_xyz.size() != 3) {
      throw std::invalid_argument(
          "gravity_vector, calibration.* vectors must have 3 elements.");
    }
    g_ = Eigen::Vector3d(g[0], g[1], g[2]);
    calibration_ = pinocchio::SE3(
        pinocchio::rpy::rpyToMatrix(calib_rpy[0], calib_rpy[1], calib_rpy[2]),
        Eigen::Vector3d(calib_xyz[0], calib_xyz[1], calib_xyz[2]));
    com_xyz_ = Eigen::Vector3d(com_xyz[0], com_xyz[1], com_xyz[2]);

    std::array<double, 2> a;
    std::array<double, 3> b;
    butterworth2(cutoff, sample_rate, a, b);
    for (auto& f : filters_) {
      f.set_coefficients(a, b);
    }
    RCLCPP_INFO(get_logger(),
                "Butterworth Fc=%.1f Hz, Fs=%.1f Hz: a=[%.6f, %.6f] "
                "b=[%.6f, %.6f, %.6f]",
                cutoff, sample_rate, a[0], a[1], b[0], b[1], b[2]);

    contact_axis_mask_ = axis_mask;
    contact_lower_ = lower;
    contact_upper_ = upper;
    contact_hysteresis_ = static_cast<unsigned int>(hysteresis);
    reset_contact_detector();

    if (com_mass_ == 0.0) {
      RCLCPP_WARN(get_logger(),
                  "calibration.com.mass is 0.0 - gravity compensation "
                  "disabled.");
    }

    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    const auto sensor_qos = rclcpp::QoS(10).best_effort();
    urdf_sub_ = create_subscription<std_msgs::msg::String>(
        "/robot_description", latched,
        [this](const std_msgs::msg::String& msg) { urdf_cb(msg); });
    js_sub_ = create_subscription<control_msgs::msg::DynamicJointState>(
        "/joint_torque_state_broadcaster/dynamic_joint_states", 10,
        [this](const control_msgs::msg::DynamicJointState& msg) {
          js_cb(msg);
        });
    wrench_sub_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
        wrench_topic_, 10,
        [this](const geometry_msgs::msg::WrenchStamped& msg) {
          wrench_cb(msg);
        });
    sensor_sub_ =
        create_subscription<linear_feedback_controller_msgs::msg::Sensor>(
            "sensor", sensor_qos,
            [this](linear_feedback_controller_msgs::msg::Sensor::UniquePtr msg) {
              sensor_cb(std::move(msg));
            });
    pub_ = create_publisher<linear_feedback_controller_msgs::msg::Sensor>(
        "sensor_with_force", sensor_qos);

    RCLCPP_INFO(get_logger(),
                "Force sensor filter ready - waiting for robot_description.");
  }

 private:
  void reset_contact_detector() {
    contact_detector_ = agimus_demos_controllers::ContactDetector();
    contact_detector_.set_axis_mask(contact_axis_mask_);
    contact_detector_.set_lower_threshold(contact_lower_);
    contact_detector_.set_upper_threshold(contact_upper_);
    contact_detector_.set_hysteresis_samples(contact_hysteresis_);
  }

  void urdf_cb(const std_msgs::msg::String& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (model_) {
      return;
    }
    auto model = std::make_unique<pinocchio::Model>();
    pinocchio::urdf::buildModelFromXML(msg.data, *model);
    if (!model->existFrame(measurement_frame_)) {
      RCLCPP_ERROR(get_logger(), "Frame '%s' not found in the model.",
                   measurement_frame_.c_str());
      return;
    }
    frame_id_ = model->getFrameId(measurement_frame_);
    data_ = std::make_unique<pinocchio::Data>(*model);
    q_ = pinocchio::neutral(*model);
    model_ = std::move(model);
    RCLCPP_INFO(get_logger(), "Model loaded - measurement frame '%s'.",
                measurement_frame_.c_str());
  }

  void js_cb(const control_msgs::msg::DynamicJointState& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!model_) {
      return;
    }
    for (std::size_t i = 0; i < msg.joint_names.size(); i++) {
      const auto& name = msg.joint_names[i];
      if (!model_->existJointName(name)) {
        continue;
      }
      const auto& joint = model_->joints[model_->getJointId(name)];
      if (joint.nq() != 1) {
        continue;
      }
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
      if (value) {
        q_[joint.idx_q()] = *value;
      }
    }
    has_state_ = true;
  }

  void wrench_cb(const geometry_msgs::msg::WrenchStamped& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!model_ || !has_state_) {
      return;
    }
    pinocchio::forwardKinematics(*model_, *data_, q_);
    const pinocchio::SE3& T_frame =
        pinocchio::updateFramePlacement(*model_, *data_, frame_id_);

    // Tool weight felt at the measurement frame, in that frame (same formula
    // as ft_calibration_filter.cpp and the fixed demo filter).
    Eigen::Matrix<double, 6, 1> f_gravity;
    f_gravity.head<3>() = com_mass_ * calibration_.rotation().transpose() *
                          T_frame.rotation().transpose() * g_;
    f_gravity.tail<3>() = pinocchio::skew(com_xyz_) * f_gravity.head<3>();

    Eigen::Matrix<double, 6, 1> raw;
    raw << msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z,
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z;

    if (bias_count_ < bias_samples_) {
      bias_ += raw - f_gravity;
      bias_count_++;
      if (bias_count_ == bias_samples_) {
        bias_ /= static_cast<double>(bias_samples_);
        RCLCPP_INFO(get_logger(),
                    "Bias computed from %zu samples: force=[%.2f %.2f %.2f] N, "
                    "torque=[%.2f %.2f %.2f] Nm",
                    bias_samples_, bias_[0], bias_[1], bias_[2], bias_[3],
                    bias_[4], bias_[5]);
      }
      // Freeze output during bias collection, like the C++ filter.
      return;
    }

    Eigen::Matrix<double, 6, 1> f_out = raw - bias_ - f_gravity;
    for (std::size_t i = 0; i < 6; i++) {
      f_out[i] = filters_[i].update(f_out[i]);
    }
    // Sign inversion of the Panda filter. Applied after gravity compensation
    // so the TIAGo gravity vector convention is kept.
    if (invert_forces_) {
      f_out = -f_out;
    }

    // Contact detection on the sensor local axes (local z = tool axis).
    const bool moving = contact_max_qdot_ > 0.0 && latest_qdot_ &&
                        *latest_qdot_ > contact_max_qdot_;
    if (moving) {
      // The gravity model has no inertial term: while the arm moves fast the
      // compensated force is unreliable, report no contact.
      reset_contact_detector();
      in_contact_ = false;
    } else {
      contact_detector_.update(pinocchio::Force(f_out));
      in_contact_ = contact_detector_.in_contact();
    }

    if (world_aligned_) {
      const Eigen::Matrix3d R = T_frame.rotation() * calibration_.rotation();
      f_out.head<3>() = R * f_out.head<3>().eval();
      f_out.tail<3>() = R * f_out.tail<3>().eval();
    }
    filtered_wrench_ = f_out;
  }

  void sensor_cb(linear_feedback_controller_msgs::msg::Sensor::UniquePtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!msg->joint_state.velocity.empty()) {
      double sq = 0.0;
      for (const double v : msg->joint_state.velocity) {
        sq += v * v;
      }
      latest_qdot_ = std::sqrt(sq);
    }
    if (filtered_wrench_) {
      const auto& w = *filtered_wrench_;
      linear_feedback_controller_msgs::msg::Contact contact;
      contact.active = in_contact_;
      contact.name = contact_name_;
      contact.wrench.force.x = w[0];
      contact.wrench.force.y = w[1];
      contact.wrench.force.z = w[2];
      contact.wrench.torque.x = w[3];
      contact.wrench.torque.y = w[4];
      contact.wrench.torque.z = w[5];
      msg->contacts.push_back(contact);
    }
    pub_->publish(std::move(msg));
  }

  // Parameters
  std::string wrench_topic_;
  std::string measurement_frame_;
  std::string contact_name_;
  Eigen::Vector3d g_;
  std::size_t bias_samples_;
  pinocchio::SE3 calibration_;
  Eigen::Vector3d com_xyz_;
  double com_mass_;
  bool invert_forces_;
  bool world_aligned_;
  std::string contact_axis_mask_;
  double contact_lower_;
  double contact_upper_;
  unsigned int contact_hysteresis_;
  double contact_max_qdot_;

  // State
  std::mutex mutex_;
  std::unique_ptr<pinocchio::Model> model_;
  std::unique_ptr<pinocchio::Data> data_;
  pinocchio::FrameIndex frame_id_ = 0;
  Eigen::VectorXd q_;
  bool has_state_ = false;
  Eigen::Matrix<double, 6, 1> bias_ = Eigen::Matrix<double, 6, 1>::Zero();
  std::size_t bias_count_ = 0;
  std::array<Biquad, 6> filters_;
  agimus_demos_controllers::ContactDetector contact_detector_;
  bool in_contact_ = false;
  std::optional<double> latest_qdot_;
  std::optional<Eigen::Matrix<double, 6, 1>> filtered_wrench_;

  // ROS
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr urdf_sub_;
  rclcpp::Subscription<control_msgs::msg::DynamicJointState>::SharedPtr js_sub_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr
      wrench_sub_;
  rclcpp::Subscription<linear_feedback_controller_msgs::msg::Sensor>::SharedPtr
      sensor_sub_;
  rclcpp::Publisher<linear_feedback_controller_msgs::msg::Sensor>::SharedPtr
      pub_;
};

}  // namespace agimus_demo_07_tiago_pro_deburring_ported

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<
               agimus_demo_07_tiago_pro_deburring_ported::ForceSensorFilterNode>());
  rclcpp::shutdown();
  return 0;
}
