#ifndef AGIMUS_DEMOS_PLOTJUGGLER_PLUGINS__MPC_TAILS_STREAMER_HPP_
#define AGIMUS_DEMOS_PLOTJUGGLER_PLUGINS__MPC_TAILS_STREAMER_HPP_

#include <PlotJuggler/datastreamer_base.h>

#include <QColor>
#include <agimus_msgs/msg/mpc_debug.hpp>
#include <agimus_msgs/msg/mpc_input.hpp>
#include <atomic>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <thread>
#include <vector>

#include "agimus_demos_plotjuggler_plugins/mpc_tails_model.hpp"

namespace agimus_demos_plotjuggler_plugins {

struct MpcTailsOptions {
  std::string mpc_debug_topic{"/mpc_debug"};
  // Empty: no reference.
  std::string mpc_input_topic{"/mpc_input"};
  // Empty: no measured state.
  std::string joint_states_topic{"/joint_states"};
  std::string robot_description_topic{"/robot_description"};
  // Node holding 'moving_joint_names' (same source as agimus_controller).
  std::string moving_joints_node{"linear_feedback_controller"};
  // Node holding ocp.dt and ocp.dt_factor_n_seq.
  std::string controller_node{"agimus_controller_node"};
  // One prediction kept every `prediction_period` seconds.
  double prediction_period{0.1};
  bool use_sim_time{false};
};

// Streams the agimus_controller predictions (MpcDebug) into PlotJuggler, as
// plot_tails.py of agimus_controller does offline: for every MPC moving joint,
// the position, velocity and torque of
//  - the current state x0 and command u0 of each MPC iteration,
//  - the measured joint states,
//  - the reference, i.e. the MpcInput whose id is
//    MpcDebug.trajectory_point_id,
//  - the full predicted horizon, one prediction every `prediction_period`
//    seconds. Old predictions are kept. Node k of every prediction goes to
//    series prediction/node_k, so that the nodes never overlap in time and
//    fade out along the horizon (one shade per node, as plot_tails.py).
class MpcTailsStreamer : public PJ::DataStreamer {
  Q_OBJECT
  Q_PLUGIN_METADATA(IID "facontidavide.PlotJuggler3.DataStreamer")
  Q_INTERFACES(PJ::DataStreamer)

 public:
  MpcTailsStreamer();
  ~MpcTailsStreamer() override;

  const char* name() const override { return "Agimus MPC tails"; }
  bool start(QStringList* pre_selected_sources) override;
  void shutdown() override;
  bool isRunning() const override;
  bool xmlSaveState(QDomDocument& doc,
                    QDomElement& parent_element) const override;
  bool xmlLoadState(const QDomElement& parent_element) override;

 private:
  enum class Quantity { kPosition, kVelocity, kTorque };

  bool editOptions();
  void loadSettings();
  void saveSettings() const;
  void startNode();

  // ROS callbacks, all run by the executor thread.
  void onRobotDescription(const std_msgs::msg::String::ConstSharedPtr& msg);
  void onMpcDebug(const agimus_msgs::msg::MpcDebug::ConstSharedPtr& msg);
  void onJointState(const sensor_msgs::msg::JointState::ConstSharedPtr& msg);
  void drainMpcInput();
  void requestParameters();
  void onMovingJoints(const std::vector<rclcpp::Parameter>& params);
  void onControllerParameters(const std::vector<rclcpp::Parameter>& params);
  void updateLayout();

  // Series writers, called with mutex() locked.
  void push(const std::string& name, double t, double value,
            const QColor& color);
  std::string seriesName(std::size_t joint, Quantity quantity,
                         const std::string& series) const;
  // Position and velocity of every joint from an OCP state (q part first).
  void pushState(const std::string& series, double t, const double* x,
                 const QColor& color);
  void pushTorque(const std::string& series, double t, const double* u,
                  const QColor& color);
  void pushReference(double t, const agimus_msgs::msg::MpcInput& input);
  void pushPrediction(double t, const MatrixView& states,
                      const std::optional<MatrixView>& controls);

  MpcTailsOptions options_;
  std::atomic<bool> running_{false};

  // ROS.
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_sub_;
  rclcpp::Subscription<agimus_msgs::msg::MpcDebug>::SharedPtr mpc_debug_sub_;
  // Not added to the executor: drained with take() before each MpcDebug so
  // that the matching reference is always buffered.
  rclcpp::CallbackGroup::SharedPtr mpc_input_callback_group_;
  rclcpp::Subscription<agimus_msgs::msg::MpcInput>::SharedPtr mpc_input_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr
      joint_states_sub_;
  std::shared_ptr<rclcpp::AsyncParametersClient> moving_joints_client_;
  std::shared_ptr<rclcpp::AsyncParametersClient> controller_client_;
  bool moving_joints_pending_{false};
  bool controller_pending_{false};
  rclcpp::TimerBase::SharedPtr parameters_timer_;
  rclcpp::TimerBase::SharedPtr notify_timer_;
  std::atomic<bool> data_dirty_{false};

  // Model and matching, only used by the executor thread.
  MpcStateLayout layout_;
  std::string robot_description_;
  std::vector<std::string> moving_joint_names_;
  std::vector<int> horizon_indices_;
  double ocp_dt_{0.0};
  ReferenceBuffer references_;
  PredictionDecimator decimator_;
  std::optional<double> last_time_;
};

}  // namespace agimus_demos_plotjuggler_plugins

#endif  // AGIMUS_DEMOS_PLOTJUGGLER_PLUGINS__MPC_TAILS_STREAMER_HPP_
