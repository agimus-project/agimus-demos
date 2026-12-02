#ifndef AGIMUS_DEMOS_RVIZ_PLUGINS__X0_FRAME_DISPLAY_HPP_
#define AGIMUS_DEMOS_RVIZ_PLUGINS__X0_FRAME_DISPLAY_HPP_

#include <agimus_msgs/msg/mpc_debug.hpp>
#include <agimus_msgs/msg/mpc_input.hpp>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/ros_topic_display.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <vector>

#include "agimus_demos_rviz_plugins/x0_frame_model.hpp"

namespace rviz_common::properties {
class BoolProperty;
class EditableEnumProperty;
class EnumProperty;
class FloatProperty;
class IntProperty;
class RosTopicProperty;
class StringProperty;
}  // namespace rviz_common::properties

namespace rviz_rendering {
class Axes;
class Shape;
}  // namespace rviz_rendering

namespace rviz_default_plugins::robot {
class Robot;
}

namespace agimus_demos_rviz_plugins {

// Fetches parameters of another node, retrying every second until it
// replies. Requests are sent from poll(), which is called every frame.
class ParameterFetcher {
 public:
  explicit ParameterFetcher(std::vector<std::string> names);

  // Forgets the client and any pending reply, e.g. when the target node
  // changes. The next poll() sends a request right away.
  void reset();

  // Returns the reply once it arrived (empty if the request failed).
  std::optional<std::vector<rclcpp::Parameter>> poll(
      const rclcpp::Node::SharedPtr& node, const std::string& target_node,
      float wall_dt);

 private:
  std::vector<std::string> names_;
  std::shared_ptr<rclcpp::AsyncParametersClient> client_;
  std::string client_target_;
  bool pending_{false};
  float retry_timer_{0.0f};
  // Incremented by reset() so that replies to older requests are dropped.
  int generation_{0};
  std::mutex mutex_;
  std::optional<std::vector<rclcpp::Parameter>> reply_;
};

// Draws a frame of the robot at one node (x0 by default) of the
// agimus_controller state predictions (MpcDebug). Optionally also draws the
// frame at every node of the horizon, its reference from the matching
// MpcInput messages and the robot in the x0 reference configuration.
class X0FrameDisplay
    : public rviz_common::RosTopicDisplay<agimus_msgs::msg::MpcDebug> {
  Q_OBJECT

 public:
  X0FrameDisplay();
  ~X0FrameDisplay() override;

  void onInitialize() override;
  void reset() override;
  void update(float wall_dt, float ros_dt) override;

 protected:
  void onEnable() override;
  void onDisable() override;
  void processMessage(agimus_msgs::msg::MpcDebug::ConstSharedPtr msg) override;

 private Q_SLOTS:
  void updateRobotDescriptionTopic();
  void reloadModel();
  void updateMovingJoints();
  void updateLockedJointsSource();
  void updateAxesGeometry();
  void updateHorizonVisibility();
  void updateReference();
  void updateGhost();
  void updateControllerNode();
  void recompute();

 private:
  void subscribeRobotDescription();
  void subscribeJointStates();
  void onRobotDescription(const std_msgs::msg::String::ConstSharedPtr& msg);
  void onJointState(const sensor_msgs::msg::JointState::ConstSharedPtr& msg);
  void applyMovingJoints();
  void refreshFrameOptions();
  void updateTrail(std::vector<std::unique_ptr<rviz_rendering::Shape>>& pool,
                   const std::vector<std::optional<FramePose>>& poses,
                   bool visible, bool cubes);
  FramePose referencePlacement(const agimus_msgs::msg::MpcInput& input,
                               const std::string& frame, QString& used);
  void subscribeMpcInput();
  void onMpcInput(const agimus_msgs::msg::MpcInput::ConstSharedPtr& msg);
  void drainMpcInput();
  void computeReference(const std::string& frame);
  void setReferenceProblem(int level, const QString& text);
  void hideAll();
  std::string baseFrame() const;
  bool useJointStates() const;

  // Properties.
  rviz_common::properties::EditableEnumProperty* frame_property_{nullptr};
  rviz_common::properties::IntProperty* node_index_property_{nullptr};
  rviz_common::properties::RosTopicProperty* robot_description_property_{
      nullptr};
  rviz_common::properties::BoolProperty* free_flyer_property_{nullptr};
  rviz_common::properties::StringProperty* base_frame_property_{nullptr};
  rviz_common::properties::StringProperty* moving_joints_property_{nullptr};
  rviz_common::properties::StringProperty* moving_joints_node_property_{
      nullptr};
  rviz_common::properties::EnumProperty* locked_source_property_{nullptr};
  rviz_common::properties::RosTopicProperty* joint_states_property_{nullptr};
  rviz_common::properties::FloatProperty* axes_length_property_{nullptr};
  rviz_common::properties::FloatProperty* axes_radius_property_{nullptr};
  rviz_common::properties::BoolProperty* show_horizon_property_{nullptr};
  rviz_common::properties::FloatProperty* sphere_diameter_property_{nullptr};
  rviz_common::properties::FloatProperty* sphere_alpha_property_{nullptr};
  rviz_common::properties::FloatProperty* sphere_end_alpha_property_{nullptr};
  rviz_common::properties::BoolProperty* show_reference_property_{nullptr};
  rviz_common::properties::RosTopicProperty* mpc_input_property_{nullptr};
  rviz_common::properties::EnumProperty* reference_source_property_{nullptr};
  rviz_common::properties::FloatProperty* reference_alpha_property_{nullptr};
  rviz_common::properties::BoolProperty* show_reference_horizon_property_{
      nullptr};
  rviz_common::properties::StringProperty* controller_node_property_{nullptr};
  rviz_common::properties::BoolProperty* show_ghost_property_{nullptr};
  rviz_common::properties::FloatProperty* ghost_alpha_property_{nullptr};

  // ROS.
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr
      joint_states_sub_;
  // Not added to the rviz executor, see subscribeMpcInput().
  rclcpp::CallbackGroup::SharedPtr mpc_input_callback_group_;
  rclcpp::Subscription<agimus_msgs::msg::MpcInput>::SharedPtr mpc_input_sub_;
  ParameterFetcher moving_joints_parameters_{{"moving_joint_names"}};
  std::vector<std::string> parameter_moving_joints_;
  // OCP node offsets from the controller ocp.dt_factor_n_seq.
  ParameterFetcher horizon_parameters_{
      {"ocp.dt_factor_n_seq.factors", "ocp.dt_factor_n_seq.n_steps"}};
  std::vector<int> horizon_indices_;

  // Model and state.
  X0FrameModel model_;
  std::string robot_description_;
  agimus_msgs::msg::MpcDebug::ConstSharedPtr last_msg_;
  std::optional<FramePose> pose_;
  // Frame placement at every node of the horizon (empty when disabled).
  std::vector<std::optional<FramePose>> horizon_;
  // MPC references by trajectory point id (MpcInput.id).
  std::map<int32_t, agimus_msgs::msg::MpcInput::ConstSharedPtr> references_;
  std::optional<FramePose> reference_pose_;
  // Reference placement for each OCP node (nullopt: reference not buffered).
  std::vector<std::optional<FramePose>> reference_horizon_;
  // Link placements of the x0 reference configuration (ghost robot).
  std::vector<std::pair<std::string, FramePose>> ghost_links_;

  // Rendering.
  std::unique_ptr<rviz_rendering::Axes> axes_;
  std::unique_ptr<rviz_rendering::Axes> reference_axes_;
  std::vector<std::unique_ptr<rviz_rendering::Shape>> horizon_spheres_;
  std::vector<std::unique_ptr<rviz_rendering::Shape>> reference_cubes_;
  std::unique_ptr<rviz_default_plugins::robot::Robot> ghost_;
};

}  // namespace agimus_demos_rviz_plugins

#endif  // AGIMUS_DEMOS_RVIZ_PLUGINS__X0_FRAME_DISPLAY_HPP_
