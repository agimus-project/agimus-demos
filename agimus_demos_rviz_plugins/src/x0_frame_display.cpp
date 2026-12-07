#include "agimus_demos_rviz_plugins/x0_frame_display.hpp"

#include <OgreColourValue.h>
#include <OgreQuaternion.h>
#include <OgreSceneNode.h>
#include <OgreVector.h>
#include <urdf/model.h>

#include <algorithm>
#include <cctype>
#include <iomanip>
#include <rviz_common/display_context.hpp>
#include <rviz_common/frame_manager_iface.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/editable_enum_property.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/ros_topic_property.hpp>
#include <rviz_common/properties/status_property.hpp>
#include <rviz_common/properties/string_property.hpp>
#include <rviz_default_plugins/robot/link_updater.hpp>
#include <rviz_default_plugins/robot/robot.hpp>
#include <rviz_rendering/objects/axes.hpp>
#include <rviz_rendering/objects/shape.hpp>
#include <sstream>
#include <unordered_map>

namespace agimus_demos_rviz_plugins {

using rviz_common::properties::StatusProperty;

namespace {
constexpr int kLockedNeutral = 0;
constexpr int kLockedJointStates = 1;
constexpr float kParameterRetryPeriod = 1.0f;
constexpr int kReferenceAuto = 0;
constexpr int kReferenceConfiguration = 1;
constexpr int kReferenceEndEffector = 2;
// Upper bound of buffered MpcInput messages (~100 s at 200 Hz).
constexpr std::size_t kMaxReferences = 20000;

std::vector<std::string> splitJointList(const std::string& text) {
  std::vector<std::string> names;
  std::string current;
  for (const char c : text) {
    if (c == ',' || c == ';' || std::isspace(static_cast<unsigned char>(c))) {
      if (!current.empty()) {
        names.push_back(current);
        current.clear();
      }
    } else {
      current.push_back(c);
    }
  }
  if (!current.empty()) {
    names.push_back(current);
  }
  return names;
}

// Poses the ghost robot links from pinocchio placements (model root frame).
class PlacementLinkUpdater : public rviz_default_plugins::robot::LinkUpdater {
 public:
  explicit PlacementLinkUpdater(
      const std::vector<
          std::pair<std::string, agimus_demos_rviz_plugins::FramePose>>&
          links) {
    for (const auto& [name, pose] : links) {
      links_.emplace(name, pose);
    }
  }

  bool getLinkTransforms(
      const std::string& link_name, Ogre::Vector3& visual_position,
      Ogre::Quaternion& visual_orientation, Ogre::Vector3& collision_position,
      Ogre::Quaternion& collision_orientation) const override {
    const auto it = links_.find(link_name);
    if (it == links_.end()) {
      return false;
    }
    const auto& t = it->second.translation;
    const auto& r = it->second.rotation;
    visual_position = collision_position = Ogre::Vector3(t.x(), t.y(), t.z());
    visual_orientation = collision_orientation =
        Ogre::Quaternion(r.w(), r.x(), r.y(), r.z());
    return true;
  }

 private:
  std::unordered_map<std::string, agimus_demos_rviz_plugins::FramePose> links_;
};

std::string join(const std::vector<std::string>& items) {
  std::string out;
  for (const auto& item : items) {
    out += (out.empty() ? "" : ", ") + item;
  }
  return out;
}

std::vector<int> horizonIndicesFromParameters(
    const std::vector<rclcpp::Parameter>& params) {
  if (params.size() != 2 ||
      params[0].get_type() != rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY ||
      params[1].get_type() != rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
    throw std::runtime_error(
        "ocp.dt_factor_n_seq.{factors,n_steps} integer arrays not found");
  }
  return horizonIndices(params[0].as_integer_array(),
                        params[1].as_integer_array());
}
}  // namespace

ParameterFetcher::ParameterFetcher(std::vector<std::string> names)
    : names_(std::move(names)), retry_timer_(kParameterRetryPeriod) {}

void ParameterFetcher::reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  client_.reset();
  client_target_.clear();
  pending_ = false;
  retry_timer_ = kParameterRetryPeriod;
  ++generation_;
  reply_.reset();
}

std::optional<std::vector<rclcpp::Parameter>> ParameterFetcher::poll(
    const rclcpp::Node::SharedPtr& node, const std::string& target_node,
    float wall_dt) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (reply_) {
      pending_ = false;
      auto reply = std::move(reply_);
      reply_.reset();
      return reply;
    }
  }
  if (pending_ || !node || target_node.empty()) {
    return std::nullopt;
  }
  retry_timer_ += wall_dt;
  if (retry_timer_ < kParameterRetryPeriod) {
    return std::nullopt;
  }
  retry_timer_ = 0.0f;
  if (!client_ || client_target_ != target_node) {
    client_ =
        std::make_shared<rclcpp::AsyncParametersClient>(node, target_node);
    client_target_ = target_node;
  }
  if (!client_->service_is_ready()) {
    return std::nullopt;
  }
  pending_ = true;
  client_->get_parameters(
      names_, [this, generation = generation_](
                  std::shared_future<std::vector<rclcpp::Parameter>> future) {
        std::vector<rclcpp::Parameter> params;
        try {
          params = future.get();
        } catch (const std::exception&) {
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (generation == generation_) {
          reply_ = std::move(params);
        }
      });
  return std::nullopt;
}

X0FrameDisplay::X0FrameDisplay() {
  frame_property_ = new rviz_common::properties::EditableEnumProperty(
      "Frame", "",
      "Frame whose placement is computed from the selected OCP node state. "
      "The list is filled from the robot description.",
      this, SLOT(recompute()));

  node_index_property_ = new rviz_common::properties::IntProperty(
      "Node index", 0,
      "Index of the OCP node in states_predictions. 0 is x0, the initial state "
      "of the current MPC iteration.",
      this, SLOT(recompute()));
  node_index_property_->setMin(0);

  robot_description_property_ = new rviz_common::properties::RosTopicProperty(
      "Robot Description Topic", "/robot_description", "std_msgs/msg/String",
      "Topic with the URDF used by agimus_controller (transient local).", this,
      SLOT(updateRobotDescriptionTopic()));

  free_flyer_property_ = new rviz_common::properties::BoolProperty(
      "Free flyer", false,
      "Must match the agimus_controller 'free_flyer' parameter.", this,
      SLOT(reloadModel()));

  base_frame_property_ = new rviz_common::properties::StringProperty(
      "Model base frame", "",
      "TF frame in which pinocchio placements are expressed. Empty: URDF root "
      "link. Required with a free flyer.",
      this);

  moving_joints_property_ = new rviz_common::properties::StringProperty(
      "Moving joints", "",
      "Comma/space separated MPC moving joints. Empty: read the "
      "'moving_joint_names' parameter of the node below.",
      this, SLOT(updateMovingJoints()));

  moving_joints_node_property_ = new rviz_common::properties::StringProperty(
      "Moving joints node", "linear_feedback_controller",
      "Node holding the 'moving_joint_names' parameter (same source as "
      "agimus_controller).",
      moving_joints_property_, SLOT(updateMovingJoints()), this);

  locked_source_property_ = new rviz_common::properties::EnumProperty(
      "Locked joints", "Neutral (MPC model)",
      "Values of the joints that are not moving in the MPC. agimus_controller "
      "locks them at their neutral value; 'Joint states' uses the measured "
      "values instead.",
      this, SLOT(updateLockedJointsSource()));
  locked_source_property_->addOption("Neutral (MPC model)", kLockedNeutral);
  locked_source_property_->addOption("Joint states", kLockedJointStates);

  joint_states_property_ = new rviz_common::properties::RosTopicProperty(
      "Joint States Topic", "/joint_states", "sensor_msgs/msg/JointState",
      "Joint states used for locked joints.", locked_source_property_,
      SLOT(updateLockedJointsSource()), this);

  axes_length_property_ = new rviz_common::properties::FloatProperty(
      "Length", 0.15f, "Length of each axis, in meters.", this,
      SLOT(updateAxesGeometry()));
  axes_length_property_->setMin(0.0001f);
  axes_radius_property_ = new rviz_common::properties::FloatProperty(
      "Radius", 0.01f, "Radius of each axis, in meters.", this,
      SLOT(updateAxesGeometry()));
  axes_radius_property_->setMin(0.0001f);

  show_horizon_property_ = new rviz_common::properties::BoolProperty(
      "Show horizon", true,
      "Also draw the frame position at every node of states_predictions, from "
      "green (first node) to red (last node).",
      this, SLOT(updateHorizonVisibility()));
  sphere_diameter_property_ = new rviz_common::properties::FloatProperty(
      "Sphere diameter", 0.01f,
      "Diameter of the horizon spheres, in meters (0.01 = HPP path markers).",
      show_horizon_property_);
  sphere_diameter_property_->setMin(0.0001f);
  sphere_alpha_property_ = new rviz_common::properties::FloatProperty(
      "Sphere alpha", 0.5f,
      "Opacity of the first horizon sphere (0 transparent, 1 opaque).",
      show_horizon_property_);
  sphere_alpha_property_->setMin(0.0f);
  sphere_alpha_property_->setMax(1.0f);
  sphere_end_alpha_property_ = new rviz_common::properties::FloatProperty(
      "Sphere end alpha", 0.05f,
      "Opacity of the last horizon sphere; opacity fades linearly along the "
      "horizon.",
      show_horizon_property_);
  sphere_end_alpha_property_->setMin(0.0f);
  sphere_end_alpha_property_->setMax(1.0f);

  show_reference_property_ = new rviz_common::properties::BoolProperty(
      "Show reference", true,
      "Draw the reference placement of the frame for x0: the MpcInput whose id "
      "is MpcDebug.trajectory_point_id (semi-transparent axes).",
      this, SLOT(updateReference()));
  mpc_input_property_ = new rviz_common::properties::RosTopicProperty(
      "MPC Input Topic", "/mpc_input", "agimus_msgs/msg/MpcInput",
      "MPC references (subscribed best effort, buffered by id).",
      show_reference_property_, SLOT(updateReference()), this);
  reference_source_property_ = new rviz_common::properties::EnumProperty(
      "Reference source", "Auto",
      "Auto: the ee_inputs pose when the frame is an MPC end effector, "
      "otherwise "
      "forward kinematics of the reference configuration q.",
      show_reference_property_, SLOT(recompute()), this);
  reference_source_property_->addOption("Auto", kReferenceAuto);
  reference_source_property_->addOption("Configuration (FK of q)",
                                        kReferenceConfiguration);
  reference_source_property_->addOption("End-effector input",
                                        kReferenceEndEffector);
  reference_alpha_property_ = new rviz_common::properties::FloatProperty(
      "Reference alpha", 0.4f, "Opacity of the reference axes.",
      show_reference_property_, SLOT(updateAxesGeometry()), this);
  reference_alpha_property_->setMin(0.0f);
  reference_alpha_property_->setMax(1.0f);
  show_reference_horizon_property_ = new rviz_common::properties::BoolProperty(
      "Show reference horizon", true,
      "Draw the reference placement of the frame at every OCP node as cubes, "
      "with "
      "the same colors as the predicted horizon spheres (node k: reference id "
      "trajectory_point_id + offset k from the controller "
      "ocp.dt_factor_n_seq).",
      show_reference_property_, SLOT(recompute()), this);
  controller_node_property_ = new rviz_common::properties::StringProperty(
      "Controller node", "agimus_controller_node",
      "Node holding ocp.dt_factor_n_seq (OCP node spacing in trajectory "
      "points).",
      show_reference_horizon_property_, SLOT(updateControllerNode()), this);
  show_ghost_property_ = new rviz_common::properties::BoolProperty(
      "Show ghost robot", true,
      "Draw the robot in the x0 reference configuration (MpcInput q), locked "
      "joints as for the frame.",
      show_reference_property_, SLOT(updateGhost()), this);
  ghost_alpha_property_ = new rviz_common::properties::FloatProperty(
      "Ghost alpha", 0.3f, "Opacity of the ghost robot.", show_ghost_property_,
      SLOT(updateGhost()), this);
  ghost_alpha_property_->setMin(0.0f);
  ghost_alpha_property_->setMax(1.0f);
}

X0FrameDisplay::~X0FrameDisplay() = default;

void X0FrameDisplay::onInitialize() {
  RTDClass::onInitialize();

  // agimus_controller publishes MpcDebug with BEST_EFFORT reliability; a
  // RELIABLE subscription would never connect. A saved config still wins
  // since it is loaded after onInitialize().
  if (auto* reliability = topic_property_->subProp("Reliability Policy")) {
    reliability->setValue("Best Effort");
  }
  topic_property_->setValue("/mpc_debug");

  robot_description_property_->initialize(rviz_ros_node_);
  joint_states_property_->initialize(rviz_ros_node_);
  joint_states_property_->setHidden(!useJointStates());

  axes_ = std::make_unique<rviz_rendering::Axes>(
      scene_manager_, scene_node_, axes_length_property_->getFloat(),
      axes_radius_property_->getFloat());
  axes_->getSceneNode()->setVisible(false);

  mpc_input_property_->initialize(rviz_ros_node_);
  reference_axes_ = std::make_unique<rviz_rendering::Axes>(
      scene_manager_, scene_node_, axes_length_property_->getFloat(),
      axes_radius_property_->getFloat());
  updateAxesGeometry();
  reference_axes_->getSceneNode()->setVisible(false);

  ghost_ = std::make_unique<rviz_default_plugins::robot::Robot>(
      scene_node_, context_, "MPC reference ghost", show_ghost_property_);
  ghost_->setVisible(false);
  ghost_->setAlpha(ghost_alpha_property_->getFloat());
}

void X0FrameDisplay::onEnable() {
  RTDClass::onEnable();
  subscribeRobotDescription();
  subscribeJointStates();
  subscribeMpcInput();
}

void X0FrameDisplay::onDisable() {
  RTDClass::onDisable();
  robot_description_sub_.reset();
  joint_states_sub_.reset();
  mpc_input_sub_.reset();
  references_.clear();
  moving_joints_parameters_.reset();
  horizon_parameters_.reset();
  hideAll();
}

void X0FrameDisplay::reset() {
  RTDClass::reset();
  last_msg_.reset();
  pose_.reset();
  horizon_.clear();
  references_.clear();
  reference_pose_.reset();
  reference_horizon_.clear();
  ghost_links_.clear();
  hideAll();
}

void X0FrameDisplay::hideAll() {
  if (axes_) {
    axes_->getSceneNode()->setVisible(false);
  }
  if (reference_axes_) {
    reference_axes_->getSceneNode()->setVisible(false);
  }
  updateTrail(horizon_spheres_, {}, false, false);
  updateTrail(reference_cubes_, {}, false, true);
  if (ghost_) {
    ghost_->setVisible(false);
  }
}

void X0FrameDisplay::updateGhost() {
  ghost_alpha_property_->setHidden(!show_ghost_property_->getBool());
  if (ghost_) {
    ghost_->setAlpha(ghost_alpha_property_->getFloat());
  }
  recompute();
}

void X0FrameDisplay::updateControllerNode() {
  horizon_indices_.clear();
  horizon_parameters_.reset();
  recompute();
}

void X0FrameDisplay::updateReference() {
  const bool show = show_reference_property_->getBool();
  mpc_input_property_->setHidden(!show);
  reference_source_property_->setHidden(!show);
  reference_alpha_property_->setHidden(!show);
  show_reference_horizon_property_->setHidden(!show);
  show_ghost_property_->setHidden(!show);
  subscribeMpcInput();
  recompute();
}

void X0FrameDisplay::subscribeMpcInput() {
  mpc_input_sub_.reset();
  references_.clear();
  deleteStatus("Reference");
  if (!isEnabled() || !show_reference_property_->getBool()) {
    return;
  }
  const std::string topic = mpc_input_property_->getTopicStd();
  try {
    auto node = rviz_ros_node_.lock()->get_raw_node();
    // References come in bursts at 200 Hz while the rviz executor takes about
    // one message per frame: the subscription is drained with take() in
    // drainMpcInput() instead.
    mpc_input_callback_group_ = node->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive, false);
    rclcpp::SubscriptionOptions options;
    options.callback_group = mpc_input_callback_group_;
    mpc_input_sub_ = node->create_subscription<agimus_msgs::msg::MpcInput>(
        topic, rclcpp::QoS(rclcpp::KeepLast(2000)).best_effort(),
        [](const agimus_msgs::msg::MpcInput::ConstSharedPtr) {}, options);
    setStatus(StatusProperty::Warn, "Reference",
              QString("Waiting for ") + topic.c_str());
  } catch (const std::exception& e) {
    setStatus(StatusProperty::Error, "Reference",
              QString("Cannot subscribe: ") + e.what());
  }
}

void X0FrameDisplay::drainMpcInput() {
  if (!mpc_input_sub_) {
    return;
  }
  agimus_msgs::msg::MpcInput msg;
  rclcpp::MessageInfo info;
  while (mpc_input_sub_->take(msg, info)) {
    onMpcInput(
        std::make_shared<const agimus_msgs::msg::MpcInput>(std::move(msg)));
    msg = agimus_msgs::msg::MpcInput();
  }
}

void X0FrameDisplay::onMpcInput(
    const agimus_msgs::msg::MpcInput::ConstSharedPtr& msg) {
  // Ids increase by one per point; going back means a new id anchor (the
  // controller clears its buffer in that case too).
  if (!references_.empty() && msg->id < references_.rbegin()->first) {
    if (auto node = rviz_ros_node_.lock()) {
      auto raw = node->get_raw_node();
      RCLCPP_INFO(
          raw->get_logger(),
          "[%s] MpcInput ids went back (%d after %d), clearing %zu references",
          getNameStd().c_str(), msg->id, references_.rbegin()->first,
          references_.size());
    }
    references_.clear();
  }
  references_[msg->id] = msg;
  while (references_.size() > kMaxReferences) {
    references_.erase(references_.begin());
  }
}

void X0FrameDisplay::setReferenceProblem(int level, const QString& text) {
  setStatus(static_cast<StatusProperty::Level>(level), "Reference", text);
  if (auto node = rviz_ros_node_.lock()) {
    auto raw = node->get_raw_node();
    RCLCPP_WARN_THROTTLE(raw->get_logger(), *raw->get_clock(), 5000,
                         "[%s] Reference: %s", getNameStd().c_str(),
                         text.toStdString().c_str());
  }
}

FramePose X0FrameDisplay::referencePlacement(
    const agimus_msgs::msg::MpcInput& input, const std::string& frame,
    QString& used) {
  const int source = reference_source_property_->getOptionInt();
  const agimus_msgs::msg::MpcEEInput* ee = nullptr;
  for (const auto& e : input.ee_inputs) {
    if (e.frame_id == frame) {
      ee = &e;
      break;
    }
  }
  if (source == kReferenceEndEffector ||
      (source == kReferenceAuto && ee != nullptr)) {
    if (ee == nullptr) {
      throw std::runtime_error("Frame '" + frame +
                               "' is not an MPC end-effector input");
    }
    FramePose pose;
    pose.translation = {ee->pose.position.x, ee->pose.position.y,
                        ee->pose.position.z};
    pose.rotation =
        Eigen::Quaterniond(ee->pose.orientation.w, ee->pose.orientation.x,
                           ee->pose.orientation.y, ee->pose.orientation.z)
            .normalized();
    used = "ee_inputs pose";
    return pose;
  }
  const Eigen::Map<const Eigen::VectorXd> q(
      input.q.data(), static_cast<Eigen::Index>(input.q.size()));
  used = "FK of q";
  return model_.computeFramePlacement(frame, q);
}

void X0FrameDisplay::computeReference(const std::string& frame) {
  reference_pose_.reset();
  reference_horizon_.clear();
  ghost_links_.clear();
  if (!show_reference_property_->getBool() || !last_msg_) {
    return;
  }
  const int32_t id = last_msg_->trajectory_point_id;
  // References older than the current MPC point are never needed again.
  references_.erase(references_.begin(), references_.lower_bound(id));
  const auto it = references_.find(id);
  if (it == references_.end()) {
    setReferenceProblem(
        StatusProperty::Warn,
        references_.empty()
            ? QString("No MpcInput buffered for trajectory point id %1").arg(id)
            : QString("No MpcInput with id %1 (buffered ids %2..%3)")
                  .arg(id)
                  .arg(references_.begin()->first)
                  .arg(references_.rbegin()->first));
    return;
  }
  const auto& input = *it->second;
  QString used;
  try {
    reference_pose_ = referencePlacement(input, frame, used);
    if (show_ghost_property_->getBool()) {
      const Eigen::Map<const Eigen::VectorXd> q(
          input.q.data(), static_cast<Eigen::Index>(input.q.size()));
      ghost_links_ = model_.computeBodyPlacements(q);
    }
  } catch (const std::exception& e) {
    reference_pose_.reset();
    ghost_links_.clear();
    setReferenceProblem(StatusProperty::Error, e.what());
    return;
  }

  QString horizon_text;
  if (show_reference_horizon_property_->getBool()) {
    if (horizon_indices_.empty()) {
      horizon_text =
          QString(", reference horizon: waiting for /%1 ocp.dt_factor_n_seq")
              .arg(controller_node_property_->getString());
    } else {
      std::size_t found = 0;
      reference_horizon_.reserve(horizon_indices_.size());
      for (const int offset : horizon_indices_) {
        const auto jt = references_.find(id + offset);
        if (jt == references_.end()) {
          reference_horizon_.emplace_back(std::nullopt);
          continue;
        }
        QString unused;
        try {
          reference_horizon_.emplace_back(
              referencePlacement(*jt->second, frame, unused));
          ++found;
        } catch (const std::exception&) {
          reference_horizon_.emplace_back(std::nullopt);
        }
      }
      horizon_text = QString(", reference horizon %1/%2 nodes (ids +0..+%3)")
                         .arg(found)
                         .arg(horizon_indices_.size())
                         .arg(horizon_indices_.back());
    }
  }
  setStatus(
      StatusProperty::Ok, "Reference",
      QString("id %1 matched (%2), buffered ids %3..%4 (%5 points ahead)%6")
          .arg(id)
          .arg(used)
          .arg(references_.begin()->first)
          .arg(references_.rbegin()->first)
          .arg(references_.rbegin()->first - id)
          .arg(horizon_text));
}

void X0FrameDisplay::updateHorizonVisibility() {
  const bool show = show_horizon_property_->getBool();
  sphere_diameter_property_->setHidden(!show);
  sphere_alpha_property_->setHidden(!show);
  sphere_end_alpha_property_->setHidden(!show);
  recompute();
}

bool X0FrameDisplay::useJointStates() const {
  return locked_source_property_->getOptionInt() == kLockedJointStates;
}

void X0FrameDisplay::subscribeRobotDescription() {
  robot_description_sub_.reset();
  if (!isEnabled()) {
    return;
  }
  const std::string topic = robot_description_property_->getTopicStd();
  if (topic.empty()) {
    setStatus(StatusProperty::Error, "Model", "No robot description topic");
    return;
  }
  try {
    auto node = rviz_ros_node_.lock()->get_raw_node();
    robot_description_sub_ = node->create_subscription<std_msgs::msg::String>(
        topic, rclcpp::QoS(1).transient_local().reliable(),
        [this](const std_msgs::msg::String::ConstSharedPtr msg) {
          onRobotDescription(msg);
        });
    if (robot_description_.empty()) {
      setStatus(StatusProperty::Warn, "Model",
                QString("Waiting for ") + topic.c_str());
    }
  } catch (const std::exception& e) {
    setStatus(StatusProperty::Error, "Model",
              QString("Cannot subscribe: ") + e.what());
  }
}

void X0FrameDisplay::subscribeJointStates() {
  joint_states_sub_.reset();
  deleteStatus("Joint states");
  if (!isEnabled() || !useJointStates()) {
    return;
  }
  const std::string topic = joint_states_property_->getTopicStd();
  try {
    auto node = rviz_ros_node_.lock()->get_raw_node();
    joint_states_sub_ = node->create_subscription<sensor_msgs::msg::JointState>(
        topic, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::JointState::ConstSharedPtr msg) {
          onJointState(msg);
        });
    setStatus(StatusProperty::Warn, "Joint states",
              QString("Waiting for ") + topic.c_str());
  } catch (const std::exception& e) {
    setStatus(StatusProperty::Error, "Joint states",
              QString("Cannot subscribe: ") + e.what());
  }
}

void X0FrameDisplay::updateRobotDescriptionTopic() {
  robot_description_.clear();
  subscribeRobotDescription();
}

void X0FrameDisplay::onRobotDescription(
    const std_msgs::msg::String::ConstSharedPtr& msg) {
  if (msg->data == robot_description_) {
    return;
  }
  robot_description_ = msg->data;
  reloadModel();
}

void X0FrameDisplay::reloadModel() {
  if (robot_description_.empty()) {
    return;
  }
  try {
    model_.loadUrdf(robot_description_, free_flyer_property_->getBool());
    setStatus(StatusProperty::Ok, "Model",
              QString("Loaded, %1 frames, root link '%2'")
                  .arg(model_.frameNames().size())
                  .arg(model_.rootLinkName().c_str()));
  } catch (const std::exception& e) {
    setStatus(StatusProperty::Error, "Model",
              QString("Failed to parse URDF: ") + e.what());
    return;
  }
  if (ghost_) {
    urdf::Model urdf_model;
    if (urdf_model.initString(robot_description_)) {
      ghost_->load(urdf_model, true, false, false, false);
      ghost_->setAlpha(ghost_alpha_property_->getFloat());
      ghost_->setVisible(false);
    } else {
      setStatus(StatusProperty::Warn, "Model",
                "urdf::Model could not parse the description (no ghost)");
    }
  }
  refreshFrameOptions();
  applyMovingJoints();
}

void X0FrameDisplay::refreshFrameOptions() {
  auto names = model_.frameNames();
  std::sort(names.begin(), names.end());
  frame_property_->clearOptions();
  for (const auto& name : names) {
    frame_property_->addOptionStd(name);
  }
}

void X0FrameDisplay::updateMovingJoints() {
  // Changing the source node forces a new parameter request.
  parameter_moving_joints_.clear();
  moving_joints_parameters_.reset();
  applyMovingJoints();
}

void X0FrameDisplay::applyMovingJoints() {
  auto names = splitJointList(moving_joints_property_->getStdString());
  const bool from_parameter = names.empty();
  if (from_parameter) {
    names = parameter_moving_joints_;
  }
  if (names.empty()) {
    setStatus(StatusProperty::Warn, "Moving joints",
              QString("Waiting for parameter /%1 moving_joint_names")
                  .arg(moving_joints_node_property_->getString()));
    recompute();
    return;
  }
  if (!model_.hasModel()) {
    recompute();
    return;
  }
  try {
    model_.setMovingJoints(names);
    setStatus(StatusProperty::Ok, "Moving joints",
              QString("%1 (nq=%2, from %3): %4")
                  .arg(model_.movingJointsInStateOrder().size())
                  .arg(model_.reducedNq())
                  .arg(from_parameter ? "parameter" : "property")
                  .arg(join(model_.movingJointsInStateOrder()).c_str()));
  } catch (const std::exception& e) {
    setStatus(StatusProperty::Error, "Moving joints", e.what());
  }
  recompute();
}

void X0FrameDisplay::updateLockedJointsSource() {
  joint_states_property_->setHidden(!useJointStates());
  if (!useJointStates()) {
    model_.setLockedJointsToNeutral();
  }
  subscribeJointStates();
  recompute();
}

void X0FrameDisplay::onJointState(
    const sensor_msgs::msg::JointState::ConstSharedPtr& msg) {
  if (!useJointStates() || !model_.hasModel()) {
    return;
  }
  const auto updated =
      model_.setLockedJointsFromJointState(msg->name, msg->position);
  setStatus(StatusProperty::Ok, "Joint states",
            QString("%1 locked joints taken from joint states").arg(updated));
}

void X0FrameDisplay::updateAxesGeometry() {
  if (axes_) {
    axes_->set(axes_length_property_->getFloat(),
               axes_radius_property_->getFloat());
  }
  if (reference_axes_) {
    reference_axes_->set(axes_length_property_->getFloat(),
                         axes_radius_property_->getFloat());
    const float a = reference_alpha_property_->getFloat();
    reference_axes_->setXColor(Ogre::ColourValue(1.0f, 0.0f, 0.0f, a));
    reference_axes_->setYColor(Ogre::ColourValue(0.0f, 1.0f, 0.0f, a));
    reference_axes_->setZColor(Ogre::ColourValue(0.0f, 0.0f, 1.0f, a));
  }
}

void X0FrameDisplay::processMessage(
    agimus_msgs::msg::MpcDebug::ConstSharedPtr msg) {
  // Make sure the reference for this trajectory point id is buffered.
  drainMpcInput();
  last_msg_ = msg;
  recompute();
}

void X0FrameDisplay::recompute() {
  pose_.reset();
  horizon_.clear();
  reference_pose_.reset();
  reference_horizon_.clear();
  ghost_links_.clear();
  if (!last_msg_ || !model_.hasModel() || !model_.hasMovingJoints()) {
    return;
  }
  const std::string frame = frame_property_->getStdString();
  if (frame.empty()) {
    setStatus(StatusProperty::Warn, "Frame", "Select a frame");
    return;
  }
  computeReference(frame);

  // states_predictions is a row-major (n_nodes x state_dim) matrix
  // (linear_feedback_controller_msgs matrix_numpy_to_msg).
  const auto& states = last_msg_->states_predictions;
  std::size_t rows = 1;
  std::size_t cols = states.data.size();
  if (states.layout.dim.size() >= 2) {
    rows = states.layout.dim[0].size;
    cols = states.layout.dim[1].size;
  }
  const std::size_t offset = states.layout.data_offset;
  const std::size_t node =
      static_cast<std::size_t>(node_index_property_->getInt());
  if (cols == 0 || rows == 0 || offset + rows * cols > states.data.size()) {
    setStatus(
        StatusProperty::Error, "State",
        QString("Inconsistent states_predictions layout (%1x%2, %3 values)")
            .arg(rows)
            .arg(cols)
            .arg(states.data.size()));
    return;
  }
  if (node >= rows) {
    setStatus(
        StatusProperty::Error, "State",
        QString("Node index %1 out of range (%2 nodes)").arg(node).arg(rows));
    return;
  }

  const Eigen::Map<const Eigen::VectorXd> state(
      states.data.data() + offset + node * cols,
      static_cast<Eigen::Index>(cols));
  try {
    pose_ = model_.computeFramePlacement(frame, state);
  } catch (const std::exception& e) {
    setStatus(StatusProperty::Error, "Frame", e.what());
    return;
  }
  setStatus(StatusProperty::Ok, "State",
            QString("Node %1/%2, state dim %3, trajectory point id %4")
                .arg(node)
                .arg(rows)
                .arg(cols)
                .arg(last_msg_->trajectory_point_id));

  const auto& t = pose_->translation;
  const auto& r = pose_->rotation;
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(4) << "xyz [" << t.x() << ", " << t.y()
     << ", " << t.z() << "] quat xyzw [" << r.x() << ", " << r.y() << ", "
     << r.z() << ", " << r.w() << "] in '" << baseFrame() << "'";
  if (reference_pose_) {
    ss << ", x0 to reference " << (t - reference_pose_->translation).norm()
       << " m";
  }
  setStatus(StatusProperty::Ok, "Frame", ss.str().c_str());

  if (show_horizon_property_->getBool()) {
    horizon_.reserve(rows);
    try {
      for (std::size_t i = 0; i < rows; ++i) {
        const Eigen::Map<const Eigen::VectorXd> node_state(
            states.data.data() + offset + i * cols,
            static_cast<Eigen::Index>(cols));
        horizon_.push_back(model_.computeFramePlacement(frame, node_state));
      }
    } catch (const std::exception& e) {
      horizon_.clear();
      setStatus(StatusProperty::Error, "Horizon", e.what());
      return;
    }
    deleteStatus("Horizon");
  }
}

void X0FrameDisplay::updateTrail(
    std::vector<std::unique_ptr<rviz_rendering::Shape>>& pool,
    const std::vector<std::optional<FramePose>>& poses, bool visible,
    bool cubes) {
  if (!visible) {
    for (auto& shape : pool) {
      shape->getRootNode()->setVisible(false);
    }
    return;
  }
  // Reuse the shapes between messages; only grow or shrink the pool.
  if (pool.size() > poses.size()) {
    pool.resize(poses.size());
  }
  while (pool.size() < poses.size()) {
    pool.push_back(std::make_unique<rviz_rendering::Shape>(
        cubes ? rviz_rendering::Shape::Cube : rviz_rendering::Shape::Sphere,
        scene_manager_, scene_node_));
  }
  const float size = sphere_diameter_property_->getFloat();
  const float start_alpha = sphere_alpha_property_->getFloat();
  const float end_alpha = sphere_end_alpha_property_->getFloat();
  const std::size_t n = poses.size();
  for (std::size_t i = 0; i < n; ++i) {
    auto& shape = pool[i];
    if (!poses[i]) {
      shape->getRootNode()->setVisible(false);
      continue;
    }
    // Node i has the same color in every trail: green and most opaque at the
    // first node, red and most transparent at the last one.
    const float s =
        n > 1 ? static_cast<float>(i) / static_cast<float>(n - 1) : 0.0f;
    const auto& t = poses[i]->translation;
    shape->setPosition(Ogre::Vector3(t.x(), t.y(), t.z()));
    shape->setScale(Ogre::Vector3(size, size, size));
    shape->setColor(s, 1.0f - s, 0.0f,
                    start_alpha + s * (end_alpha - start_alpha));
    shape->getRootNode()->setVisible(true);
  }
}

std::string X0FrameDisplay::baseFrame() const {
  const std::string frame = base_frame_property_->getStdString();
  return frame.empty() ? model_.rootLinkName() : frame;
}

void X0FrameDisplay::update(float wall_dt, float /*ros_dt*/) {
  drainMpcInput();
  auto node_abstraction = rviz_ros_node_.lock();
  const auto node =
      node_abstraction ? node_abstraction->get_raw_node() : nullptr;

  if (moving_joints_property_->getStdString().empty() &&
      parameter_moving_joints_.empty()) {
    const std::string source = moving_joints_node_property_->getStdString();
    if (source.empty()) {
      setStatus(StatusProperty::Error, "Moving joints",
                "No moving joints and no source node");
    } else if (auto params =
                   moving_joints_parameters_.poll(node, source, wall_dt)) {
      if (!params->empty() &&
          (*params)[0].get_type() ==
              rclcpp::ParameterType::PARAMETER_STRING_ARRAY) {
        parameter_moving_joints_ = (*params)[0].as_string_array();
      }
      if (parameter_moving_joints_.empty()) {
        setStatus(
            StatusProperty::Warn, "Moving joints",
            QString("/%1 has no string array parameter 'moving_joint_names'")
                .arg(moving_joints_node_property_->getString()));
      } else {
        applyMovingJoints();
      }
    }
  }

  if (show_reference_property_->getBool() &&
      show_reference_horizon_property_->getBool() && horizon_indices_.empty()) {
    if (auto params = horizon_parameters_.poll(
            node, controller_node_property_->getStdString(), wall_dt)) {
      try {
        horizon_indices_ = horizonIndicesFromParameters(*params);
        deleteStatus("Reference horizon");
      } catch (const std::exception& e) {
        setStatus(StatusProperty::Warn, "Reference horizon", e.what());
      }
    }
  }

  if (!axes_) {
    return;
  }
  const bool show_horizon =
      show_horizon_property_->getBool() && !horizon_.empty();
  const bool show_reference_horizon =
      show_reference_property_->getBool() &&
      show_reference_horizon_property_->getBool() &&
      !reference_horizon_.empty();
  const bool show_ghost = show_reference_property_->getBool() &&
                          show_ghost_property_->getBool() &&
                          !ghost_links_.empty();
  if (!pose_ && !show_horizon && !reference_pose_ && !show_reference_horizon &&
      !show_ghost) {
    hideAll();
    return;
  }
  const std::string base = baseFrame();
  if (base.empty()) {
    setStatus(StatusProperty::Error, "Transform", "Set 'Model base frame'");
    hideAll();
    return;
  }
  Ogre::Vector3 position;
  Ogre::Quaternion orientation;
  if (!context_->getFrameManager()->getTransform(base, position, orientation)) {
    setStatus(StatusProperty::Error, "Transform",
              QString("No transform from '%1' to '%2'")
                  .arg(base.c_str())
                  .arg(fixed_frame_));
    hideAll();
    return;
  }
  setStatus(StatusProperty::Ok, "Transform", "OK");
  scene_node_->setPosition(position);
  scene_node_->setOrientation(orientation);

  if (pose_) {
    const auto& t = pose_->translation;
    const auto& r = pose_->rotation;
    axes_->setPosition(Ogre::Vector3(t.x(), t.y(), t.z()));
    axes_->setOrientation(Ogre::Quaternion(r.w(), r.x(), r.y(), r.z()));
  }
  axes_->getSceneNode()->setVisible(pose_.has_value());
  if (reference_pose_) {
    const auto& t = reference_pose_->translation;
    const auto& r = reference_pose_->rotation;
    reference_axes_->setPosition(Ogre::Vector3(t.x(), t.y(), t.z()));
    reference_axes_->setOrientation(
        Ogre::Quaternion(r.w(), r.x(), r.y(), r.z()));
  }
  reference_axes_->getSceneNode()->setVisible(reference_pose_.has_value());
  updateTrail(horizon_spheres_, horizon_, show_horizon, false);
  updateTrail(reference_cubes_, reference_horizon_, show_reference_horizon,
              true);
  if (ghost_) {
    if (show_ghost) {
      ghost_->update(PlacementLinkUpdater(ghost_links_));
    }
    ghost_->setVisible(show_ghost);
  }
}

}  // namespace agimus_demos_rviz_plugins

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(agimus_demos_rviz_plugins::X0FrameDisplay,
                       rviz_common::Display)
