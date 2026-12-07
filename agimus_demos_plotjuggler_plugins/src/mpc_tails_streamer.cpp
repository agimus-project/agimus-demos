#include "agimus_demos_plotjuggler_plugins/mpc_tails_streamer.hpp"

#include <unistd.h>

#include <QCheckBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDomDocument>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QSettings>
#include <QVBoxLayout>
#include <algorithm>
#include <chrono>
#include <string>

namespace agimus_demos_plotjuggler_plugins {

namespace {
constexpr char kPrefix[] = "agimus_mpc";
constexpr char kSettingsGroup[] = "AgimusMpcTails";
constexpr char kNodeName[] = "plotjuggler_agimus_mpc_tails";
constexpr std::chrono::seconds kParameterRetryPeriod{1};
// PlotJuggler is notified of new data at most at this period.
constexpr std::chrono::milliseconds kNotifyPeriod{20};
constexpr int kWarnPeriodMs = 5000;

// Color scheme of agimus_controller plot_mpc_results (plot_tails.py): MPC
// command tab10[0], measured state tab10[1], reference tab10[2], predictions
// grey. The joint states get the light tab20 variant of the measured color.
const QColor kCommandColor(31, 119, 180);
const QColor kStateColor(255, 127, 14);
const QColor kMeasuredColor(255, 187, 120);
const QColor kReferenceColor(44, 160, 44);

// Prediction node k of n, shaded as plot_tails.py (Greys_r sampled from 0.1 to
// 1 along the horizon) and fading out.
QColor predictionColor(std::size_t k, std::size_t n) {
  const double s = n > 1 ? static_cast<double>(k) / (n - 1) : 0.0;
  const int level = static_cast<int>(255.0 * (0.1 + 0.75 * s));
  const int alpha = static_cast<int>(255.0 * (1.0 - 0.85 * s));
  return QColor(level, level, level, alpha);
}

// prediction/node_<k>, two digits so that the nodes sort in order.
std::string predictionSeries(std::size_t k) {
  return std::string("prediction/node_") + (k < 10 ? "0" : "") +
         std::to_string(k);
}

const char* quantityName(int quantity) {
  static const char* names[] = {"position", "velocity", "torque"};
  return names[quantity];
}

// Warnings are throttled with a steady clock: with use_sim_time the node
// clock does not move until /clock is published.
rclcpp::Clock& steadyClock() {
  static rclcpp::Clock clock(RCL_STEADY_TIME);
  return clock;
}
}  // namespace

MpcTailsStreamer::MpcTailsStreamer() { loadSettings(); }

MpcTailsStreamer::~MpcTailsStreamer() { shutdown(); }

void MpcTailsStreamer::loadSettings() {
  QSettings settings;
  settings.beginGroup(kSettingsGroup);
  const MpcTailsOptions defaults;
  const auto text = [&settings](const char* key, const std::string& value) {
    return settings.value(key, QString::fromStdString(value))
        .toString()
        .toStdString();
  };
  options_.mpc_debug_topic = text("mpc_debug_topic", defaults.mpc_debug_topic);
  options_.mpc_input_topic = text("mpc_input_topic", defaults.mpc_input_topic);
  options_.joint_states_topic =
      text("joint_states_topic", defaults.joint_states_topic);
  options_.robot_description_topic =
      text("robot_description_topic", defaults.robot_description_topic);
  options_.moving_joints_node =
      text("moving_joints_node", defaults.moving_joints_node);
  options_.controller_node = text("controller_node", defaults.controller_node);
  options_.prediction_period =
      settings.value("prediction_period", defaults.prediction_period)
          .toDouble();
  options_.use_sim_time =
      settings.value("use_sim_time", defaults.use_sim_time).toBool();
  settings.endGroup();
}

void MpcTailsStreamer::saveSettings() const {
  QSettings settings;
  settings.beginGroup(kSettingsGroup);
  settings.setValue("mpc_debug_topic",
                    QString::fromStdString(options_.mpc_debug_topic));
  settings.setValue("mpc_input_topic",
                    QString::fromStdString(options_.mpc_input_topic));
  settings.setValue("joint_states_topic",
                    QString::fromStdString(options_.joint_states_topic));
  settings.setValue("robot_description_topic",
                    QString::fromStdString(options_.robot_description_topic));
  settings.setValue("moving_joints_node",
                    QString::fromStdString(options_.moving_joints_node));
  settings.setValue("controller_node",
                    QString::fromStdString(options_.controller_node));
  settings.setValue("prediction_period", options_.prediction_period);
  settings.setValue("use_sim_time", options_.use_sim_time);
  settings.endGroup();
}

bool MpcTailsStreamer::xmlSaveState(QDomDocument& doc,
                                    QDomElement& parent_element) const {
  QDomElement options = doc.createElement("options");
  options.setAttribute("mpc_debug_topic",
                       QString::fromStdString(options_.mpc_debug_topic));
  options.setAttribute("mpc_input_topic",
                       QString::fromStdString(options_.mpc_input_topic));
  options.setAttribute("joint_states_topic",
                       QString::fromStdString(options_.joint_states_topic));
  options.setAttribute(
      "robot_description_topic",
      QString::fromStdString(options_.robot_description_topic));
  options.setAttribute("moving_joints_node",
                       QString::fromStdString(options_.moving_joints_node));
  options.setAttribute("controller_node",
                       QString::fromStdString(options_.controller_node));
  options.setAttribute("prediction_period", options_.prediction_period);
  options.setAttribute("use_sim_time", options_.use_sim_time ? 1 : 0);
  parent_element.appendChild(options);
  return true;
}

bool MpcTailsStreamer::xmlLoadState(const QDomElement& parent_element) {
  const QDomElement options = parent_element.firstChildElement("options");
  if (options.isNull()) {
    return false;
  }
  const auto text = [&options](const char* key, std::string& value) {
    if (options.hasAttribute(key)) {
      value = options.attribute(key).toStdString();
    }
  };
  text("mpc_debug_topic", options_.mpc_debug_topic);
  text("mpc_input_topic", options_.mpc_input_topic);
  text("joint_states_topic", options_.joint_states_topic);
  text("robot_description_topic", options_.robot_description_topic);
  text("moving_joints_node", options_.moving_joints_node);
  text("controller_node", options_.controller_node);
  if (options.hasAttribute("prediction_period")) {
    options_.prediction_period =
        options.attribute("prediction_period").toDouble();
  }
  if (options.hasAttribute("use_sim_time")) {
    options_.use_sim_time = options.attribute("use_sim_time").toInt() != 0;
  }
  saveSettings();
  return true;
}

bool MpcTailsStreamer::editOptions() {
  QDialog dialog;
  dialog.setWindowTitle("Agimus MPC tails");
  auto* layout = new QVBoxLayout(&dialog);
  auto* description = new QLabel(
      "Predicted horizon of agimus_controller (MpcDebug) with the current "
      "state, the measured joint states and the reference (the MpcInput "
      "whose id is MpcDebug.trajectory_point_id).\n"
      "agimus_controller publishes MpcDebug only with publish_debug_data "
      "set to true.");
  description->setWordWrap(true);
  layout->addWidget(description);

  auto* form = new QFormLayout();
  const auto add_line = [&form](const QString& label, const std::string& value,
                                const QString& tooltip) {
    auto* edit = new QLineEdit(QString::fromStdString(value));
    edit->setToolTip(tooltip);
    form->addRow(label, edit);
    return edit;
  };
  auto* mpc_debug = add_line("MPC debug topic", options_.mpc_debug_topic,
                             "agimus_msgs/msg/MpcDebug (best effort).");
  auto* mpc_input =
      add_line("MPC input topic", options_.mpc_input_topic,
               "agimus_msgs/msg/MpcInput references, matched by id. Empty: "
               "no reference.");
  auto* joint_states =
      add_line("Joint states topic", options_.joint_states_topic,
               "Measured joint positions, velocities and efforts. Empty: no "
               "measured state.");
  auto* robot_description =
      add_line("Robot description topic", options_.robot_description_topic,
               "URDF used by agimus_controller, gives the order of the state.");
  auto* moving_joints_node = add_line(
      "Moving joints node", options_.moving_joints_node,
      "Node holding the 'moving_joint_names' parameter (same source as "
      "agimus_controller).");
  auto* controller_node = add_line(
      "Controller node", options_.controller_node,
      "Node holding ocp.dt and ocp.dt_factor_n_seq (time of the OCP nodes).");

  auto* period = new QDoubleSpinBox();
  period->setRange(0.001, 60.0);
  period->setDecimals(3);
  period->setSingleStep(0.05);
  period->setSuffix(" s");
  period->setValue(options_.prediction_period);
  period->setToolTip(
      "One MPC prediction is plotted every period. Old predictions are "
      "kept.");
  form->addRow("Prediction period", period);

  auto* sim_time = new QCheckBox();
  sim_time->setChecked(options_.use_sim_time);
  sim_time->setToolTip("Time stamp the data with /clock.");
  form->addRow("Use sim time", sim_time);
  layout->addLayout(form);

  auto* buttons =
      new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog,
                   &QDialog::accept);
  QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog,
                   &QDialog::reject);
  layout->addWidget(buttons);

  if (dialog.exec() != QDialog::Accepted) {
    return false;
  }
  options_.mpc_debug_topic = mpc_debug->text().trimmed().toStdString();
  options_.mpc_input_topic = mpc_input->text().trimmed().toStdString();
  options_.joint_states_topic = joint_states->text().trimmed().toStdString();
  options_.robot_description_topic =
      robot_description->text().trimmed().toStdString();
  options_.moving_joints_node =
      moving_joints_node->text().trimmed().toStdString();
  options_.controller_node = controller_node->text().trimmed().toStdString();
  options_.prediction_period = period->value();
  options_.use_sim_time = sim_time->isChecked();
  saveSettings();
  return true;
}

bool MpcTailsStreamer::start(QStringList* /*pre_selected_sources*/) {
  if (running_) {
    return true;
  }
  if (!editOptions()) {
    return false;
  }
  startNode();
  return true;
}

bool MpcTailsStreamer::isRunning() const { return running_; }

void MpcTailsStreamer::startNode() {
  if (!rclcpp::ok()) {
    // PlotJuggler handles the signals itself.
    rclcpp::init(0, nullptr, rclcpp::InitOptions(),
                 rclcpp::SignalHandlerOptions::None);
  }
  rclcpp::NodeOptions node_options;
  node_options.parameter_overrides(
      {rclcpp::Parameter("use_sim_time", options_.use_sim_time)});
  // Several PlotJuggler windows may stream at once: one node name each.
  node_ = std::make_shared<rclcpp::Node>(
      std::string(kNodeName) + "_" + std::to_string(::getpid()), node_options);

  layout_ = MpcStateLayout();
  robot_description_.clear();
  moving_joint_names_.clear();
  horizon_indices_.clear();
  ocp_dt_ = 0.0;
  references_.clear();
  decimator_.setPeriod(options_.prediction_period);
  last_time_.reset();
  moving_joints_pending_ = false;
  controller_pending_ = false;
  moving_joints_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
      node_, options_.moving_joints_node);
  controller_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
      node_, options_.controller_node);

  robot_description_sub_ = node_->create_subscription<std_msgs::msg::String>(
      options_.robot_description_topic,
      rclcpp::QoS(1).transient_local().reliable(),
      [this](const std_msgs::msg::String::ConstSharedPtr msg) {
        onRobotDescription(msg);
      });
  // agimus_controller publishes MpcDebug with BEST_EFFORT reliability; a
  // RELIABLE subscription would never connect.
  mpc_debug_sub_ = node_->create_subscription<agimus_msgs::msg::MpcDebug>(
      options_.mpc_debug_topic,
      rclcpp::QoS(rclcpp::KeepLast(100)).best_effort(),
      [this](const agimus_msgs::msg::MpcDebug::ConstSharedPtr msg) {
        onMpcDebug(msg);
      });
  if (!options_.mpc_input_topic.empty()) {
    mpc_input_callback_group_ = node_->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive, false);
    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = mpc_input_callback_group_;
    mpc_input_sub_ = node_->create_subscription<agimus_msgs::msg::MpcInput>(
        options_.mpc_input_topic,
        rclcpp::QoS(rclcpp::KeepLast(2000)).best_effort(),
        [](const agimus_msgs::msg::MpcInput::ConstSharedPtr) {}, sub_options);
  }
  if (!options_.joint_states_topic.empty()) {
    joint_states_sub_ =
        node_->create_subscription<sensor_msgs::msg::JointState>(
            options_.joint_states_topic, rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::JointState::ConstSharedPtr msg) {
              onJointState(msg);
            });
  }
  parameters_timer_ = node_->create_wall_timer(
      kParameterRetryPeriod, [this]() { requestParameters(); });
  notify_timer_ = node_->create_wall_timer(kNotifyPeriod, [this]() {
    if (data_dirty_.exchange(false)) {
      emit dataReceived();
    }
  });
  requestParameters();

  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  running_ = true;
  spin_thread_ = std::thread([this]() { executor_->spin(); });
  RCLCPP_INFO(
      node_->get_logger(), "Streaming %s (references %s, joint states %s)",
      options_.mpc_debug_topic.c_str(),
      options_.mpc_input_topic.empty() ? "disabled"
                                       : options_.mpc_input_topic.c_str(),
      options_.joint_states_topic.empty()
          ? "disabled"
          : options_.joint_states_topic.c_str());
}

void MpcTailsStreamer::shutdown() {
  if (!running_) {
    return;
  }
  executor_->cancel();
  if (spin_thread_.joinable()) {
    spin_thread_.join();
  }
  executor_.reset();
  parameters_timer_.reset();
  notify_timer_.reset();
  robot_description_sub_.reset();
  mpc_debug_sub_.reset();
  mpc_input_sub_.reset();
  mpc_input_callback_group_.reset();
  joint_states_sub_.reset();
  moving_joints_client_.reset();
  controller_client_.reset();
  node_.reset();
  running_ = false;
}

void MpcTailsStreamer::requestParameters() {
  if (moving_joint_names_.empty() && !moving_joints_pending_ &&
      moving_joints_client_->service_is_ready()) {
    moving_joints_pending_ = true;
    moving_joints_client_->get_parameters(
        {"moving_joint_names"},
        [this](std::shared_future<std::vector<rclcpp::Parameter>> future) {
          moving_joints_pending_ = false;
          try {
            onMovingJoints(future.get());
          } catch (const std::exception& e) {
            RCLCPP_WARN(node_->get_logger(), "moving_joint_names: %s",
                        e.what());
          }
        });
  }
  if (horizon_indices_.empty() && !controller_pending_ &&
      controller_client_->service_is_ready()) {
    controller_pending_ = true;
    controller_client_->get_parameters(
        {"ocp.dt", "ocp.dt_factor_n_seq.factors",
         "ocp.dt_factor_n_seq.n_steps"},
        [this](std::shared_future<std::vector<rclcpp::Parameter>> future) {
          controller_pending_ = false;
          try {
            onControllerParameters(future.get());
          } catch (const std::exception& e) {
            RCLCPP_WARN(node_->get_logger(), "/%s OCP parameters: %s",
                        options_.controller_node.c_str(), e.what());
          }
        });
  }
}

void MpcTailsStreamer::onMovingJoints(
    const std::vector<rclcpp::Parameter>& params) {
  if (params.size() != 1 ||
      params[0].get_type() != rclcpp::ParameterType::PARAMETER_STRING_ARRAY ||
      params[0].as_string_array().empty()) {
    throw std::runtime_error("/" + options_.moving_joints_node +
                             " has no string array parameter "
                             "'moving_joint_names'");
  }
  moving_joint_names_ = params[0].as_string_array();
  updateLayout();
}

void MpcTailsStreamer::onControllerParameters(
    const std::vector<rclcpp::Parameter>& params) {
  if (params.size() != 3 ||
      params[0].get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
      params[1].get_type() != rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY ||
      params[2].get_type() != rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
    throw std::runtime_error(
        "ocp.dt (double) and ocp.dt_factor_n_seq.{factors,n_steps} (integer "
        "arrays) not found");
  }
  const double dt = params[0].as_double();
  if (dt <= 0.0) {
    throw std::runtime_error("ocp.dt must be positive");
  }
  horizon_indices_ = horizonIndices(params[1].as_integer_array(),
                                    params[2].as_integer_array());
  ocp_dt_ = dt;
  RCLCPP_INFO(
      node_->get_logger(), "OCP horizon: %zu nodes over %.3f s (ocp.dt %.4f s)",
      horizon_indices_.size(), horizon_indices_.back() * ocp_dt_, ocp_dt_);
}

void MpcTailsStreamer::onRobotDescription(
    const std_msgs::msg::String::ConstSharedPtr& msg) {
  if (msg->data == robot_description_) {
    return;
  }
  robot_description_ = msg->data;
  try {
    layout_.loadUrdf(robot_description_);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to parse URDF: %s", e.what());
    return;
  }
  updateLayout();
}

void MpcTailsStreamer::updateLayout() {
  if (!layout_.hasModel() || moving_joint_names_.empty()) {
    return;
  }
  try {
    layout_.setMovingJoints(moving_joint_names_);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(node_->get_logger(), "Moving joints: %s", e.what());
    return;
  }
  std::string names;
  for (const auto& joint : layout_.joints()) {
    names += (names.empty() ? "" : ", ") + joint.name;
  }
  RCLCPP_INFO(node_->get_logger(), "MPC state (nq=%d, nv=%d): %s", layout_.nq(),
              layout_.nv(), names.c_str());
}

void MpcTailsStreamer::drainMpcInput() {
  if (!mpc_input_sub_) {
    return;
  }
  agimus_msgs::msg::MpcInput msg;
  rclcpp::MessageInfo info;
  while (mpc_input_sub_->take(msg, info)) {
    if (references_.insert(std::make_shared<const agimus_msgs::msg::MpcInput>(
            std::move(msg)))) {
      RCLCPP_INFO(node_->get_logger(),
                  "MpcInput ids went back, references cleared");
    }
    msg = agimus_msgs::msg::MpcInput();
  }
}

std::string MpcTailsStreamer::seriesName(std::size_t joint, Quantity quantity,
                                         const std::string& series) const {
  return std::string(kPrefix) + "/" + quantityName(static_cast<int>(quantity)) +
         "/" + layout_.joints()[joint].name + "/" + series;
}

void MpcTailsStreamer::push(const std::string& name, double t, double value,
                            const QColor& color) {
  auto& series = dataMap().getOrCreateNumeric(name);
  if (!series.attribute(PJ::COLOR_HINT).isValid()) {
    series.setAttribute(PJ::COLOR_HINT, color);
  }
  series.pushBack({t, value});
}

void MpcTailsStreamer::pushState(const std::string& series, double t,
                                 const double* x, const QColor& color) {
  const auto& joints = layout_.joints();
  for (std::size_t j = 0; j < joints.size(); ++j) {
    push(seriesName(j, Quantity::kPosition, series), t,
         jointPosition(joints[j], x), color);
    if (joints[j].nv == 1) {
      push(seriesName(j, Quantity::kVelocity, series), t,
           x[layout_.nq() + joints[j].idx_v], color);
    }
  }
}

void MpcTailsStreamer::pushTorque(const std::string& series, double t,
                                  const double* u, const QColor& color) {
  const auto& joints = layout_.joints();
  for (std::size_t j = 0; j < joints.size(); ++j) {
    if (joints[j].nv == 1) {
      push(seriesName(j, Quantity::kTorque, series), t, u[joints[j].idx_v],
           color);
    }
  }
}

void MpcTailsStreamer::pushReference(double t,
                                     const agimus_msgs::msg::MpcInput& input) {
  const auto& joints = layout_.joints();
  const auto nq = static_cast<std::size_t>(layout_.nq());
  const auto nv = static_cast<std::size_t>(layout_.nv());
  for (std::size_t j = 0; j < joints.size(); ++j) {
    const auto& joint = joints[j];
    if (input.q.size() >= nq) {
      push(seriesName(j, Quantity::kPosition, "reference"), t,
           jointPosition(joint, input.q.data()), kReferenceColor);
    }
    if (joint.nv != 1) {
      continue;
    }
    if (input.qdot.size() >= nv) {
      push(seriesName(j, Quantity::kVelocity, "reference"), t,
           input.qdot[joint.idx_v], kReferenceColor);
    }
    if (input.robot_effort.size() >= nv) {
      push(seriesName(j, Quantity::kTorque, "reference"), t,
           input.robot_effort[joint.idx_v], kReferenceColor);
    }
  }
}

void MpcTailsStreamer::pushPrediction(
    double t, const MatrixView& states,
    const std::optional<MatrixView>& controls) {
  if (horizon_indices_.empty() || !decimator_.keep(t)) {
    return;
  }
  if (states.rows != horizon_indices_.size()) {
    RCLCPP_WARN_THROTTLE(
        node_->get_logger(), steadyClock(), kWarnPeriodMs,
        "MpcDebug has %zu nodes but ocp.dt_factor_n_seq gives %zu, "
        "predictions truncated",
        states.rows, horizon_indices_.size());
  }
  const std::size_t n = std::min(states.rows, horizon_indices_.size());
  const auto node_time = [&](std::size_t k) {
    return t + horizon_indices_[k] * ocp_dt_;
  };
  // Every node of the horizon, one series per node: node k of successive
  // predictions never overlaps in time, and each node keeps its own shade.
  for (std::size_t k = 0; k < n; ++k) {
    const std::string series = predictionSeries(k);
    const QColor color = predictionColor(k, n);
    pushState(series, node_time(k), states.row(k), color);
    if (controls && k < controls->rows) {
      pushTorque(series, node_time(k), controls->row(k), color);
    }
  }
}

void MpcTailsStreamer::onMpcDebug(
    const agimus_msgs::msg::MpcDebug::ConstSharedPtr& msg) {
  // Make sure the reference for this trajectory point id is buffered.
  drainMpcInput();
  const double t = node_->now().seconds();
  if (last_time_ && t < *last_time_) {
    // Clock went back (simulation reset): start new predictions.
    decimator_.reset();
  }
  last_time_ = t;

  if (!layout_.ready()) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), steadyClock(), kWarnPeriodMs,
                         "Waiting for %s and /%s moving_joint_names",
                         options_.robot_description_topic.c_str(),
                         options_.moving_joints_node.c_str());
    return;
  }
  if (horizon_indices_.empty()) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), steadyClock(), kWarnPeriodMs,
                         "Waiting for /%s ocp.dt and ocp.dt_factor_n_seq, "
                         "no predictions until then",
                         options_.controller_node.c_str());
  }
  const auto states = matrixView(msg->states_predictions);
  const auto state_dim = static_cast<std::size_t>(layout_.nq() + layout_.nv());
  if (!states || states->rows == 0 || states->cols < state_dim) {
    RCLCPP_WARN_THROTTLE(
        node_->get_logger(), steadyClock(), kWarnPeriodMs,
        "states_predictions does not match the MPC state (nq + nv = %zu)",
        state_dim);
    return;
  }
  auto controls = matrixView(msg->control_predictions);
  if (controls && (controls->rows == 0 ||
                   controls->cols < static_cast<std::size_t>(layout_.nv()))) {
    controls.reset();
  }

  const int32_t id = msg->trajectory_point_id;
  agimus_msgs::msg::MpcInput::ConstSharedPtr reference;
  if (mpc_input_sub_) {
    reference = references_.match(id);
    if (!reference) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), steadyClock(), kWarnPeriodMs,
                           "No MpcInput with id %d (%zu buffered)", id,
                           references_.size());
    }
  }

  {
    std::lock_guard<std::mutex> lock(mutex());
    pushState("x0", t, states->row(0), kStateColor);
    if (controls) {
      pushTorque("u0", t, controls->row(0), kCommandColor);
    }
    if (reference) {
      pushReference(t, *reference);
    }
    pushPrediction(t, *states, controls);

    const std::string solver = std::string(kPrefix) + "/solver/";
    push(solver + "kkt_norm", t, msg->kkt_norm, kCommandColor);
    push(solver + "nb_iter", t, static_cast<double>(msg->nb_iter),
         kCommandColor);
    push(solver + "nb_qp_iter", t, static_cast<double>(msg->nb_qp_iter),
         kCommandColor);
    push(solver + "trajectory_point_id", t, id, kCommandColor);
    if (mpc_input_sub_) {
      push(solver + "reference_points_ahead", t,
           references_.empty() ? 0.0 : references_.backId() - id,
           kReferenceColor);
    }
  }
  data_dirty_ = true;
}

void MpcTailsStreamer::onJointState(
    const sensor_msgs::msg::JointState::ConstSharedPtr& msg) {
  if (!layout_.ready()) {
    return;
  }
  const double t = node_->now().seconds();
  std::lock_guard<std::mutex> lock(mutex());
  for (std::size_t i = 0; i < msg->name.size(); ++i) {
    const auto j = layout_.jointIndex(msg->name[i]);
    if (!j) {
      continue;
    }
    if (i < msg->position.size()) {
      push(seriesName(*j, Quantity::kPosition, "measured"), t, msg->position[i],
           kMeasuredColor);
    }
    if (i < msg->velocity.size()) {
      push(seriesName(*j, Quantity::kVelocity, "measured"), t, msg->velocity[i],
           kMeasuredColor);
    }
    if (i < msg->effort.size()) {
      push(seriesName(*j, Quantity::kTorque, "measured"), t, msg->effort[i],
           kMeasuredColor);
    }
  }
  data_dirty_ = true;
}

}  // namespace agimus_demos_plotjuggler_plugins
