#ifndef AGIMUS_DEMOS_PLOTJUGGLER_PLUGINS__MPC_TAILS_MODEL_HPP_
#define AGIMUS_DEMOS_PLOTJUGGLER_PLUGINS__MPC_TAILS_MODEL_HPP_

#include <agimus_msgs/msg/mpc_input.hpp>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <string>
#include <vector>

namespace agimus_demos_plotjuggler_plugins {

// Offsets (in trajectory points) of the OCP nodes from the first node, as
// computed by agimus_controller: [0, cumsum(factor repeated n_steps times)].
// Throws std::invalid_argument on inconsistent sizes or values.
std::vector<int> horizonIndices(const std::vector<int64_t>& factors,
                                const std::vector<int64_t>& n_steps);

// Row-major matrix of a Float64MultiArray, as written by
// linear_feedback_controller_msgs matrix_numpy_to_msg.
struct MatrixView {
  const double* data{nullptr};
  std::size_t rows{0};
  std::size_t cols{0};

  const double* row(std::size_t i) const { return data + i * cols; }
};

// Returns nullopt when the layout does not match the data size.
std::optional<MatrixView> matrixView(
    const std_msgs::msg::Float64MultiArray& array);

// Position of one MPC moving joint in the OCP state and control vectors.
struct JointLayout {
  std::string name;
  int idx_q{0};
  int nq{0};
  int idx_v{0};
  int nv{0};
};

// Layout of the agimus_controller OCP state x = [q, v, ...] and control
// u = tau.
//
// The controller builds a reduced pinocchio model in which every joint not in
// `moving_joint_names` is locked, so the state follows the URDF (pinocchio)
// order of the moving joints, not the order of the parameter. Fixed base only.
class MpcStateLayout {
 public:
  MpcStateLayout();
  ~MpcStateLayout();
  MpcStateLayout(const MpcStateLayout&) = delete;
  MpcStateLayout& operator=(const MpcStateLayout&) = delete;
  MpcStateLayout(MpcStateLayout&&) noexcept;
  MpcStateLayout& operator=(MpcStateLayout&&) noexcept;

  // Parse a URDF string. Resets the moving joints.
  // Throws std::exception on parse failure.
  void loadUrdf(const std::string& urdf_xml);
  bool hasModel() const;

  // Set the MPC moving joints (order does not matter).
  // Throws std::invalid_argument when a joint is not in the model.
  void setMovingJoints(const std::vector<std::string>& joint_names);
  bool ready() const;

  // Moving joints in state order.
  const std::vector<JointLayout>& joints() const;
  // Index of a moving joint in joints(), nullopt if it is not moving.
  std::optional<std::size_t> jointIndex(const std::string& name) const;
  int nq() const;
  int nv() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Angle of a joint from its configuration: the value itself for one-dof
// joints, atan2(sin, cos) for continuous joints. NaN for other joints.
double jointPosition(const JointLayout& joint, const double* q);

// MpcInput messages buffered by id, matched to MpcDebug.trajectory_point_id
// as in the agimus_demos_rviz_plugins X0Frame display.
class ReferenceBuffer {
 public:
  // Upper bound of buffered messages (~100 s at 200 Hz).
  explicit ReferenceBuffer(std::size_t max_size = 20000);

  // Ids increase by one per point; going back means a new id anchor (the
  // controller clears its buffer in that case too). Returns true when the
  // buffer was cleared for that reason.
  bool insert(agimus_msgs::msg::MpcInput::ConstSharedPtr msg);

  // Drops the references older than `id` (never needed again) and returns
  // the one with this id, nullptr if it is not buffered.
  agimus_msgs::msg::MpcInput::ConstSharedPtr match(int32_t id);

  void clear();
  bool empty() const;
  std::size_t size() const;
  int32_t frontId() const;
  int32_t backId() const;

 private:
  std::size_t max_size_;
  std::map<int32_t, agimus_msgs::msg::MpcInput::ConstSharedPtr> references_;
};

// Keeps one MPC iteration every `period` seconds, so that only a few
// predictions are plotted (plot_tails.py plots 10 per second).
class PredictionDecimator {
 public:
  explicit PredictionDecimator(double period = 0.1);

  void setPeriod(double period);
  double period() const;
  // True when the iteration at time `t` must be kept.
  bool keep(double t);
  void reset();

 private:
  double period_;
  std::optional<double> next_;
};

}  // namespace agimus_demos_plotjuggler_plugins

#endif  // AGIMUS_DEMOS_PLOTJUGGLER_PLUGINS__MPC_TAILS_MODEL_HPP_
