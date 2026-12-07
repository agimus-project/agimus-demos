#ifndef AGIMUS_DEMOS_RVIZ_PLUGINS__X0_FRAME_MODEL_HPP_
#define AGIMUS_DEMOS_RVIZ_PLUGINS__X0_FRAME_MODEL_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace agimus_demos_rviz_plugins {

// Pose of a frame expressed in the model root frame.
struct FramePose {
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
};

// Offsets (in trajectory points) of the OCP nodes from the first node, as
// computed by agimus_controller: [0, cumsum(factor repeated n_steps times)].
// Throws std::invalid_argument on inconsistent sizes or values.
std::vector<int> horizonIndices(const std::vector<int64_t>& factors,
                                const std::vector<int64_t>& n_steps);

// Computes frame placements of the agimus_controller robot model from an OCP
// state.
//
// The controller locks every joint not in `moving_joint_names`, so the
// configuration part of an OCP state is the moving joints' configurations in
// model order. The full model is kept and the locked joints take either their
// neutral value (as in the controller) or measured values, so that every URDF
// frame stays available by name.
class X0FrameModel {
 public:
  X0FrameModel();
  ~X0FrameModel();
  X0FrameModel(const X0FrameModel&) = delete;
  X0FrameModel& operator=(const X0FrameModel&) = delete;
  X0FrameModel(X0FrameModel&&) noexcept;
  X0FrameModel& operator=(X0FrameModel&&) noexcept;

  // Parse a URDF string. Resets moving joints and locked joint values.
  // Throws std::exception on parse failure.
  void loadUrdf(const std::string& urdf_xml, bool free_flyer);
  bool hasModel() const;

  // Set the MPC moving joints (order does not matter).
  // Throws std::invalid_argument when a joint is not in the model.
  void setMovingJoints(const std::vector<std::string>& joint_names);
  bool hasMovingJoints() const;
  // Ordered (full-model order) moving joint names, i.e. the x0 layout.
  std::vector<std::string> movingJointsInStateOrder() const;

  // Configuration size of the MPC (reduced) model.
  int reducedNq() const;

  // All frame names of the model (links, joints, fixed frames...).
  std::vector<std::string> frameNames() const;
  // URDF root link, i.e. the frame in which placements are expressed.
  // Empty when using a free flyer (placements are then in the world frame
  // of the free flyer).
  std::string rootLinkName() const;

  // Locked joints take pinocchio::neutral values (agimus_controller default).
  void setLockedJointsToNeutral();
  // Locked joints take the given measured positions. Unknown or moving
  // joints are ignored. Returns the number of locked joints updated.
  std::size_t setLockedJointsFromJointState(
      const std::vector<std::string>& names,
      const std::vector<double>& positions);

  // Placement of `frame_name` in the root frame for OCP state `state`.
  // Only the first reducedNq() entries of `state` are used.
  // Throws std::invalid_argument on unknown frame or too short state.
  FramePose computeFramePlacement(
      const std::string& frame_name,
      const Eigen::Ref<const Eigen::VectorXd>& state);

  // Placement of every URDF link (pinocchio BODY frame) for OCP state
  // `state`, keyed by link name. Same conventions as computeFramePlacement.
  std::vector<std::pair<std::string, FramePose>> computeBodyPlacements(
      const Eigen::Ref<const Eigen::VectorXd>& state);

 private:
  // Scatter `state` into the full configuration and run forward kinematics.
  void forwardKinematics(const Eigen::Ref<const Eigen::VectorXd>& state);

  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace agimus_demos_rviz_plugins

#endif  // AGIMUS_DEMOS_RVIZ_PLUGINS__X0_FRAME_MODEL_HPP_
