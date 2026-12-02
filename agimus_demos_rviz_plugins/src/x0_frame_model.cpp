#include "agimus_demos_rviz_plugins/x0_frame_model.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/multibody.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <stdexcept>

namespace agimus_demos_rviz_plugins {

struct X0FrameModel::Impl {
  std::optional<pinocchio::Model> model;
  std::optional<pinocchio::Data> data;
  bool free_flyer{false};
  // Full configuration holding the values of the locked joints.
  Eigen::VectorXd q_locked;
  // Moving joint ids sorted by full-model index (= reduced model order).
  std::vector<pinocchio::JointIndex> moving;
  bool moving_set{false};
  int reduced_nq{0};

  bool isMoving(pinocchio::JointIndex id) const {
    return std::find(moving.begin(), moving.end(), id) != moving.end();
  }
};

std::vector<int> horizonIndices(const std::vector<int64_t>& factors,
                                const std::vector<int64_t>& n_steps) {
  if (factors.size() != n_steps.size()) {
    throw std::invalid_argument(
        "dt_factor_n_seq: factors and n_steps sizes differ");
  }
  std::vector<int> indices{0};
  for (std::size_t i = 0; i < factors.size(); ++i) {
    if (factors[i] < 1 || n_steps[i] < 0) {
      throw std::invalid_argument(
          "dt_factor_n_seq: factors must be >= 1, n_steps >= 0");
    }
    for (int64_t k = 0; k < n_steps[i]; ++k) {
      indices.push_back(indices.back() + static_cast<int>(factors[i]));
    }
  }
  return indices;
}

namespace {
FramePose toFramePose(const pinocchio::SE3& placement) {
  FramePose pose;
  pose.translation = placement.translation();
  pose.rotation = Eigen::Quaterniond(placement.rotation());
  pose.rotation.normalize();
  return pose;
}
}  // namespace

X0FrameModel::X0FrameModel() : impl_(std::make_unique<Impl>()) {}

X0FrameModel::~X0FrameModel() = default;
X0FrameModel::X0FrameModel(X0FrameModel&&) noexcept = default;
X0FrameModel& X0FrameModel::operator=(X0FrameModel&&) noexcept = default;

void X0FrameModel::loadUrdf(const std::string& urdf_xml, bool free_flyer) {
  pinocchio::Model model;
  if (free_flyer) {
    pinocchio::urdf::buildModelFromXML(urdf_xml,
                                       pinocchio::JointModelFreeFlyer(), model);
  } else {
    pinocchio::urdf::buildModelFromXML(urdf_xml, model);
  }
  impl_->model = std::move(model);
  impl_->data.emplace(*impl_->model);
  impl_->free_flyer = free_flyer;
  impl_->moving.clear();
  impl_->moving_set = false;
  impl_->reduced_nq = 0;
  setLockedJointsToNeutral();
}

bool X0FrameModel::hasModel() const { return impl_->model.has_value(); }

void X0FrameModel::setMovingJoints(
    const std::vector<std::string>& joint_names) {
  if (!hasModel()) {
    throw std::logic_error("setMovingJoints called before loadUrdf");
  }
  const auto& model = *impl_->model;
  std::vector<pinocchio::JointIndex> ids;
  for (const auto& name : joint_names) {
    if (!model.existJointName(name)) {
      throw std::invalid_argument("Moving joint '" + name +
                                  "' is not in the URDF model");
    }
    const auto id = model.getJointId(name);
    if (id == 0) {
      throw std::invalid_argument("'universe' cannot be a moving joint");
    }
    if (std::find(ids.begin(), ids.end(), id) == ids.end()) {
      ids.push_back(id);
    }
  }
  std::sort(ids.begin(), ids.end());
  impl_->moving = std::move(ids);
  impl_->moving_set = true;
  impl_->reduced_nq = 0;
  for (const auto id : impl_->moving) {
    impl_->reduced_nq += model.nqs[id];
  }
}

bool X0FrameModel::hasMovingJoints() const { return impl_->moving_set; }

std::vector<std::string> X0FrameModel::movingJointsInStateOrder() const {
  std::vector<std::string> names;
  if (!hasModel()) {
    return names;
  }
  for (const auto id : impl_->moving) {
    names.push_back(impl_->model->names[id]);
  }
  return names;
}

int X0FrameModel::reducedNq() const { return impl_->reduced_nq; }

std::vector<std::string> X0FrameModel::frameNames() const {
  std::vector<std::string> names;
  if (!hasModel()) {
    return names;
  }
  for (const auto& frame : impl_->model->frames) {
    names.push_back(frame.name);
  }
  return names;
}

std::string X0FrameModel::rootLinkName() const {
  if (!hasModel() || impl_->free_flyer) {
    return {};
  }
  // The URDF root link is added as a BODY frame attached to the universe.
  for (const auto& frame : impl_->model->frames) {
    if (frame.type == pinocchio::BODY && frame.parentJoint == 0) {
      return frame.name;
    }
  }
  return {};
}

void X0FrameModel::setLockedJointsToNeutral() {
  if (hasModel()) {
    impl_->q_locked = pinocchio::neutral(*impl_->model);
  }
}

std::size_t X0FrameModel::setLockedJointsFromJointState(
    const std::vector<std::string>& names,
    const std::vector<double>& positions) {
  if (!hasModel()) {
    return 0;
  }
  const auto& model = *impl_->model;
  std::size_t updated = 0;
  const std::size_t n = std::min(names.size(), positions.size());
  for (std::size_t i = 0; i < n; ++i) {
    if (!model.existJointName(names[i])) {
      continue;
    }
    const auto id = model.getJointId(names[i]);
    if (id == 0 || impl_->isMoving(id)) {
      continue;
    }
    const int idx_q = model.idx_qs[id];
    const int nq = model.nqs[id];
    if (nq == 1) {
      impl_->q_locked[idx_q] = positions[i];
    } else if (nq == 2) {
      // Continuous joint: (cos, sin) representation.
      impl_->q_locked[idx_q] = std::cos(positions[i]);
      impl_->q_locked[idx_q + 1] = std::sin(positions[i]);
    } else {
      continue;
    }
    ++updated;
  }
  return updated;
}

namespace {
void checkReady(bool has_model, bool has_moving) {
  if (!has_model) {
    throw std::logic_error("No model loaded");
  }
  if (!has_moving) {
    throw std::logic_error("Moving joints are not set");
  }
}
}  // namespace

FramePose X0FrameModel::computeFramePlacement(
    const std::string& frame_name,
    const Eigen::Ref<const Eigen::VectorXd>& state) {
  checkReady(hasModel(), hasMovingJoints());
  const auto& model = *impl_->model;
  auto& data = *impl_->data;
  if (!model.existFrame(frame_name)) {
    throw std::invalid_argument("Frame '" + frame_name +
                                "' is not in the model");
  }
  forwardKinematics(state);
  const auto frame_id = model.getFrameId(frame_name);
  return toFramePose(pinocchio::updateFramePlacement(model, data, frame_id));
}

std::vector<std::pair<std::string, FramePose>>
X0FrameModel::computeBodyPlacements(
    const Eigen::Ref<const Eigen::VectorXd>& state) {
  checkReady(hasModel(), hasMovingJoints());
  const auto& model = *impl_->model;
  auto& data = *impl_->data;
  forwardKinematics(state);
  pinocchio::updateFramePlacements(model, data);
  std::vector<std::pair<std::string, FramePose>> out;
  for (std::size_t i = 0; i < model.frames.size(); ++i) {
    if (model.frames[i].type == pinocchio::BODY) {
      out.emplace_back(model.frames[i].name, toFramePose(data.oMf[i]));
    }
  }
  return out;
}

void X0FrameModel::forwardKinematics(
    const Eigen::Ref<const Eigen::VectorXd>& state) {
  const auto& model = *impl_->model;
  auto& data = *impl_->data;
  if (state.size() < impl_->reduced_nq) {
    throw std::invalid_argument("State has " + std::to_string(state.size()) +
                                " entries but the MPC model nq is " +
                                std::to_string(impl_->reduced_nq));
  }

  Eigen::VectorXd q = impl_->q_locked;
  int offset = 0;
  for (const auto id : impl_->moving) {
    const int nq = model.nqs[id];
    q.segment(model.idx_qs[id], nq) = state.segment(offset, nq);
    offset += nq;
  }

  pinocchio::forwardKinematics(model, data, q);
}

}  // namespace agimus_demos_rviz_plugins
