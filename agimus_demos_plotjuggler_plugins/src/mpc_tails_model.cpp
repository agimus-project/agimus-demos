#include "agimus_demos_plotjuggler_plugins/mpc_tails_model.hpp"

#include <algorithm>
#include <cmath>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <stdexcept>

namespace agimus_demos_plotjuggler_plugins {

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

std::optional<MatrixView> matrixView(
    const std_msgs::msg::Float64MultiArray& array) {
  MatrixView view;
  view.rows = 1;
  view.cols = array.data.size();
  if (array.layout.dim.size() >= 2) {
    view.rows = array.layout.dim[0].size;
    view.cols = array.layout.dim[1].size;
  }
  const std::size_t offset = array.layout.data_offset;
  if (offset + view.rows * view.cols > array.data.size()) {
    return std::nullopt;
  }
  view.data = array.data.data() + offset;
  return view;
}

struct MpcStateLayout::Impl {
  std::optional<pinocchio::Model> model;
  std::vector<JointLayout> joints;
  bool ready{false};
  int nq{0};
  int nv{0};
};

MpcStateLayout::MpcStateLayout() : impl_(std::make_unique<Impl>()) {}

MpcStateLayout::~MpcStateLayout() = default;
MpcStateLayout::MpcStateLayout(MpcStateLayout&&) noexcept = default;
MpcStateLayout& MpcStateLayout::operator=(MpcStateLayout&&) noexcept = default;

void MpcStateLayout::loadUrdf(const std::string& urdf_xml) {
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML(urdf_xml, model);
  impl_->model = std::move(model);
  impl_->joints.clear();
  impl_->ready = false;
  impl_->nq = 0;
  impl_->nv = 0;
}

bool MpcStateLayout::hasModel() const { return impl_->model.has_value(); }

void MpcStateLayout::setMovingJoints(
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
  // pinocchio::buildReducedModel keeps the joints in model order.
  std::sort(ids.begin(), ids.end());
  std::vector<JointLayout> joints;
  int idx_q = 0;
  int idx_v = 0;
  for (const auto id : ids) {
    JointLayout joint;
    joint.name = model.names[id];
    joint.idx_q = idx_q;
    joint.nq = model.nqs[id];
    joint.idx_v = idx_v;
    joint.nv = model.nvs[id];
    idx_q += joint.nq;
    idx_v += joint.nv;
    joints.push_back(std::move(joint));
  }
  impl_->joints = std::move(joints);
  impl_->nq = idx_q;
  impl_->nv = idx_v;
  impl_->ready = true;
}

bool MpcStateLayout::ready() const { return impl_->ready; }

const std::vector<JointLayout>& MpcStateLayout::joints() const {
  return impl_->joints;
}

std::optional<std::size_t> MpcStateLayout::jointIndex(
    const std::string& name) const {
  const auto& joints = impl_->joints;
  for (std::size_t i = 0; i < joints.size(); ++i) {
    if (joints[i].name == name) {
      return i;
    }
  }
  return std::nullopt;
}

int MpcStateLayout::nq() const { return impl_->nq; }

int MpcStateLayout::nv() const { return impl_->nv; }

double jointPosition(const JointLayout& joint, const double* q) {
  if (joint.nq == 1) {
    return q[joint.idx_q];
  }
  if (joint.nq == 2 && joint.nv == 1) {
    // Continuous joint: (cos, sin) representation.
    return std::atan2(q[joint.idx_q + 1], q[joint.idx_q]);
  }
  return std::numeric_limits<double>::quiet_NaN();
}

ReferenceBuffer::ReferenceBuffer(std::size_t max_size) : max_size_(max_size) {}

bool ReferenceBuffer::insert(agimus_msgs::msg::MpcInput::ConstSharedPtr msg) {
  bool cleared = false;
  if (!references_.empty() && msg->id < references_.rbegin()->first) {
    references_.clear();
    cleared = true;
  }
  references_[msg->id] = std::move(msg);
  while (references_.size() > max_size_) {
    references_.erase(references_.begin());
  }
  return cleared;
}

agimus_msgs::msg::MpcInput::ConstSharedPtr ReferenceBuffer::match(int32_t id) {
  references_.erase(references_.begin(), references_.lower_bound(id));
  const auto it = references_.find(id);
  return it == references_.end() ? nullptr : it->second;
}

void ReferenceBuffer::clear() { references_.clear(); }

bool ReferenceBuffer::empty() const { return references_.empty(); }

std::size_t ReferenceBuffer::size() const { return references_.size(); }

int32_t ReferenceBuffer::frontId() const {
  return references_.empty() ? 0 : references_.begin()->first;
}

int32_t ReferenceBuffer::backId() const {
  return references_.empty() ? 0 : references_.rbegin()->first;
}

namespace {
// Absorbs the jitter of the message arrival times.
constexpr double kTimeTolerance = 1e-6;
}  // namespace

PredictionDecimator::PredictionDecimator(double period) : period_(period) {}

void PredictionDecimator::setPeriod(double period) {
  period_ = period;
  next_.reset();
}

double PredictionDecimator::period() const { return period_; }

bool PredictionDecimator::keep(double t) {
  if (next_ && t < *next_ - kTimeTolerance) {
    return false;
  }
  // Stay on the period grid unless iterations were missed (or the clock
  // jumped), then restart from this iteration.
  next_ = (next_ && t - *next_ < period_) ? *next_ + period_ : t + period_;
  return true;
}

void PredictionDecimator::reset() { next_.reset(); }

}  // namespace agimus_demos_plotjuggler_plugins
