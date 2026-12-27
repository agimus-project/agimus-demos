// DART 6.12 uses the implicit joint inertia (with D dt, here the armature) for
// the free motion, but not for the response to impulses (joint friction,
// contacts): these would act on an arm that is too light. This replaces the one
// virtual function that prepares the impulse response of revolute joints.
#include <sys/mman.h>
#include <unistd.h>

#include <cstdint>
#include <cstring>
#include <dart/dynamics/BodyNode.hpp>
#include <dart/dynamics/RevoluteJoint.hpp>
#include <dart/dynamics/Skeleton.hpp>
#include <iostream>

namespace {
constexpr double kStep = 0.001;  // max_step_size of the world

using dart::dynamics::Joint;
using dart::dynamics::RevoluteJoint;

struct JointAccess : Joint {
  static auto Pointer() { return &JointAccess::updateInvProjArtInertia; }
};

struct Access : RevoluteJoint {
  using Generic = dart::dynamics::GenericJoint<dart::math::R1Space>;
  static void Update(Joint* joint, const Eigen::Matrix6d& inertia) {
    auto* self = static_cast<Access*>(joint);
    const Eigen::Vector6d jacobian = self->Generic::getRelativeJacobianStatic();
    const double projected = jacobian.dot(inertia * jacobian);
    self->mInvProjArtInertia(0, 0) =
        1.0 / (projected + kStep * joint->getDampingCoefficient(0));
  }
};
}  // namespace

void UseArmatureForImpulses() {
  // Itanium C++ ABI: a pointer to a virtual member holds 1 + its table offset.
  const auto member = JointAccess::Pointer();
  std::uintptr_t offset;
  std::memcpy(&offset, &member, sizeof offset);
  const auto skeleton = dart::dynamics::Skeleton::create();
  Joint* joint = skeleton->createJointAndBodyNodePair<RevoluteJoint>().first;
  char* table;
  std::memcpy(&table, static_cast<void*>(joint), sizeof table);
  void** entry = reinterpret_cast<void**>(table + offset - 1);

  const auto page = static_cast<std::uintptr_t>(sysconf(_SC_PAGESIZE));
  const auto begin = reinterpret_cast<std::uintptr_t>(entry) & ~(page - 1);
  if (offset % 8 != 1 || mprotect(reinterpret_cast<void*>(begin), page,
                                  PROT_READ | PROT_WRITE) != 0) {
    std::cerr << "[joint_armature] cannot change DART's impulse response\n";
    std::abort();
  }
  *entry = reinterpret_cast<void*>(&Access::Update);
}
