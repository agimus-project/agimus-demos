// Gazebo Fortress world plugin: motor inertia (armature) for revolute joints.
//
// SDF has no armature. DART integrates joint damping D implicitly, so its
// torque in one step dt is -D (v + a dt). Adding +D v as an external couple
// leaves -(D dt) a, which is exactly an armature of D dt. The plugin therefore
// needs joints with <damping> D = armature / dt (+ the wanted damping) and
// applies the couple D v between the two links of each joint.
//
//   <plugin filename="libjoint_armature.so" name="osrr::JointArmature">
//     <compensated_damping>100</compensated_damping> <joint>name</joint> ...
//   </plugin>
#include <fstream>
#include <ignition/gazebo/Joint.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/ChildLinkName.hh>
#include <ignition/gazebo/components/Joint.hh>
#include <ignition/gazebo/components/JointAxis.hh>
#include <ignition/gazebo/components/JointPosition.hh>
#include <ignition/gazebo/components/JointVelocity.hh>
#include <ignition/gazebo/components/Link.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/gazebo/components/ParentLinkName.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/plugin/Register.hh>
#include <iostream>
#include <map>
#include <set>
#include <string>

namespace ig = ignition::gazebo;
namespace gc = ignition::gazebo::components;

void UseArmatureForImpulses();  // dart_impulses.cpp

namespace osrr {
class JointArmature : public ig::System,
                      public ig::ISystemConfigure,
                      public ig::ISystemPreUpdate,
                      public ig::ISystemPostUpdate {
 public:
  void Configure(const ig::Entity&,
                 const std::shared_ptr<const sdf::Element>& sdf,
                 ig::EntityComponentManager&, ig::EventManager&) override {
    auto copy = sdf->Clone();
    damping_ = copy->Get<double>("compensated_damping", 0.0).first;
    for (auto e = copy->GetElement("joint"); e; e = e->GetNextElement("joint"))
      names_.insert(e->Get<std::string>());
    const auto log = copy->Get<std::string>("log", "").first;
    if (!log.empty()) log_.open(log);
    if (damping_ > 0) UseArmatureForImpulses();
  }

  void PreUpdate(const ig::UpdateInfo& info,
                 ig::EntityComponentManager& ecm) override {
    if (joints_.size() < names_.size()) Find(ecm);
    if (info.paused) return;
    for (const auto& [name, j] : joints_) {
      const auto* v = ecm.Component<gc::JointVelocity>(j.joint);
      if (!v || v->Data().empty()) continue;
      const auto pose = ig::worldPose(j.child, ecm) * j.offset;
      const auto couple =
          pose.Rot().RotateVector(j.axis) * (damping_ * v->Data()[0]);
      ig::Link(j.child).AddWorldWrench(ecm, ignition::math::Vector3d::Zero,
                                       couple);
      if (j.parent != ig::kNullEntity)
        ig::Link(j.parent).AddWorldWrench(ecm, ignition::math::Vector3d::Zero,
                                          -couple);
    }
  }

  void PostUpdate(const ig::UpdateInfo& info,
                  const ig::EntityComponentManager& ecm) override {
    if (!log_.is_open()) return;
    log_.precision(12);
    log_ << std::chrono::duration<double>(info.simTime).count();
    for (const auto& [name, j] : joints_) {
      const auto* p = ecm.Component<gc::JointPosition>(j.joint);
      const auto* v = ecm.Component<gc::JointVelocity>(j.joint);
      if (p && v && !p->Data().empty() && !v->Data().empty())
        log_ << ' ' << p->Data()[0] << ' ' << v->Data()[0];
    }
    log_ << '\n';
  }

 private:
  struct Item {
    ig::Entity joint, child, parent;
    ignition::math::Pose3d offset;
    ignition::math::Vector3d axis;
  };

  void Find(ig::EntityComponentManager& ecm) {
    std::map<std::string, Item> found;
    ecm.Each<gc::Joint, gc::Name, gc::ParentEntity, gc::ChildLinkName,
             gc::ParentLinkName, gc::JointAxis, gc::Pose>(
        [&](const ig::Entity& e, const gc::Joint*, const gc::Name* name,
            const gc::ParentEntity* model, const gc::ChildLinkName* child,
            const gc::ParentLinkName* parent, const gc::JointAxis* axis,
            const gc::Pose* pose) {
          if (!names_.count(name->Data()) || joints_.count(name->Data()))
            return true;
          auto link = [&](const std::string& n) {
            return ecm.EntityByComponents(gc::Link(), gc::Name(n),
                                          gc::ParentEntity(model->Data()));
          };
          found[name->Data()] = {e, link(child->Data()), link(parent->Data()),
                                 pose->Data(), axis->Data().Xyz()};
          return true;
        });
    for (const auto& [name, j] : found) {
      if (!ecm.Component<gc::JointVelocity>(j.joint))
        ecm.CreateComponent(j.joint, gc::JointVelocity());
      if (!ecm.Component<gc::JointPosition>(j.joint))
        ecm.CreateComponent(j.joint, gc::JointPosition());
      joints_[name] = j;
      std::cerr << "[joint_armature] " << name << ": compensated damping "
                << damping_ << ", axis " << j.axis << ", parent link "
                << j.parent << '\n';
    }
  }

  double damping_{0};
  std::set<std::string> names_;
  std::map<std::string, Item> joints_;
  std::ofstream log_;
};
}  // namespace osrr

IGNITION_ADD_PLUGIN(osrr::JointArmature, ig::System, ig::ISystemConfigure,
                    ig::ISystemPreUpdate, ig::ISystemPostUpdate)
