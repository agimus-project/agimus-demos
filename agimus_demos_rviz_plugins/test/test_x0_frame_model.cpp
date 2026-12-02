#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "agimus_demos_rviz_plugins/x0_frame_model.hpp"

using agimus_demos_rviz_plugins::horizonIndices;
using agimus_demos_rviz_plugins::X0FrameModel;

namespace {
// base_link -joint1(rev z, +0.5z)-> link1 -joint2(prismatic x, +1x)-> link2
// -joint3(continuous z)-> link3 -tool_joint(fixed, +0.2x)-> tool
const char* kUrdf = R"(
<robot name="test">
  <link name="base_link"/>
  <link name="link1"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
  <link name="link2"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
  <link name="link3"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
  <link name="tool"/>
  <joint name="joint1" type="revolute">
    <parent link="base_link"/><child link="link1"/>
    <origin xyz="0 0 0.5"/><axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" effort="1" velocity="1"/>
  </joint>
  <joint name="joint2" type="prismatic">
    <parent link="link1"/><child link="link2"/>
    <origin xyz="1 0 0"/><axis xyz="1 0 0"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/>
  </joint>
  <joint name="joint3" type="continuous">
    <parent link="link2"/><child link="link3"/>
    <origin xyz="0 0 0"/><axis xyz="0 0 1"/>
  </joint>
  <joint name="tool_joint" type="fixed">
    <parent link="link3"/><child link="tool"/>
    <origin xyz="0.2 0 0"/>
  </joint>
</robot>
)";

constexpr double kTol = 1e-9;

X0FrameModel makeModel() {
  X0FrameModel model;
  model.loadUrdf(kUrdf, false);
  // Deliberately not in model order: the state follows model order.
  model.setMovingJoints({"joint3", "joint1"});
  return model;
}

// x = [q_joint1, cos(q_joint3), sin(q_joint3), velocities...]
Eigen::VectorXd state(double a, double b) {
  Eigen::VectorXd x(5);
  x << a, std::cos(b), std::sin(b), 0.0, 0.0;
  return x;
}
}  // namespace

TEST(X0FrameModel, ModelMetadata) {
  auto model = makeModel();
  EXPECT_EQ(model.rootLinkName(), "base_link");
  EXPECT_EQ(model.reducedNq(), 3);
  const std::vector<std::string> expected{"joint1", "joint3"};
  EXPECT_EQ(model.movingJointsInStateOrder(), expected);
  const auto frames = model.frameNames();
  EXPECT_NE(std::find(frames.begin(), frames.end(), "tool"), frames.end());
}

TEST(X0FrameModel, LockedJointsNeutral) {
  auto model = makeModel();
  const auto pose = model.computeFramePlacement("tool", state(M_PI_2, M_PI_2));
  // Rz(a) * ([1, 0, 0] + Rz(b) * [0.2, 0, 0]) + [0, 0, 0.5]
  EXPECT_NEAR(pose.translation.x(), -0.2, kTol);
  EXPECT_NEAR(pose.translation.y(), 1.0, kTol);
  EXPECT_NEAR(pose.translation.z(), 0.5, kTol);
  const Eigen::Quaterniond expected(
      Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()));
  EXPECT_NEAR(std::abs(pose.rotation.dot(expected)), 1.0, kTol);
}

TEST(X0FrameModel, LockedJointsFromJointState) {
  auto model = makeModel();
  // joint1 is moving -> ignored; joint2 is locked -> used; unknown ignored.
  const auto updated = model.setLockedJointsFromJointState(
      {"joint1", "joint2", "nope"}, {5.0, 0.3, 1.0});
  EXPECT_EQ(updated, 1u);
  const auto pose = model.computeFramePlacement("tool", state(M_PI_2, M_PI_2));
  EXPECT_NEAR(pose.translation.x(), -0.2, kTol);
  EXPECT_NEAR(pose.translation.y(), 1.3, kTol);
  EXPECT_NEAR(pose.translation.z(), 0.5, kTol);

  model.setLockedJointsToNeutral();
  const auto neutral =
      model.computeFramePlacement("tool", state(M_PI_2, M_PI_2));
  EXPECT_NEAR(neutral.translation.y(), 1.0, kTol);
}

TEST(X0FrameModel, IntermediateFrame) {
  auto model = makeModel();
  const auto pose = model.computeFramePlacement("link2", state(0.0, 1.0));
  EXPECT_NEAR(pose.translation.x(), 1.0, kTol);
  EXPECT_NEAR(pose.translation.y(), 0.0, kTol);
  EXPECT_NEAR(pose.translation.z(), 0.5, kTol);
}

TEST(X0FrameModel, BodyPlacementsMatchFramePlacement) {
  auto model = makeModel();
  const auto x = state(0.3, -1.1);
  const auto links = model.computeBodyPlacements(x);
  bool found_tool = false;
  for (const auto& [name, pose] : links) {
    const auto single = model.computeFramePlacement(name, x);
    EXPECT_NEAR((pose.translation - single.translation).norm(), 0.0, kTol)
        << name;
    EXPECT_NEAR(std::abs(pose.rotation.dot(single.rotation)), 1.0, kTol)
        << name;
    found_tool |= name == "tool";
  }
  EXPECT_TRUE(found_tool);
  EXPECT_EQ(links.size(), 5u);  // base_link, link1..3, tool
}

TEST(HorizonIndices, MatchesAgimusController) {
  // agimus_demo_07 tiago pro: n_steps [10, 10, 5], factors [1, 2, 3].
  const auto idx = horizonIndices({1, 2, 3}, {10, 10, 5});
  ASSERT_EQ(idx.size(), 26u);
  EXPECT_EQ(idx[0], 0);
  EXPECT_EQ(idx[10], 10);
  EXPECT_EQ(idx[11], 12);
  EXPECT_EQ(idx[20], 30);
  EXPECT_EQ(idx[25], 45);
  EXPECT_EQ(horizonIndices({}, {}), std::vector<int>{0});
  EXPECT_THROW(horizonIndices({1}, {1, 2}), std::invalid_argument);
  EXPECT_THROW(horizonIndices({0}, {3}), std::invalid_argument);
}

TEST(X0FrameModel, Errors) {
  auto model = makeModel();
  EXPECT_THROW(model.computeFramePlacement("missing", state(0, 0)),
               std::invalid_argument);
  EXPECT_THROW(model.computeFramePlacement("tool", Eigen::VectorXd::Zero(2)),
               std::invalid_argument);
  EXPECT_THROW(model.setMovingJoints({"not_a_joint"}), std::invalid_argument);

  X0FrameModel empty;
  EXPECT_FALSE(empty.hasModel());
  EXPECT_THROW(empty.computeFramePlacement("tool", state(0, 0)),
               std::logic_error);
}
