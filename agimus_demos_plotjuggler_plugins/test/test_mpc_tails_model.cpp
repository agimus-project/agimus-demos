#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "agimus_demos_plotjuggler_plugins/mpc_tails_model.hpp"

using agimus_demos_plotjuggler_plugins::horizonIndices;
using agimus_demos_plotjuggler_plugins::jointPosition;
using agimus_demos_plotjuggler_plugins::matrixView;
using agimus_demos_plotjuggler_plugins::MpcStateLayout;
using agimus_demos_plotjuggler_plugins::PredictionDecimator;
using agimus_demos_plotjuggler_plugins::ReferenceBuffer;

namespace {
// base_link -joint1(rev)-> link1 -joint2(prismatic)-> link2
// -joint3(continuous)-> link3
const char* kUrdf = R"(
<robot name="test">
  <link name="base_link"/>
  <link name="link1"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
  <link name="link2"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
  <link name="link3"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
  <joint name="joint1" type="revolute">
    <parent link="base_link"/><child link="link1"/>
    <axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="1" velocity="1"/>
  </joint>
  <joint name="joint2" type="prismatic">
    <parent link="link1"/><child link="link2"/>
    <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/>
  </joint>
  <joint name="joint3" type="continuous">
    <parent link="link2"/><child link="link3"/><axis xyz="0 0 1"/>
  </joint>
</robot>
)";

constexpr double kTol = 1e-9;

agimus_msgs::msg::MpcInput::ConstSharedPtr input(int32_t id) {
  auto msg = std::make_shared<agimus_msgs::msg::MpcInput>();
  msg->id = id;
  return msg;
}
}  // namespace

TEST(MpcStateLayout, StateFollowsModelOrder) {
  MpcStateLayout layout;
  layout.loadUrdf(kUrdf);
  EXPECT_FALSE(layout.ready());
  // Deliberately not in model order: the state follows model order.
  layout.setMovingJoints({"joint3", "joint1"});
  ASSERT_TRUE(layout.ready());
  ASSERT_EQ(layout.joints().size(), 2u);
  EXPECT_EQ(layout.joints()[0].name, "joint1");
  EXPECT_EQ(layout.joints()[0].idx_q, 0);
  EXPECT_EQ(layout.joints()[0].idx_v, 0);
  EXPECT_EQ(layout.joints()[1].name, "joint3");
  EXPECT_EQ(layout.joints()[1].idx_q, 1);
  EXPECT_EQ(layout.joints()[1].nq, 2);
  EXPECT_EQ(layout.joints()[1].idx_v, 1);
  EXPECT_EQ(layout.nq(), 3);
  EXPECT_EQ(layout.nv(), 2);
  EXPECT_EQ(layout.jointIndex("joint3"), 1u);
  EXPECT_FALSE(layout.jointIndex("joint2").has_value());
}

TEST(MpcStateLayout, UnknownJointThrows) {
  MpcStateLayout layout;
  layout.loadUrdf(kUrdf);
  EXPECT_THROW(layout.setMovingJoints({"nope"}), std::invalid_argument);
}

TEST(MpcStateLayout, JointPosition) {
  MpcStateLayout layout;
  layout.loadUrdf(kUrdf);
  layout.setMovingJoints({"joint1", "joint3"});
  const double q[] = {0.3, std::cos(-2.0), std::sin(-2.0)};
  EXPECT_NEAR(jointPosition(layout.joints()[0], q), 0.3, kTol);
  EXPECT_NEAR(jointPosition(layout.joints()[1], q), -2.0, kTol);
}

TEST(MatrixView, RowMajorLayout) {
  std_msgs::msg::Float64MultiArray array;
  array.layout.dim.resize(2);
  array.layout.dim[0].size = 2;
  array.layout.dim[1].size = 3;
  array.data = {0, 1, 2, 3, 4, 5};
  const auto view = matrixView(array);
  ASSERT_TRUE(view.has_value());
  EXPECT_EQ(view->rows, 2u);
  EXPECT_EQ(view->cols, 3u);
  EXPECT_EQ(view->row(1)[0], 3.0);
  array.data.pop_back();
  EXPECT_FALSE(matrixView(array).has_value());
}

TEST(HorizonIndices, CumulativeFactors) {
  const std::vector<int> expected{0, 1, 2, 4, 6, 9};
  EXPECT_EQ(horizonIndices({1, 2, 3}, {2, 2, 1}), expected);
  EXPECT_THROW(horizonIndices({1}, {1, 2}), std::invalid_argument);
  EXPECT_THROW(horizonIndices({0}, {1}), std::invalid_argument);
}

TEST(ReferenceBuffer, MatchDropsOlderReferences) {
  ReferenceBuffer buffer;
  for (int32_t id = 10; id < 15; ++id) {
    EXPECT_FALSE(buffer.insert(input(id)));
  }
  const auto ref = buffer.match(12);
  ASSERT_NE(ref, nullptr);
  EXPECT_EQ(ref->id, 12);
  EXPECT_EQ(buffer.frontId(), 12);
  EXPECT_EQ(buffer.backId(), 14);
  EXPECT_EQ(buffer.match(20), nullptr);
}

TEST(ReferenceBuffer, IdsGoingBackClear) {
  ReferenceBuffer buffer;
  buffer.insert(input(100));
  buffer.insert(input(101));
  EXPECT_TRUE(buffer.insert(input(0)));
  EXPECT_EQ(buffer.size(), 1u);
  EXPECT_EQ(buffer.frontId(), 0);
}

TEST(ReferenceBuffer, BoundedSize) {
  ReferenceBuffer buffer(3);
  for (int32_t id = 0; id < 10; ++id) {
    buffer.insert(input(id));
  }
  EXPECT_EQ(buffer.size(), 3u);
  EXPECT_EQ(buffer.frontId(), 7);
}

TEST(PredictionDecimator, KeepsOnePerPeriod) {
  PredictionDecimator decimator(0.1);
  int kept = 0;
  // 200 Hz for one second with arrival jitter.
  for (int i = 0; i < 200; ++i) {
    const double jitter = (i % 2 == 0 ? 1.0 : -1.0) * 1e-4;
    kept += decimator.keep(i * 0.005 + jitter) ? 1 : 0;
  }
  EXPECT_EQ(kept, 10);
}

TEST(PredictionDecimator, RestartsAfterGap) {
  PredictionDecimator decimator(0.1);
  EXPECT_TRUE(decimator.keep(0.0));
  EXPECT_FALSE(decimator.keep(0.05));
  EXPECT_TRUE(decimator.keep(5.0));
  EXPECT_FALSE(decimator.keep(5.05));
  EXPECT_TRUE(decimator.keep(5.1));
}
