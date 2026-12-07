#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "agimus_demo_07_tiago_pro_deburring_ported/control_filter.hpp"

using agimus_demo_07_tiago_pro_deburring_ported::lowpass_filter;
using agimus_demo_07_tiago_pro_deburring_ported::lowpass_gain;
using agimus_demo_07_tiago_pro_deburring_ported::VectorLowpass;

// Reference: libfranka src/lowpass_filter.cpp.
double franka_lowpass(double sample_time, double y, double y_last,
                      double cutoff_frequency) {
  double gain =
      sample_time / (sample_time + (1.0 / (2.0 * M_PI * cutoff_frequency)));
  return gain * y + (1 - gain) * y_last;
}

TEST(ControlFilter, GainAt250HzAnd500Hz) {
  // 2 pi fc Ts = pi -> gain = pi / (1 + pi).
  EXPECT_NEAR(lowpass_gain(1.0 / 500.0, 250.0), M_PI / (1.0 + M_PI), 1e-12);
}

TEST(ControlFilter, MatchesFranka) {
  for (const double fc : {10.0, 100.0, 250.0, 999.0}) {
    EXPECT_DOUBLE_EQ(lowpass_filter(0.002, 3.0, -1.5, fc),
                     franka_lowpass(0.002, 3.0, -1.5, fc));
  }
}

TEST(ControlFilter, InvalidInputsThrowLikeFranka) {
  EXPECT_THROW(lowpass_filter(-1.0, 0.0, 0.0, 100.0), std::invalid_argument);
  EXPECT_THROW(lowpass_filter(0.001, 0.0, 0.0, 0.0), std::invalid_argument);
  EXPECT_THROW(lowpass_filter(0.001, NAN, 0.0, 100.0), std::invalid_argument);
  EXPECT_THROW(lowpass_filter(0.001, 0.0, INFINITY, 100.0),
               std::invalid_argument);
}

TEST(ControlFilter, VectorStepResponse) {
  const double gain = lowpass_gain(0.002, 250.0);
  VectorLowpass lp;
  std::vector<double> x{0.0, 1.0};
  lp.filter(gain, x);  // First sample initializes: output = input.
  EXPECT_EQ(x, (std::vector<double>{0.0, 1.0}));
  for (int n = 1; n <= 5; n++) {
    x = {1.0, 1.0};
    lp.filter(gain, x);
    EXPECT_NEAR(x[0], 1.0 - std::pow(1.0 - gain, n), 1e-12);
    EXPECT_DOUBLE_EQ(x[1], 1.0);
  }
}

TEST(ControlFilter, VectorResetsOnSizeChange) {
  VectorLowpass lp;
  std::vector<double> x{5.0};
  lp.filter(0.5, x);
  x = {1.0, 2.0};
  lp.filter(0.5, x);
  EXPECT_EQ(x, (std::vector<double>{1.0, 2.0}));
  x = {3.0, 2.0};
  lp.filter(0.5, x);
  EXPECT_EQ(x, (std::vector<double>{2.0, 2.0}));
}

TEST(ControlFilter, ResetReinitializes) {
  VectorLowpass lp;
  std::vector<double> x{0.0};
  lp.filter(0.5, x);
  lp.reset();
  x = {4.0};
  lp.filter(0.5, x);
  EXPECT_DOUBLE_EQ(x[0], 4.0);
}
