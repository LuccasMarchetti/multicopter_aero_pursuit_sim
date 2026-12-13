#include "aero_pursuit/control/performance_metrics.hpp"

#include <gtest/gtest.h>

#include <cmath>

using aero_pursuit::control::PerformanceMetrics;

TEST(PerformanceMetrics, EstimatedAndTruePositionRmsAreSeparate)
{
  PerformanceMetrics m;
  EXPECT_TRUE(std::isnan(m.rmsePositionTruth()));
  EXPECT_TRUE(std::isnan(m.maxPositionErrorTruth()));
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  for (int i = 0; i < 10; ++i) {
    m.update(Eigen::Vector3d(1.0, 0.0, 0.0), zero, NAN, zero, 0.1);
    // True error 2 m for half the time, 0 m for the other half: RMS sqrt(2).
    m.updateTruth(Eigen::Vector3d(0.0, i < 5 ? 2.0 : 0.0, 0.0), 0.1);
  }
  m.updateTruth(Eigen::Vector3d::Constant(NAN), 0.1);  // no truth this cycle: skipped
  EXPECT_NEAR(m.rmsePosition(), 1.0, 1e-9);
  EXPECT_NEAR(m.rmsePositionTruth(), std::sqrt(2.0), 1e-9);
  EXPECT_NEAR(m.maxPositionErrorTruth(), 2.0, 1e-9);
  m.reset();
  EXPECT_TRUE(std::isnan(m.rmsePositionTruth()));
}
