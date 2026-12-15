#include <gtest/gtest.h>

#include <limits>

#include "minihema_launch/gyro_bias_estimator.hpp"

using minihema_launch::GyroBiasEstimator;

namespace
{
constexpr auto kWindow = GyroBiasEstimator::kWindow;

// Feeds `samples` readings around `z`, with a small alternating noise.
void feed(GyroBiasEstimator & estimator, double z, bool at_rest, std::size_t samples = kWindow)
{
  for (std::size_t i = 0; i < samples; ++i)
  {
    estimator.update({0.01, -0.02, z + (i % 2 ? 0.0005 : -0.0005)}, at_rest);
  }
}
}  // namespace

TEST(GyroBiasEstimator, StartsWithoutCorrection)
{
  GyroBiasEstimator estimator;
  feed(estimator, -0.002, true, kWindow - 1);
  EXPECT_FALSE(estimator.valid());
  EXPECT_DOUBLE_EQ(estimator.bias()[2], 0.0);
}

TEST(GyroBiasEstimator, MeasuresEveryAxisAtRest)
{
  GyroBiasEstimator estimator;
  feed(estimator, -0.002, true);
  ASSERT_TRUE(estimator.valid());
  EXPECT_NEAR(estimator.bias()[0], 0.01, 1e-9);
  EXPECT_NEAR(estimator.bias()[1], -0.02, 1e-9);
  EXPECT_NEAR(estimator.bias()[2], -0.002, 1e-9);
}

TEST(GyroBiasEstimator, KeepsBiasWhileMovingAndNeedsAFullNewRest)
{
  GyroBiasEstimator estimator;
  feed(estimator, -0.002, true);
  feed(estimator, 0.05, false, 500);  // slow turn, within the plausible range
  EXPECT_NEAR(estimator.bias()[2], -0.002, 1e-9);
  feed(estimator, 0.004, true, kWindow - 1);
  EXPECT_NEAR(estimator.bias()[2], -0.002, 1e-9);
  feed(estimator, 0.004, true);
  EXPECT_NEAR(estimator.bias()[2], 0.004, 1e-9);
}

TEST(GyroBiasEstimator, FollowsSlowDrift)
{
  GyroBiasEstimator estimator;
  for (int i = 0; i < 6000; ++i)
  {
    estimator.update({0.0, 0.0, 1e-6 * i}, true);
  }
  EXPECT_NEAR(estimator.bias()[2], 0.006, 1e-4);
}

TEST(GyroBiasEstimator, IgnoresRotationWithWheelsAtRest)
{
  // Carried robot, or an encoder that stopped counting: wheels look still but the robot turns.
  GyroBiasEstimator estimator;
  feed(estimator, -0.002, true);
  feed(estimator, 0.4, true, 200);
  EXPECT_NEAR(estimator.bias()[2], -0.002, 1e-9);
  for (int i = 0; i < 200; ++i)  // unsteady, slow hand movement
  {
    estimator.update({0.0, 0.0, 0.05 * std::sin(0.2 * i)}, true);
  }
  EXPECT_NEAR(estimator.bias()[2], -0.002, 1e-9);
}

TEST(GyroBiasEstimator, RejectsInvalidSamples)
{
  GyroBiasEstimator estimator;
  feed(estimator, -0.002, true);
  estimator.update({0.0, 0.0, std::numeric_limits<double>::quiet_NaN()}, true);
  EXPECT_NEAR(estimator.bias()[2], -0.002, 1e-9);
}
