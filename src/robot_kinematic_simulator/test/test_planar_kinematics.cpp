#include <cmath>
#include <limits>
#include <gtest/gtest.h>
#include "robot_kinematic_simulator/planar_kinematics.h"

using robot_kinematic_simulator::Integrate;
using robot_kinematic_simulator::PlanarPose;

TEST(PlanarKinematics, StraightPreservesSpawnOffset)
{
  const auto result = Integrate({0.4, 0.4, M_PI / 2}, 0.7, 0, 2);
  EXPECT_NEAR(result.x, 0.4, 1e-12);
  EXPECT_NEAR(result.y, 1.8, 1e-12);
}
TEST(PlanarKinematics, RotationHasNoTranslation)
{
  const auto result = Integrate({0.4, 0.4, 0}, 0, 1.0, 2);
  EXPECT_DOUBLE_EQ(result.x, 0.4);
  EXPECT_DOUBLE_EQ(result.y, 0.4);
  EXPECT_NEAR(result.yaw, 2.0, 1e-12);
}
TEST(PlanarKinematics, ArcIsIndependentOfStepSize)
{
  const auto expected = Integrate({0.4, 0.4, 0}, 0.7, 1.2, 2);
  PlanarPose actual{0.4, 0.4, 0};
  for (int i = 0; i < 2000; ++i) {
    actual = Integrate(actual, 0.7, 1.2, 0.001);
  }
  EXPECT_NEAR(actual.x, expected.x, 1e-10);
  EXPECT_NEAR(actual.y, expected.y, 1e-10);
  EXPECT_NEAR(actual.yaw, expected.yaw, 1e-10);
}
TEST(PlanarKinematics, ReverseAndNearZeroAngularSpeed)
{
  const auto result = Integrate({1, 0, 0}, -0.7, 1e-12, 1);
  EXPECT_NEAR(result.x, 0.3, 1e-12);
  EXPECT_NEAR(result.y, 0, 1e-12);
}
TEST(PlanarKinematics, InvalidInputDoesNotMove)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const auto result : {Integrate({1, 2, 0}, 1, 1, -1),
    Integrate({1, 2, 0}, nan, 1, 1), Integrate({1, 2, 0}, 1, nan, 1),
    Integrate({1, 2, 0}, 1, 1, nan)})
  {
    EXPECT_DOUBLE_EQ(result.x, 1);
    EXPECT_DOUBLE_EQ(result.y, 2);
    EXPECT_DOUBLE_EQ(result.yaw, 0);
  }
}
