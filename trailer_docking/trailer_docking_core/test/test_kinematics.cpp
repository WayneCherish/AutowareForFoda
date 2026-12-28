// 铰接运动学单元测试（GoogleTest，无 ROS 依赖）。

#include <gtest/gtest.h>
#include "trailer_docking_core/kinematics.hpp"

using namespace trailer_docking;

TEST(KinematicsTest, StraightLine)
{
  // 直线倒车：δ=0, v=-1 m/s, dt=0.1s
  Config cfg;
  cfg.L_t = 3.0;
  cfg.L_r = 5.0;

  State s0;
  s0.x = 0.0;
  s0.y = 0.0;
  s0.theta = 0.0;
  s0.beta = 0.0;

  State s1 = stepKinematics(s0, 0.0, -1.0, cfg, 0.1);

  EXPECT_NEAR(s1.x, -0.1, 1e-6);   // 倒go 0.1m
  EXPECT_NEAR(s1.y, 0.0, 1e-6);
  EXPECT_NEAR(s1.theta, 0.0, 1e-6); // 航向不变
  EXPECT_NEAR(s1.beta, 0.0, 1e-6);  // 铰接角不变
}

TEST(KinematicsTest, TurnWhileReversing)
{
  // 倒车同时转向：δ=0.3 rad（约17°）, v=-1 m/s
  Config cfg;
  cfg.L_t = 3.0;

  State s0;
  s0.x = 0.0;
  s0.y = 0.0;
  s0.theta = 0.0;
  s0.beta = 0.0;

  State s1 = stepKinematics(s0, 0.3, -1.0, cfg, 0.1);

  // theta' = v/L_t * tan(delta) = -1/3 * tan(0.3) ≈ -0.103 rad/step
  EXPECT_LT(s1.theta, 0.0);  // 负号表示右转
  EXPECT_NEAR(s1.theta, -1.0 / 3.0 * std::tan(0.3) * 0.1, 1e-6);
}

TEST(KinematicsTest, JackknifeCheck)
{
  Config cfg;
  cfg.beta_max = 0.9;  // 约 51°

  State s_safe;
  s_safe.beta = 0.5;
  EXPECT_TRUE(isBetaSafe(s_safe, cfg));

  State s_unsafe;
  s_unsafe.beta = 1.0;
  EXPECT_FALSE(isBetaSafe(s_unsafe, cfg));
}

TEST(KinematicsTest, HitchRelativePose)
{
  State s;
  s.x = 0.0;
  s.y = 0.0;
  s.theta = 0.0;

  HitchPose hitch;
  hitch.x = 2.0;  // 前方 2m
  hitch.y = 1.0;  // 左侧 1m

  double dist, bearing;
  hitchRelativePose(s, hitch, dist, bearing);

  EXPECT_NEAR(dist, std::hypot(2.0, 1.0), 1e-6);
  EXPECT_NEAR(bearing, std::atan2(1.0, 2.0), 1e-6);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
