#include <gtest/gtest.h>
#include <rescue_planning/rule_map.h>
using namespace rescue_planning;

TEST(RuleMap, TargetRegions)
{
  RuleMap map;
  EXPECT_TRUE(map.valid());
  EXPECT_TRUE(map.targetAllowed({0,0}));
  EXPECT_FALSE(map.targetAllowed({0,1.2}));
  EXPECT_FALSE(map.targetAllowed({0,-1.2}));
  EXPECT_FALSE(map.targetAllowed({1.1,1.1}));
  EXPECT_FALSE(map.targetAllowed({1.6,0}));
  EXPECT_FALSE(map.targetAllowed({0,1.10}));
}
TEST(RuleMap, NormalAndDeparture)
{
  RuleMap map;
  EXPECT_EQ(0, map.constrain({-1.2,1.2},{-0.1,0.1},.18,MotionMode::Normal,1,1).scale);
  EXPECT_EQ(1, map.constrain({-1.2,1.2},{0.3,-0.3},.18,MotionMode::Departure,1,1).scale);
  EXPECT_EQ(0, map.constrain({-.62,.70},{-.3,.3},.18,MotionMode::Normal,1,1).scale);
  EXPECT_GT(map.constrain({-.7,.85},{.3,-.3},.18,MotionMode::Normal,1,1).scale,0);
}
TEST(RuleMap, DepartureCorrectionInsideBoundaryInflation)
{
  RuleConfig cfg;
  cfg.robot_radius = .23;
  RuleMap map(cfg);
  for (int spawn=1; spawn<=4; ++spawn)
  {
    const Point position{spawn==1 || spawn==3 ? -1.30 : 1.30,
                         spawn<=2 ? 1.30 : -1.30};
    EXPECT_EQ(1, map.constrain(position,{0,0},.23,MotionMode::Departure,spawn,1,1.0).scale);
    EXPECT_EQ(0, map.constrain(position,{0,0},.23,MotionMode::Normal,spawn,1,1.0).scale);
    EXPECT_EQ(0, map.constrain(position,{position.x/10,position.y/10},.23,MotionMode::Departure,spawn,1).scale);
    EXPECT_GT(map.constrain(position,{-position.x/3,-position.y/3},.23,MotionMode::Departure,spawn,1).scale,0);
  }
}
TEST(RuleMap, BothSafeZonesAndHandoff)
{
  RuleMap map;
  for (int zone=1;zone<=2;++zone)
  {
    const double sign = zone==1 ? 1 : -1;
    EXPECT_LT(map.constrain({0,.85*sign},{0,.6*sign},.18,MotionMode::Normal,1,zone).scale,1);
    EXPECT_EQ(1,map.constrain({0,.85*sign},{0,.6*sign},.18,MotionMode::Push,1,zone).scale);
    EXPECT_LT(map.constrain({0,-.85*sign},{0,-.6*sign},.18,MotionMode::Push,1,zone).scale,1);
    EXPECT_EQ(1,map.constrain({0,1.14*sign},{0,-.7*sign},.18,MotionMode::Retreat,1,zone).scale);
    EXPECT_EQ(0,map.constrain({0,1.14*sign},{0,.2*sign},.18,MotionMode::Retreat,1,zone).scale);
    EXPECT_EQ(0,map.constrain({0,1.14*sign},{0,0},.18,MotionMode::Normal,1,zone).scale);
    EXPECT_GT(map.constrain({0,1.40*sign},{0,-.2*sign},.18,MotionMode::Normal,1,zone).scale,0);
  }
}
TEST(RuleMap, AdditionalRegionAndBoundary)
{
  RuleConfig cfg;
  cfg.extra_regions.push_back({.2,.3,.2,.3,"trigger"});
  RuleMap map(cfg);
  EXPECT_FALSE(map.targetAllowed({.25,.25}));
  EXPECT_LT(map.constrain({1.2,0},{1,0},.18,MotionMode::Normal,1,1).scale,1);
  EXPECT_EQ(1,map.constrain({0,0},{-.2,0},.18,MotionMode::Normal,1,1).scale);
}

TEST(RuleMap, RotatingBodyVelocity)
{
  RuleMap map;
  // 先向东运动，逆时针转向后弧线趋近红区；固定地图系速度不转弯。
  const Point p{-.15,.85}, v{.6,0};
  const auto straight = map.constrain(p,v,.18,MotionMode::Normal,1,1);
  const auto curved = map.constrain(p,v,.18,MotionMode::Normal,1,1,3.0);
  EXPECT_GT(straight.scale,curved.scale);
}

TEST(RuleMap, EscapeFromBoundaryDeadBand)
{
  RuleConfig cfg;
  cfg.robot_radius = .23;
  cfg.margin = .03;
  RuleMap map(cfg);
  // 实车卡死位置：贴近蓝区/corner_3 安全边界，但仍在 required 之外。
  // 不再保留额外 5 mm 死区：朝禁区方向应被限速，背离禁区方向必须放行。
  const Point p{-.451, -.905};
  const auto inward =
      map.constrain(p,{-.1,-.1},.23,MotionMode::Normal,1,1);
  const auto outward =
      map.constrain(p,{.1,.1},.23,MotionMode::Normal,1,1);
  EXPECT_LT(inward.scale, 1.0);
  EXPECT_GT(outward.scale, 0.9);
}
int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
