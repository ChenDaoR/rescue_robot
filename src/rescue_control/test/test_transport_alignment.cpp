#include <gtest/gtest.h>
#include <rescue_control/decision/field_layout.h>

#include <cmath>

using namespace rescue_control;
namespace
{
constexpr double kPi = 3.14159265358979323846;
Pose2D toWorld(const Pose2D& map, int spawn, double initial_yaw, double rotation)
{
  Pose2D start;
  EXPECT_TRUE(startWorldPose(spawn, start));
  const double yaw = start.yaw - initial_yaw - rotation;
  return {start.x + std::cos(yaw)*map.x - std::sin(yaw)*map.y,
          start.y + std::sin(yaw)*map.x + std::cos(yaw)*map.y,
          std::atan2(std::sin(map.yaw+yaw), std::cos(map.yaw+yaw))};
}
}

TEST(SafeZone, EverySpawnColourClassAndLegacyOffsetSign)
{
  // 同一语义应不受出生点、地图旋转和旧参数符号影响。
  for (int spawn = 1; spawn <= 4; ++spawn)
    for (int zone : {1, 2})
      for (int cls : {0, 2, 3})
        for (double distance : {-.22, .22})
          for (double rotation : {-.2, 0.0, .3})
          {
            const auto p = planSafeZoneRoute(spawn, zone, cls, .5, .5,
                                             distance, .1, .17, rotation);
            ASSERT_TRUE(p.valid);
            const auto world = toWorld(p.stage, spawn, .17, rotation);
            const double sign = zone == 1 ? 1 : -1;
            EXPECT_NEAR(world.x, -sign * (cls == 3 ? -.22 : .22), 1e-9);
            EXPECT_NEAR(world.y, sign * .64, 1e-9);
            EXPECT_NEAR(world.yaw, sign * kPi/2, 1e-9);
            EXPECT_EQ(p.supply_area, cls != 3);
            EXPECT_NEAR(p.left_offset, cls == 3 ? -.22 : .22, 1e-9);
            const auto end = toWorld(p.push_end, spawn, .17, rotation);
            EXPECT_NEAR(end.x, world.x, 1e-9);
            EXPECT_NEAR(end.y, sign * 1.14, 1e-9);
          }
}

TEST(SafeZone, RejectsInvalidRoute)
{
  EXPECT_FALSE(planSafeZoneRoute(0,1,0,.5,.5,.22,.1,0,0).valid);
  EXPECT_FALSE(planSafeZoneRoute(1,0,0,.5,.5,.22,.1,0,0).valid);
  EXPECT_FALSE(planSafeZoneRoute(1,1,1,.5,.5,.22,.1,0,0).valid);
  EXPECT_FALSE(planSafeZoneRoute(1,1,4,.5,.5,.22,.1,0,0).valid);
  EXPECT_FALSE(planSafeZoneRoute(1,1,0,.5,.5,.31,.1,0,0).valid);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
