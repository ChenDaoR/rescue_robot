#include <gtest/gtest.h>
#include <boost/make_shared.hpp>
#include <rescue_control/decision/field_layout.h>
#include <rescue_control/decision/world_model.h>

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

TEST(RuleMapIntegration, TransformAndFilteredFeedback)
{
  WorldModel world;
  world.configureRules({}, true, 0, 86.25*kPi/180, .5, .8);
  auto field = boost::make_shared<FieldStatus>();
  field->spawn_id = 1;
  field->safe_zone = 1;
  world.onFieldStatus(field);
  auto odom = boost::make_shared<nav_msgs::Odometry>();
  odom->pose.pose.orientation.w = 1;
  world.onOdom(odom);
  // 出生位西北，地图旋转 +45°。当前场地位置 (0,0.7)，车头朝北。
  odom->pose.pose.position.x = 1.9/std::sqrt(2.0);
  odom->pose.pose.position.y = .7/std::sqrt(2.0);
  odom->pose.pose.orientation.z = std::sin(3*kPi/8);
  odom->pose.pose.orientation.w = std::cos(3*kPi/8);
  world.onOdom(odom);
  const auto p = world.toField(odom->pose.pose.position.x, odom->pose.pose.position.y);
  EXPECT_NEAR(p.x,0,1e-9);
  EXPECT_NEAR(p.y,.7,1e-9);
  auto raw = boost::make_shared<Detection2DArray>();
  raw->header.stamp = ros::Time(1,0);
  raw->image_width = 1280;
  raw->image_height = 720;
  Detection2D d;
  d.class_id = 0;
  d.x1 = 650; d.x2 = 700;
  d.y1 = 340; d.y2 = 380;
  raw->detections.push_back(d);
  d.y1 = 530; d.y2 = 570;
  raw->detections.push_back(d);
  d.class_id = 1;
  raw->detections.push_back(d);
  world.onNearBlocks(raw);
  auto blocks = boost::make_shared<BlockDetectionArray>();
  blocks->header.stamp = raw->header.stamp;
  BlockDetection b;
  b.class_id = 0;
  b.forward_m = .5;
  b.v_px = 360;
  blocks->detections.push_back(b);
  b.forward_m = .1;
  b.v_px = 550;
  blocks->detections.push_back(b);
  world.onBlocks(blocks);
  EXPECT_FALSE(world.detectionAllowed(blocks->detections[0]));
  EXPECT_TRUE(world.detectionAllowed(blocks->detections[1]));
  const auto filtered = world.filteredTargets();
  ASSERT_EQ(filtered.detections.size(),2u);
  EXPECT_EQ(filtered.detections[0].y1,530);
  EXPECT_EQ(filtered.detections[1].class_id,1);
  auto feedback = boost::make_shared<FineAlignFeedback>();
  feedback->header.stamp = raw->header.stamp;
  feedback->valid = true;
  feedback->ready_to_enclose = true;
  feedback->target_class_id = 0;
  feedback->err_u = 675.0/1280-.5;
  feedback->err_v = 360.0/720-.8;
  world.onFineAlign(feedback);
  EXPECT_FALSE(world.fineAlign().valid);
  EXPECT_FALSE(world.fineAlign().ready);
  feedback->err_v = 550.0/720-.8;
  world.onFineAlign(feedback);
  EXPECT_TRUE(world.fineAlign().valid);
  // 实测回归：下一帧检测框发生合并，上一帧合法反馈仍可执行。
  raw->header.stamp = ros::Time(1,50000000);
  raw->detections.clear();
  world.onNearBlocks(raw);
  blocks->header.stamp = raw->header.stamp;
  blocks->detections.clear();
  world.onBlocks(blocks);
  world.filteredTargets();
  EXPECT_TRUE(world.fineAlign().valid);
  // 只有新帧自身的反馈才能改变该帧的目标资格。
  feedback->header.stamp = raw->header.stamp;
  world.onFineAlign(feedback);
  EXPECT_FALSE(world.fineAlign().valid);
  EXPECT_EQ(world.fineAlign().state, "rule_target_rejected");

}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
