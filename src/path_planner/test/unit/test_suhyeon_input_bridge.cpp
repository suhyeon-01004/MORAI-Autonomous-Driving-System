#include <gtest/gtest.h>
#include <path_planner/cores/suhyeon_input_bridge.hpp>
#include <limits>

TEST(SuhyeonInputBridge, ForwardsUnconfirmedObjectsWithoutMotionAssumptions) {
  nav_msgs::Odometry ego;
  interfaces::CompetitionVehicleStatus status;
  interfaces::Objects objects;
  objects.header.stamp = ros::Time(12, 34);
  objects.objects.resize(1);
  objects.objects.front().velocity_available = false;
  tf2_msgs::TFMessage tf;
  sensor_msgs::Imu imu;
  path_planner::Route route;
  path_planner::SuhyeonInputBridge core;
  const auto result = core.process(ego, status, objects, tf, imu, route);
  EXPECT_EQ(std::get<2>(result).header.stamp, objects.header.stamp);
  ASSERT_EQ(std::get<2>(result).objects.size(), 1u);
  EXPECT_FALSE(std::get<2>(result).objects.front().velocity_available);
  for (const auto& snapshot : std::get<6>(result)) {
    EXPECT_EQ(snapshot.header.stamp, objects.header.stamp);
    ASSERT_EQ(snapshot.objects.size(), 1u);
    EXPECT_FALSE(snapshot.objects.front().velocity_available);
  }
}
