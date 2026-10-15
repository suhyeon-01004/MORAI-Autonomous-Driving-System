#include <localization/cores/morai_reference.hpp>
#include <gtest/gtest.h>
#include <cmath>

TEST(MoraiReference, UsesImuYawStatusSpeedAndProjectsToImuTime) {
  localization::EkfState shared;
  localization::MoraiReference core({0.30, 0.0, 1.2}, shared);
  sensor_msgs::NavSatFix gps;
  gps.latitude = 37.0; gps.longitude = 127.0; gps.altitude = 10;
  gps.header.stamp.fromSec(1.0);
  sensor_msgs::Imu imu;
  imu.orientation.z = std::sin(0.25); imu.orientation.w = std::cos(0.25);
  imu.angular_velocity.z = 0.2;
  imu.header.stamp.fromSec(1.02);
  interfaces::CompetitionVehicleStatus status;
  status.velocity_x_mps = 10; status.yaw_rad = -1;
  status.header.stamp.fromSec(1.0);
  const auto xy = localization::projectGps(gps.latitude, gps.longitude);
  const auto message = core.process(gps, imu, status);
  EXPECT_NEAR(message.pose.pose.position.x, xy[0] + 0.2*std::cos(0.5), 1e-9);
  EXPECT_NEAR(message.pose.pose.position.y, xy[1] + 0.2*std::sin(0.5), 1e-9);
  EXPECT_NEAR(message.pose.pose.position.z, 8.8, 1e-9);
  EXPECT_NEAR(message.pose.pose.orientation.z, std::sin(0.25), 1e-12);
  EXPECT_DOUBLE_EQ(message.twist.twist.linear.x, 10);
  EXPECT_DOUBLE_EQ(message.twist.twist.angular.z, 0.2);
  EXPECT_TRUE(shared.initialized);
  EXPECT_EQ(shared.previous_imu_stamp, imu.header.stamp.toNSec());
  imu.header.stamp.fromSec(1.04);
  const auto repeated = core.process(gps, imu, status);
  EXPECT_NEAR(repeated.pose.pose.position.x, xy[0] + 0.4*std::cos(0.5), 1e-9);
}

TEST(MoraiReference, MatchesReferenceCorrectionAndReanchorsAfterTunnel) {
  localization::EkfState shared;
  localization::MoraiReference core({0.30, 0.0, 1.2}, shared);
  sensor_msgs::NavSatFix gps;
  gps.latitude = 37.0; gps.longitude = 127.0; gps.altitude = 10;
  gps.header.stamp.fromSec(1);
  sensor_msgs::Imu imu;
  imu.orientation.w = 1; imu.header.stamp = gps.header.stamp;
  interfaces::CompetitionVehicleStatus status;
  status.velocity_x_mps = 1; status.header.stamp = gps.header.stamp;
  const auto first = core.process(gps, imu, status);
  gps.header.stamp.fromSec(1.1); imu.header.stamp = gps.header.stamp;
  status.header.stamp = gps.header.stamp;
  const auto next = core.process(gps, imu, status);
  EXPECT_NEAR(next.pose.pose.position.x,
              first.pose.pose.position.x + 0.1*std::exp(-0.1/0.30), 1e-9);
  shared.previous_imu_stamp = 1150000000;
  shared.state[0] += 10;
  gps.header.stamp.fromSec(1.2); imu.header.stamp = gps.header.stamp;
  status.header.stamp = gps.header.stamp;
  const auto resumed = core.process(gps, imu, status);
  EXPECT_NEAR(resumed.pose.pose.position.x, first.pose.pose.position.x, 1e-9);
  EXPECT_NEAR(shared.state[3], 1, 1e-12);
}
