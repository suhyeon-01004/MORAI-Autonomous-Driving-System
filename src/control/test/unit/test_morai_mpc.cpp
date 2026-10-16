#include <interfaces/Path.h>
#include <interfaces/CompetitionVehicleStatus.h>
#include <nav_msgs/Odometry.h>
#include <morai_msgs/CtrlCmd.h>
#include <control/cores/morai_mpc.hpp>
#include <gtest/gtest.h>

namespace {
interfaces::Path arc(double start) {
  interfaces::Path path;
  for (double s=start;s<=start+30;s+=0.25) {
    interfaces::PathPoint point;
    point.pose.pose.position.x=20*std::sin(s/20);
    point.pose.pose.position.y=20*(1-std::cos(s/20));
    point.pose.pose.orientation.z=std::sin(s/40);
    point.pose.pose.orientation.w=std::cos(s/40);
    point.velocity=5;
    path.points.push_back(point);
  }
  return path;
}
nav_msgs::Odometry origin() {nav_msgs::Odometry ego;ego.pose.pose.orientation.w=1;return ego;}
}
TEST(MoraiMpc, RetainsFourMetresOfReferenceAndPreservesForwardPath) {
  control::MpcPathHistory history;
  const auto first=arc(0);const auto next=arc(6);
  EXPECT_EQ(history.update(first,origin(),4).points.size(),first.points.size());
  const auto result=history.update(next,origin(),4);
  ASSERT_EQ(result.points.size(),next.points.size()+16);
  EXPECT_NEAR(result.points.front().pose.pose.position.x,20*std::sin(2.0/20),1e-3);
  EXPECT_NEAR(result.points.front().pose.pose.position.y,20*(1-std::cos(2.0/20)),1e-3);
  for (std::size_t i=0;i<next.points.size();++i) {
    EXPECT_DOUBLE_EQ(result.points[i+16].pose.pose.position.x,next.points[i].pose.pose.position.x);
    EXPECT_DOUBLE_EQ(result.points[i+16].velocity,next.points[i].velocity);
  }
}
TEST(MoraiMpc, TransformsRetainedReferenceIntoCurrentVehicleFrame) {
  control::MpcPathHistory history;history.update(arc(0),origin(),4);
  auto ego=origin();ego.pose.pose.position.x=2;ego.pose.pose.position.y=3;
  ego.pose.pose.orientation.z=std::sin(0.4);ego.pose.pose.orientation.w=std::cos(0.4);
  tf2::Transform world;tf2::fromMsg(ego.pose.pose,world);
  auto next=arc(6);
  for(auto& point:next.points) {tf2::Transform pose;tf2::fromMsg(point.pose.pose,pose);tf2::toMsg(world.inverse()*pose,point.pose.pose);}
  const auto result=history.update(next,ego,4);
  ASSERT_GT(result.points.size(),next.points.size());
  tf2::Transform pose;tf2::fromMsg(result.points.front().pose.pose,pose);
  const auto p=(world*pose).getOrigin();
  EXPECT_NEAR(p.x(),20*std::sin(2.0/20),1e-3);EXPECT_NEAR(p.y(),20*(1-std::cos(2.0/20)),1e-3);
}
TEST(MoraiMpc, DisabledHistoryPreservesInputExactly) {
  control::MpcPathHistory history;history.update(arc(0),origin(),0);
  const auto path=arc(6);const auto result=history.update(path,origin(),0);
  EXPECT_EQ(result.points.size(),path.points.size());
  EXPECT_DOUBLE_EQ(result.points.front().pose.pose.position.x,path.points.front().pose.pose.position.x);
}
TEST(MoraiMpc, DifferentReferenceCorridorDoesNotInheritOldGeometry) {
  control::MpcPathHistory history;history.update(arc(0),origin(),4);
  auto path=arc(6);for(auto& point:path.points)point.pose.pose.position.y+=10;
  EXPECT_EQ(history.update(path,origin(),4).points.size(),path.points.size());
}

TEST(MoraiMpc, FullBrakeForZeroTargetOnlyInsideEnabledDynamicZone) {
  auto path=arc(0);for(auto& point:path.points)point.velocity=0;
  path.header.stamp.fromSec(1);
  auto ego=origin();ego.header.stamp=path.header.stamp;
  ego.pose.pose.position.x=-60;ego.pose.pose.position.y=0;
  control::autoware_ai_mpc::Parameters p;p.dynamic_zone_enabled=true;
  control::MoraiMpc inside(p);interfaces::CompetitionVehicleStatus status;
  const auto stop=inside.process(path,ego,status);
  EXPECT_DOUBLE_EQ(stop.accel,0);EXPECT_DOUBLE_EQ(stop.brake,1);
  control::MoraiMpc outside(p);ego.pose.pose.position.x=0;
  EXPECT_LE(outside.process(path,ego,status).brake,0.6);
  p.dynamic_zone_enabled=false;control::MoraiMpc disabled(p);ego.pose.pose.position.x=-60;
  EXPECT_LE(disabled.process(path,ego,status).brake,0.6);
}
TEST(MoraiMpc, DynamicZoneApproachCapsTargetAtFortyWithoutChangingForwardGeometry) {
  auto path=arc(0);for(auto& point:path.points)point.velocity=60.0/3.6;
  path.header.stamp.fromSec(1);auto ego=origin();ego.header.stamp=path.header.stamp;
  ego.pose.pose.position.x=-60;ego.pose.pose.position.y=-120;ego.twist.twist.linear.x=13;
  interfaces::CompetitionVehicleStatus status;status.velocity_x_mps=13;
  control::autoware_ai_mpc::Parameters p;p.dynamic_zone_enabled=true;
  control::MoraiMpc capped(p);const auto actual=capped.process(path,ego,status);
  p.dynamic_zone_enabled=false;control::MoraiMpc reference(p);
  for(auto& point:path.points)point.velocity=40.0/3.6;
  const auto expected=reference.process(path,ego,status);
  EXPECT_NEAR(actual.accel,expected.accel,1e-8);EXPECT_NEAR(actual.brake,expected.brake,1e-8);
  EXPECT_NEAR(actual.steering,expected.steering,1e-8);
}

TEST(MoraiMpc, UnmatchableHeadingRetainsSteeringAndRecoversOnNextReference) {
  ros::Time::init();
  control::autoware_ai_mpc::LateralParameters parameters;
  control::autoware_ai_mpc::SteeringPredictionParameters steering;
  control::autoware_ai_mpc::AutowareLateral core(parameters, steering);
  control::autoware_ai_mpc::autoware::Lane reversed, forward;
  for (double s = 0; s <= 40; s += 0.25) {
    control::autoware_ai_mpc::autoware::Waypoint point;
    point.pose.pose.position.x = -s;
    point.pose.pose.orientation.z = 1;
    point.twist.twist.linear.x = 5;
    reversed.waypoints.push_back(point);
    point.pose.pose.position.x = s;
    point.pose.pose.orientation.z = 0;
    point.pose.pose.orientation.w = 1;
    forward.waypoints.push_back(point);
  }
  EXPECT_DOUBLE_EQ(core.calculate(reversed, 5, 0.12, 0.12), 0.12);
  EXPECT_DOUBLE_EQ(core.calculate(reversed, 5, -0.08, -0.08), -0.08);
  EXPECT_TRUE(std::isfinite(core.calculate(forward, 5, 0, 0)));
}

TEST(MoraiMpc, HoldsBrakeAtZeroTargetAcrossSignedStandstillNoiseAndReleasesForPositiveTarget) {
  control::autoware_ai_mpc::Parameters parameters;
  control::MoraiMpc core(parameters);
  auto path=arc(0);for(auto& point:path.points) point.velocity=0;
  auto ego=origin();interfaces::CompetitionVehicleStatus status;
  for(int i=0;i<40;++i) {
    path.header.stamp.fromSec(1+i/30.0);
    status.velocity_x_mps=i%2 ? -0.005 : 0.005;
    ego.twist.twist.linear.x=status.velocity_x_mps;
    const auto command=core.process(path,ego,status);
    EXPECT_DOUBLE_EQ(command.accel,0);
    EXPECT_GE(command.brake,parameters.stationary_hold_brake);
    EXPECT_LE(command.brake,parameters.longitudinal.maximum_brake_command);
  }
  path.header.stamp.fromSec(3);status.velocity_x_mps=0;ego.twist.twist.linear.x=0;
  for(auto& point:path.points) point.velocity=5;
  const auto released=core.process(path,ego,status);
  EXPECT_GT(released.accel,0);
  EXPECT_DOUBLE_EQ(released.brake,0);
}
