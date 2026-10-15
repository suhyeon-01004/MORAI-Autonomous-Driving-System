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
