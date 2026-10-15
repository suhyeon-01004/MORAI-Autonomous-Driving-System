#include <path_planner/cores/path_planner_suhyeon.hpp>
#include <path_planner/cores/local_path.hpp>
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>

namespace pp = path_planner;
namespace {
pp::SharedMap road(bool neighbor = true, bool allowed = true, bool delayed = false) {
  lanelet::Point3d l0(100,0,1.75,0),lm(101,20,1.75,0),l1(102,120,1.75,0);
  lanelet::Point3d r0(200,0,-1.75,0),rm(201,20,-1.75,0),r1(202,120,-1.75,0);
  lanelet::LineString3d left(500,delayed?lanelet::Points3d{lm,l1}:lanelet::Points3d{l0,l1});
  lanelet::LineString3d shared(501,delayed?lanelet::Points3d{rm,r1}:lanelet::Points3d{r0,r1});
  shared.attributes()["type"]="line_thin";
  shared.attributes()["subtype"]=allowed?"dashed":"solid";
  shared.attributes()["lane_change:left"]=allowed?"yes":"no";
  shared.attributes()["lane_change:right"]=allowed?"yes":"no";
  lanelet::Lanelet lane(delayed?1001:1000,left,shared);
  lanelet::Lanelets lanes{lane};
  if (delayed) {
    lanelet::LineString3d first_left(510,{l0,lm}),first_right(511,{r0,rm});
    first_right.attributes()["type"]="line_thin";first_right.attributes()["subtype"]="solid";
    lanes.emplace_back(1000,first_left,first_right);
  }
  if (neighbor) {
    lanelet::LineString3d outside(502,{lanelet::Point3d(300,delayed?20:0,-5.25,0),lanelet::Point3d(302,120,-5.25,0)});
    outside.attributes()["type"]="line_thin";outside.attributes()["subtype"]="solid";
    lanes.emplace_back(2000,shared,outside);
  }
  for(auto& l:lanes) {
    l.attributes()["type"]="lanelet";l.attributes()["subtype"]="road";
    l.attributes()["location"]="urban";l.attributes()["one_way"]="yes";
  }
  return pp::SharedMap({lanelet::utils::createMap(lanes)});
}
pp::Route route(const pp::SharedMap& map,bool delayed=false) {
  lanelet::ConstLanelets lanes{map.map->laneletLayer.get(1000)};
  if(delayed) lanes.push_back(map.map->laneletLayer.get(1001));
  return lanelet::routing::LaneletPath(lanes);
}
nav_msgs::Odometry ego(double stamp=1,double x=10,double y=0) {
  nav_msgs::Odometry e;e.header.frame_id="map";e.header.stamp.fromSec(stamp);
  e.pose.pose.position.x=x;e.pose.pose.position.y=y;e.pose.pose.orientation.w=1;return e;
}
interfaces::Objects obstacle(double stamp=1,double speed=0) {
  interfaces::Objects m;m.header.frame_id="map";m.header.stamp.fromSec(stamp);
  interfaces::Object o;o.id=1;o.bbox_pose.position.x=30;o.bbox_pose.orientation.w=1;
  o.position=o.bbox_pose.position;o.bbox_size.x=2;o.bbox_size.y=1.5;o.bbox_size.z=1.5;
  o.velocity_available=true;o.velocity.x=speed;m.objects.push_back(o);return m;
}
bool stopped(const interfaces::Path& p) {
  return !p.points.empty()&&std::all_of(p.points.begin(),p.points.end(),[](const auto& q){return q.velocity==0;});
}
}

TEST(PathPlannerSuhyeon, NoObstacleExactlyPreservesLocalPath) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);pp::LocalPath original({50},map);
  interfaces::CompetitionVehicleStatus status;interfaces::Objects empty;
  const auto a=core.process(ego(),status,empty,route(map));
  const auto b=original.process(ego(),status,empty,tf2_msgs::TFMessage{},sensor_msgs::Imu{},route(map),pp::PredictedObjects{});
  ASSERT_EQ(a.points.size(),b.points.size());
  for(std::size_t i=0;i<a.points.size();++i) {
    EXPECT_DOUBLE_EQ(a.points[i].pose.pose.position.x,b.points[i].pose.pose.position.x);
    EXPECT_DOUBLE_EQ(a.points[i].pose.pose.position.y,b.points[i].pose.pose.position.y);
    EXPECT_TRUE(std::isnan(a.points[i].velocity));
  }
}
TEST(PathPlannerSuhyeon, StaticObjectSelectsRightLaneCenterlineImmediately) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  const auto p=core.process(ego(),status,obstacle(),route(map));
  ASSERT_FALSE(p.points.empty());EXPECT_FALSE(stopped(p));
  EXPECT_NEAR(p.points.front().pose.pose.position.y,0,1e-9);
  EXPECT_NEAR(p.points.back().pose.pose.position.y,-3.5,1e-9);
  for(const auto& q:p.points) EXPECT_LE(q.pose.pose.position.y,0);
}
TEST(PathPlannerSuhyeon, SolidBoundaryStopsBeforeObstacleWithoutImmediateFarStop) {
  auto map=road(true,false);pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  const auto p=core.process(ego(),status,obstacle(),route(map));
  ASSERT_FALSE(p.points.empty());EXPECT_GT(p.points.front().velocity,0);
  EXPECT_DOUBLE_EQ(p.points.back().velocity,0);
  for(const auto& q:p.points) EXPECT_NEAR(q.pose.pose.position.y,0,1e-9);
}
TEST(PathPlannerSuhyeon, DelaysLaneChangeUntilLegalNeighborBegins) {
  auto map=road(true,true,true);pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  const auto p=core.process(ego(),status,obstacle(),route(map,true));
  ASSERT_FALSE(p.points.empty());EXPECT_FALSE(stopped(p));
  for(const auto& q:p.points) if(q.pose.pose.position.x<=20) EXPECT_NEAR(q.pose.pose.position.y,0,1e-9);
  EXPECT_NEAR(p.points.back().pose.pose.position.y,-3.5,1e-9);
}
TEST(PathPlannerSuhyeon, MovingAndUnavailableMotionObjectsStop) {
  auto map=road();interfaces::CompetitionVehicleStatus status;pp::PathPlannerSuhyeon moving({},map),unknown({},map);
  EXPECT_TRUE(stopped(moving.process(ego(),status,obstacle(1,2),route(map))));
  auto object=obstacle();object.objects.front().velocity_available=false;
  EXPECT_TRUE(stopped(unknown.process(ego(),status,object,route(map))));
}
TEST(PathPlannerSuhyeon, KeepsChosenLaneChangeWhenObjectDisappears) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  core.process(ego(),status,obstacle(),route(map));
  interfaces::Objects empty;empty.header.stamp.fromSec(2.2);
  const auto p=core.process(ego(2.2,14,-2.5),status,empty,route(map));
  EXPECT_FALSE(stopped(p));EXPECT_LT(p.points.front().pose.pose.position.y,-1);
  EXPECT_NEAR(p.points.back().pose.pose.position.y,-3.5,1e-9);
}
TEST(PathPlannerSuhyeon, SlowPlanningDoesNotResetStaticObjectToUnconfirmed) {
  auto map=road(false);pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  core.process(ego(),status,obstacle(),route(map));
  const auto p=core.process(ego(3),status,obstacle(3),route(map));
  EXPECT_GT(p.points.front().velocity,0);
}
