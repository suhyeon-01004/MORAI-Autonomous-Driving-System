#include <path_planner/cores/path_planner_suhyeon.hpp>
#include <path_planner/cores/local_path.hpp>
#include <path_planner/validators/suhyeon_inputs.hpp>
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>

namespace pp = path_planner;
namespace {
pp::SharedMap road(double half_width = 6.0) {
  lanelet::Points3d left, right;
  for (int i=0;i<=24;++i) {
    left.emplace_back(100+i,5.0*i,half_width,0);
    right.emplace_back(200+i,5.0*i,-half_width,0);
  }
  lanelet::LineString3d l(500,left),r(501,right);
  l.attributes()["type"]="line_thin"; l.attributes()["subtype"]="solid";
  r.attributes()["type"]="line_thin"; r.attributes()["subtype"]="solid";
  lanelet::Lanelet lane(1000,l,r);
  lane.attributes()["subtype"]="road";lane.attributes()["location"]="urban";lane.attributes()["one_way"]="yes";
  return pp::SharedMap({lanelet::utils::createMap({lane})});
}
pp::Route route(const pp::SharedMap& map) {return lanelet::routing::LaneletPath({map.map->laneletLayer.get(1000)});}
nav_msgs::Odometry ego(double stamp=1.0) {
  nav_msgs::Odometry e;e.header.frame_id="map";e.header.stamp.fromSec(stamp);
  e.child_frame_id="base_link";e.pose.pose.position.x=10;e.pose.pose.orientation.w=1;return e;
}
interfaces::Objects obstacle(double stamp=1.0,double vx=0,double y=0) {
  interfaces::Objects result;result.header.frame_id="map";result.header.stamp.fromSec(stamp);
  interfaces::Object o;o.id=1;o.bbox_pose.position.x=30;o.bbox_pose.position.y=y;
  o.bbox_pose.orientation.w=1;o.position=o.bbox_pose.position;
  o.bbox_size.x=2;o.bbox_size.y=1.5;o.bbox_size.z=1.5;
  o.velocity_available=true;o.velocity.x=vx;result.objects.push_back(o);return result;
}
bool allStopped(const interfaces::Path& p) {
  return !p.points.empty()&&std::all_of(p.points.begin(),p.points.end(),[](const auto& q){return q.velocity==0;});
}
}

TEST(PathPlannerSuhyeon, EmptyObjectsExactlyPreserveLocalPathGeometry) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);pp::LocalPath original({50},map);
  const auto e=ego();interfaces::CompetitionVehicleStatus status;interfaces::Objects objects;
  objects.header.stamp=e.header.stamp;
  const auto a=core.process(e,status,objects,route(map));
  const auto b=original.process(e,status,objects,tf2_msgs::TFMessage{},sensor_msgs::Imu{},route(map),pp::PredictedObjects{});
  ASSERT_EQ(a.points.size(),b.points.size());
  for(std::size_t i=0;i<a.points.size();++i) {
    EXPECT_DOUBLE_EQ(a.points[i].pose.pose.position.x,b.points[i].pose.pose.position.x);
    EXPECT_DOUBLE_EQ(a.points[i].pose.pose.position.y,b.points[i].pose.pose.position.y);
    EXPECT_DOUBLE_EQ(a.points[i].pose.pose.orientation.z,b.points[i].pose.pose.orientation.z);
    EXPECT_TRUE(std::isnan(a.points[i].velocity));
  }
}

TEST(PathPlannerSuhyeon, UnconfirmedOnPathObjectStopsBeforeStaticBypass) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  EXPECT_TRUE(allStopped(core.process(ego(),status,obstacle(),route(map))));
  const auto bypass=core.process(ego(1.9),status,obstacle(1.9),route(map));
  ASSERT_GT(bypass.points.size(),2u);
  double lateral=0;
  for(const auto& p:bypass.points) {
    lateral=std::max(lateral,std::abs(p.pose.pose.position.y));
    EXPECT_GT(p.velocity,0);
    EXPECT_LE(p.velocity,3.0);
    EXPECT_LT(std::abs(p.pose.pose.position.y),6.0-1.080418);
  }
  EXPECT_GT(lateral,2.0);
  EXPECT_NEAR(bypass.points.front().pose.pose.position.y,0,1e-9);
  EXPECT_NEAR(bypass.points.back().pose.pose.position.y,0,1e-9);
}

TEST(PathPlannerSuhyeon, MovingObjectRemainsDynamicWhenItTemporarilyStops) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  EXPECT_TRUE(allStopped(core.process(ego(),status,obstacle(1,2),route(map))));
  EXPECT_TRUE(allStopped(core.process(ego(1.3),status,obstacle(1.3,0),route(map))));
  EXPECT_TRUE(allStopped(core.process(ego(1.9),status,obstacle(1.9,0),route(map))));
}

TEST(PathPlannerSuhyeon, CrossingObjectPredictionStopsBeforeCurrentBoxReachesPath) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  auto objects=obstacle(1,0,6);objects.objects.front().velocity.y=-2;
  EXPECT_TRUE(allStopped(core.process(ego(),status,objects,route(map))));
}

TEST(PathPlannerSuhyeon, NarrowSolidBoundariesProduceStopProfileInsteadOfCrossing) {
  auto map=road(1.8);pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  core.process(ego(),status,obstacle(),route(map));
  const auto result=core.process(ego(1.9),status,obstacle(1.9),route(map));
  ASSERT_GT(result.points.size(),2u);
  for(const auto& p:result.points) EXPECT_NEAR(p.pose.pose.position.y,0,1e-9);
  EXPECT_DOUBLE_EQ(result.points.back().velocity,0);
  EXPECT_LE(result.points.front().velocity,3);
}

TEST(PathPlannerSuhyeon, DoesNotCrossSolidPaintInsideAnOtherwiseWideRoad) {
  auto map=road();
  lanelet::LineString3d paint(2002,{lanelet::Point3d(2000,0,1.8,0),lanelet::Point3d(2001,120,1.8,0)});
  paint.attributes()["subtype"]="solid";map.map->add(paint);
  pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  core.process(ego(),status,obstacle(),route(map));
  const auto result=core.process(ego(1.9),status,obstacle(1.9),route(map));
  double min_y=0,max_y=0;
  for(const auto& p:result.points) {min_y=std::min(min_y,p.pose.pose.position.y);max_y=std::max(max_y,p.pose.pose.position.y);}
  EXPECT_LT(min_y,-2);
  EXPECT_NEAR(max_y,0,1e-9);
}

TEST(PathPlannerSuhyeon, OffPathUnconfirmedObjectDoesNotTriggerStop) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  auto objects=obstacle(1,0,20);objects.objects.front().velocity_available=false;
  const auto result=core.process(ego(),status,objects,route(map));
  ASSERT_FALSE(result.points.empty());
  for(const auto& p:result.points) EXPECT_TRUE(std::isnan(p.velocity));
}

TEST(PathPlannerSuhyeon, SameObjectStampDoesNotAccumulateStaticEvidence) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  const auto objects=obstacle();core.process(ego(),status,objects,route(map));
  EXPECT_TRUE(allStopped(core.process(ego(1.4),status,objects,route(map))));
}

TEST(SuhyeonInputs, RejectsUnavailableRouteAndNonfiniteAvailableVelocity) {
  pp::SuhyeonInputs validator;node_pipeline::HealthLimits limits;std::vector<node_pipeline::Kind> issues;
  validator(pp::Route{},limits,issues);EXPECT_FALSE(issues.empty());
  issues.clear();auto objects=obstacle();objects.objects.front().velocity.x=std::numeric_limits<double>::quiet_NaN();
  validator(objects,limits,issues);EXPECT_FALSE(issues.empty());
}

TEST(PathPlannerSuhyeon, PredictionSweepsBetweenSamplesForFastCrossingObjects) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  auto objects=obstacle(1,0,2.5);objects.objects.front().bbox_size.y=0.1;
  objects.objects.front().velocity.y=-20;
  EXPECT_TRUE(allStopped(core.process(ego(),status,objects,route(map))));
}

TEST(PathPlannerSuhyeon, VirtualSectionCutsAreNotSolidPaint) {
  auto map=road();
  lanelet::LineString3d line(2002,{lanelet::Point3d(2000,0,1.8,0),lanelet::Point3d(2001,120,1.8,0)});
  line.attributes()["type"]="virtual";line.attributes()["subtype"]="solid";map.map->add(line);
  pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  core.process(ego(),status,obstacle(),route(map));
  const auto result=core.process(ego(1.9),status,obstacle(1.9),route(map));
  double max_y=0;for(const auto& p:result.points)max_y=std::max(max_y,p.pose.pose.position.y);
  EXPECT_GT(max_y,2);
}
