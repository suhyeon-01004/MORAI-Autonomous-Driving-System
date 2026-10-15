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
  EXPECT_NEAR(p.points.back().pose.pose.position.y,0,1e-9);
  double minimum_y=0;
  for(const auto& q:p.points) {EXPECT_LE(q.pose.pose.position.y,0);minimum_y=std::min(minimum_y,q.pose.pose.position.y);}
  EXPECT_LT(minimum_y,-3.0);
}
TEST(PathPlannerSuhyeon, SolidBoundaryStopsBeforeObstacleWithoutImmediateFarStop) {
  auto map=road(true,false);pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  const auto p=core.process(ego(),status,obstacle(),route(map));
  ASSERT_FALSE(p.points.empty());EXPECT_GT(p.points.front().velocity,0);
  EXPECT_DOUBLE_EQ(p.points.back().velocity,0);
  for(const auto& q:p.points) EXPECT_NEAR(q.pose.pose.position.y,0,1e-9);
}
TEST(PathPlannerSuhyeon, EarlyPreparationStaysInsideSourceLaneBeforeLegalNeighbor) {
  auto map=road(true,true,true);pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  auto observed=obstacle();observed.objects.front().position.x=observed.objects.front().bbox_pose.position.x=35;
  const auto p=core.process(ego(),status,observed,route(map,true));
  ASSERT_FALSE(p.points.empty());EXPECT_FALSE(stopped(p));
  double minimum_y=0;
  for(const auto& q:p.points) {
    const double yaw=std::atan2(2*q.pose.pose.orientation.w*q.pose.pose.orientation.z,
                                 1-2*q.pose.pose.orientation.z*q.pose.pose.orientation.z);
    for(double along:{-.79,3.845008}) for(double side:{-1.080418,1.080418}) {
      const double x=q.pose.pose.position.x+along*std::cos(yaw)-side*std::sin(yaw);
      const double y=q.pose.pose.position.y+along*std::sin(yaw)+side*std::cos(yaw);
      if(x<20-1e-6) EXPECT_GE(y,-1.75);
    }
    minimum_y=std::min(minimum_y,q.pose.pose.position.y);
  }
  EXPECT_LT(minimum_y,-3.0);
  EXPECT_DOUBLE_EQ(p.points.front().velocity,3.0);
  EXPECT_NEAR(p.points.back().pose.pose.position.y,0,1e-9);
}
TEST(PathPlannerSuhyeon, UnconfirmedMotionBrakesBeforeObstacleAndConfirmedMotionStops) {
  auto map=road();interfaces::CompetitionVehicleStatus status;pp::PathPlannerSuhyeon moving({},map),unknown({},map);
  const auto first=moving.process(ego(),status,obstacle(1,2),route(map));
  EXPECT_GT(first.points.front().velocity,0);EXPECT_DOUBLE_EQ(first.points.back().velocity,0);
  EXPECT_TRUE(stopped(moving.process(ego(1.4),status,obstacle(1.4,2),route(map))));
  auto object=obstacle();object.objects.front().velocity_available=false;
  const auto pending=unknown.process(ego(),status,object,route(map));
  EXPECT_GT(pending.points.front().velocity,0);EXPECT_DOUBLE_EQ(pending.points.back().velocity,0);
  for(const auto& p:pending.points) EXPECT_NEAR(p.pose.pose.position.y,0,1e-9);
  EXPECT_TRUE(stopped(unknown.process(ego(1.1,28,0),status,object,route(map))));
}
TEST(PathPlannerSuhyeon, KeepsChosenLaneChangeWhenObjectDisappears) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  core.process(ego(),status,obstacle(),route(map));
  interfaces::Objects empty;empty.header.stamp.fromSec(2.2);
  const auto p=core.process(ego(2.2,14,-2.5),status,empty,route(map));
  EXPECT_FALSE(stopped(p));EXPECT_LT(p.points.front().pose.pose.position.y,-.1);
  EXPECT_NEAR(p.points.back().pose.pose.position.y,0,1e-9);
}
TEST(PathPlannerSuhyeon, SlowPlanningDoesNotResetStaticObjectToUnconfirmed) {
  auto map=road(false);pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  core.process(ego(),status,obstacle(),route(map));
  const auto p=core.process(ego(3),status,obstacle(3),route(map));
  EXPECT_GT(p.points.front().velocity,0);
}

TEST(PathPlannerSuhyeon, ConfirmedMovingObjectBecomesStaticAndCanBeAvoided) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  EXPECT_GT(core.process(ego(1),status,obstacle(1,2),route(map)).points.front().velocity,0);
  EXPECT_TRUE(stopped(core.process(ego(1.4),status,obstacle(1.4,2),route(map))));
  EXPECT_TRUE(stopped(core.process(ego(1.5),status,obstacle(1.5,0),route(map))));
  const auto p=core.process(ego(2.1),status,obstacle(2.1,0),route(map));
  EXPECT_FALSE(stopped(p));
  EXPECT_NEAR(0,p.points.back().pose.pose.position.y,1e-9);
}
TEST(PathPlannerSuhyeon, SingleVelocitySpikeDoesNotLatchMovingState) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  EXPECT_GT(core.process(ego(1),status,obstacle(1,2),route(map)).points.front().velocity,0);
  const auto p=core.process(ego(1.1),status,obstacle(1.1,0),route(map));
  EXPECT_FALSE(stopped(p));
  EXPECT_NEAR(0,p.points.back().pose.pose.position.y,1e-9);
}
TEST(PathPlannerSuhyeon, ReusingSameObservationCannotConfirmMovingState) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  const auto fast=obstacle(1,2);
  core.process(ego(1),status,fast,route(map));
  core.process(ego(1.5),status,fast,route(map));
  EXPECT_FALSE(stopped(core.process(ego(1.6),status,obstacle(1.6,0),route(map))));
}
TEST(PathPlannerSuhyeon, BriefStopDoesNotMakeMovingObjectAvoidable) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  core.process(ego(1),status,obstacle(1,2),route(map));
  core.process(ego(1.4),status,obstacle(1.4,2),route(map));
  core.process(ego(1.5),status,obstacle(1.5,0),route(map));
  EXPECT_TRUE(stopped(core.process(ego(1.7),status,obstacle(1.7,0),route(map))));
  EXPECT_TRUE(stopped(core.process(ego(1.8),status,obstacle(1.8,2),route(map))));
}

namespace {
pp::SharedMap centerlineTrialCurve() {
  lanelet::Points3d left,right;
  lanelet::Id id=3000;
  for (double angle : {0.0,0.12,0.45,0.85,1.2})
    left.emplace_back(id++,8*std::cos(angle),8*std::sin(angle),1+angle/10);
  for (double angle : {0.0,0.3,0.7,1.0,1.2})
    right.emplace_back(id++,12*std::cos(angle),12*std::sin(angle),1+angle/10);
  lanelet::Lanelet lane(1000,lanelet::LineString3d(3100,left),lanelet::LineString3d(3101,right));
  lane.attributes()["type"]="lanelet";lane.attributes()["subtype"]="road";
  lane.attributes()["location"]="urban";lane.attributes()["one_way"]="yes";
  return pp::SharedMap({lanelet::utils::createMap({lane})});
}
}

TEST(PathPlannerSuhyeon, BoundaryMidpointTrialPreservesCurveEndsAndDenseSpacing) {
  auto map=centerlineTrialCurve();pp::PathPlannerSuhyeonParameters parameters;
  parameters.use_boundary_midpoint_centerline=true;
  pp::PathPlannerSuhyeon core(parameters,map);
  interfaces::Objects empty;interfaces::CompetitionVehicleStatus status;
  const auto result=core.process(ego(1,10,0),status,empty,route(map));
  ASSERT_GT(result.points.size(),40u);
  EXPECT_NEAR(result.points.front().pose.pose.position.x,10,1e-10);
  EXPECT_NEAR(result.points.front().pose.pose.position.y,0,1e-10);
  EXPECT_NEAR(result.points.back().pose.pose.position.x,10*std::cos(1.2),1e-10);
  EXPECT_NEAR(result.points.back().pose.pose.position.y,10*std::sin(1.2),1e-10);
  EXPECT_NEAR(result.points.back().pose.pose.position.z,1.12,1e-10);
  for(std::size_t i=1;i<result.points.size();++i) {
    const auto& a=result.points[i-1].pose.pose.position;
    const auto& b=result.points[i].pose.pose.position;
    EXPECT_GT(std::hypot(b.x-a.x,b.y-a.y),0);
    EXPECT_LE(std::hypot(b.x-a.x,b.y-a.y),parameters.centerline_step_m+1e-9);
    EXPECT_TRUE(std::isnan(result.points[i].velocity));
  }
}

TEST(PathPlannerSuhyeon, DisablingBoundaryTrialRestoresOriginalCurveExactly) {
  auto map=centerlineTrialCurve();pp::PathPlannerSuhyeonParameters parameters;
  parameters.use_boundary_midpoint_centerline=true;
  pp::PathPlannerSuhyeon trial(parameters,map);
  interfaces::Objects empty;interfaces::CompetitionVehicleStatus status;
  const auto experimental=trial.process(ego(1,10,0),status,empty,route(map));
  parameters.use_boundary_midpoint_centerline=false;
  pp::PathPlannerSuhyeon restored(parameters,map);pp::LocalPath original({50},map);
  const auto actual=restored.process(ego(1,10,0),status,empty,route(map));
  const auto expected=original.process(ego(1,10,0),status,empty,tf2_msgs::TFMessage{},sensor_msgs::Imu{},route(map),pp::PredictedObjects{});
  EXPECT_NE(experimental.points.size(),actual.points.size());
  ASSERT_EQ(actual.points.size(),expected.points.size());
  for(std::size_t i=0;i<actual.points.size();++i) {
    EXPECT_DOUBLE_EQ(actual.points[i].pose.pose.position.x,expected.points[i].pose.pose.position.x);
    EXPECT_DOUBLE_EQ(actual.points[i].pose.pose.position.y,expected.points[i].pose.pose.position.y);
    EXPECT_DOUBLE_EQ(actual.points[i].pose.pose.position.z,expected.points[i].pose.pose.position.z);
    EXPECT_DOUBLE_EQ(actual.points[i].pose.pose.orientation.z,expected.points[i].pose.pose.orientation.z);
  }
}

TEST(PathPlannerSuhyeon, KeepsAvoidanceUntilObstaclePassedAndOriginalLaneRegained) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  const auto initial=core.process(ego(),status,obstacle(),route(map));
  ASSERT_FALSE(initial.points.empty());
  ASSERT_LT(std::min_element(initial.points.begin(),initial.points.end(),[](const auto& a,const auto& b){
    return a.pose.pose.position.y<b.pose.pose.position.y;
  })->pose.pose.position.y,-3.0);
  const pp::Route changed=lanelet::routing::LaneletPath({map.map->laneletLayer.get(2000),map.map->laneletLayer.get(1000)});
  const auto during=core.process(ego(1.1,25,-3.5),status,obstacle(1.1),changed);
  EXPECT_DOUBLE_EQ(3,during.points.front().velocity);
  EXPECT_NEAR(0,during.points.back().pose.pose.position.y,1e-9);
  for(std::size_t i=1;i<during.points.size();++i) {
    EXPECT_GE(during.points[i].pose.pose.position.x,during.points[i-1].pose.pose.position.x-1e-6);
    if(during.points[i].pose.pose.position.x<33) EXPECT_LT(during.points[i].pose.pose.position.y,-3.0);
  }
  const auto returned=core.process(ego(1.2,55,0),status,obstacle(1.2),route(map));
  EXPECT_GE(returned.points.front().pose.pose.position.x,54.9);
  for(const auto& point:returned.points) EXPECT_NEAR(0,point.pose.pose.position.y,1e-9);
}
TEST(PathPlannerSuhyeon, OrderedLateralRouteDoesNotConnectLaneEndToLaneBeginning) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  const pp::Route ordered=lanelet::routing::LaneletPath({map.map->laneletLayer.get(2000),map.map->laneletLayer.get(1000)});
  const auto p=core.process(ego(1,10,-3.5),status,interfaces::Objects{},ordered);
  ASSERT_GT(p.points.size(),2u);
  for(std::size_t i=1;i<p.points.size();++i)
    EXPECT_GE(p.points[i].pose.pose.position.x,p.points[i-1].pose.pose.position.x-1e-6);
  EXPECT_NEAR(0,p.points.back().pose.pose.position.y,1e-9);
}
TEST(PathPlannerSuhyeon, AvoidanceCurvatureStaysWithinVehicleLimit) {
  auto map=road();pp::PathPlannerSuhyeonParameters params;
  pp::PathPlannerSuhyeon core(params,map);interfaces::CompetitionVehicleStatus status;
  const auto p=core.process(ego(),status,obstacle(),route(map));
  ASSERT_GT(p.points.size(),10u);
  double min_y=0;
  for(std::size_t i=1;i+1<p.points.size();++i) {
    const auto&a=p.points[i-1].pose.pose.position;const auto&b=p.points[i].pose.pose.position;const auto&c=p.points[i+1].pose.pose.position;
    min_y=std::min(min_y,b.y);
    const double ux=b.x-a.x,uy=b.y-a.y,vx=c.x-b.x,vy=c.y-b.y;
    const double curvature=std::abs(std::atan2(ux*vy-uy*vx,ux*vx+uy*vy))/((std::hypot(ux,uy)+std::hypot(vx,vy))/2);
    EXPECT_LE(curvature,params.maximum_curvature_per_m+1e-9);
  }
  EXPECT_LT(min_y,-3.0);
}
TEST(PathPlannerSuhyeon, DoesNotUseFarFutureLaneAsAvoidanceCandidate) {
  auto map=road(false);
  lanelet::LineString3d a(9001,{lanelet::Point3d(9101,0,101.75,0),lanelet::Point3d(9102,120,101.75,0)});
  lanelet::LineString3d b(9002,{lanelet::Point3d(9103,0,98.25,0),lanelet::Point3d(9104,120,98.25,0)});
  lanelet::LineString3d c(9003,{lanelet::Point3d(9105,0,94.75,0),lanelet::Point3d(9106,120,94.75,0)});
  b.attributes()["type"]="line_thin";b.attributes()["subtype"]="dashed";
  lanelet::Lanelet far(9200,a,b),neighbor(9201,b,c);
  for(auto* lane:{&far,&neighbor}) {
    lane->attributes()["type"]="lanelet";lane->attributes()["subtype"]="road";
    lane->attributes()["location"]="urban";lane->attributes()["one_way"]="yes";
    map.map->add(*lane);
  }
  pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  const pp::Route ordered=lanelet::routing::LaneletPath({map.map->laneletLayer.get(1000),far});
  const auto p=core.process(ego(),status,obstacle(),ordered);
  for(const auto& point:p.points) EXPECT_NEAR(0,point.pose.pose.position.y,1e-9);
  EXPECT_DOUBLE_EQ(0,p.points.back().velocity);
}

TEST(PathPlannerSuhyeon, DoesNotSkipOrderedRouteForNearbyFutureCheckpointLane) {
  auto map=road(false,true,true);
  lanelet::LineString3d left(9301,{lanelet::Point3d(9401,23.25,-10,0),lanelet::Point3d(9402,23.25,30,0)});
  lanelet::LineString3d right(9302,{lanelet::Point3d(9403,26.75,-10,0),lanelet::Point3d(9404,26.75,30,0)});
  lanelet::Lanelet future(9500,left,right);
  future.attributes()["type"]="lanelet";future.attributes()["subtype"]="road";
  future.attributes()["location"]="urban";future.attributes()["one_way"]="yes";
  map.map->add(future);
  pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  const pp::Route ordered=lanelet::routing::LaneletPath({map.map->laneletLayer.get(1000),map.map->laneletLayer.get(1001),future});
  const auto p=core.process(ego(1,25,0.05),status,interfaces::Objects{},ordered);
  ASSERT_GT(p.points.size(),1u);
  EXPECT_NEAR(25,p.points.front().pose.pose.position.x,1e-9);
  EXPECT_NEAR(75,p.points.back().pose.pose.position.x,1e-9);
  for(const auto& point:p.points) EXPECT_NEAR(0,point.pose.pose.position.y,1e-9);
}

namespace {
pp::SharedMap segmentedRoad() {
  lanelet::Lanelets lanes;
  lanelet::Points3d left,shared,right;
  lanelet::Id id=10000;
  for(double x:{0.,20.,40.,60.,100.,160.}) {
    left.emplace_back(id++,x,1.75,0);
    shared.emplace_back(id++,x,-1.75,0);
    right.emplace_back(id++,x,-5.25,0);
  }
  for(std::size_t i=0;i+1<left.size();++i) {
    lanelet::LineString3d a(id++,{left[i],left[i+1]}),b(id++,{shared[i],shared[i+1]}),c(id++,{right[i],right[i+1]});
    b.attributes()["type"]="line_thin";b.attributes()["subtype"]="dashed";
    lanes.emplace_back(1000+i,a,b);lanes.emplace_back(2000+i,b,c);
  }
  for(auto& lane:lanes) {
    lane.attributes()["type"]="lanelet";lane.attributes()["subtype"]="road";
    lane.attributes()["location"]="urban";lane.attributes()["one_way"]="yes";
  }
  return pp::SharedMap({lanelet::utils::createMap(lanes)});
}
pp::Route segmentedRoute(const pp::SharedMap& map,bool lateral=false) {
  lanelet::ConstLanelets lanes;
  if(lateral) lanes.push_back(map.map->laneletLayer.get(1000));
  for(int i=0;i<5;++i) lanes.push_back(map.map->laneletLayer.get((lateral?2000:1000)+i));
  return lanelet::routing::LaneletPath(lanes);
}
double pathLength(const pp::Message& path) {
  double length=0;
  for(std::size_t i=1;i<path.points.size();++i) {
    const auto& a=path.points[i-1].pose.pose.position;const auto& b=path.points[i].pose.pose.position;
    length+=std::hypot(b.x-a.x,b.y-a.y);
  }
  return length;
}
}
TEST(PathPlannerSuhyeon, AvoidanceAndReturnCrossConsecutiveLaneletBoundaries) {
  auto map=segmentedRoad();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  const auto p=core.process(ego(),status,obstacle(),segmentedRoute(map));
  ASSERT_GT(p.points.size(),10u);
  EXPECT_DOUBLE_EQ(3,p.points.front().velocity);
  double min_y=0;
  for(const auto& point:p.points) {
    const auto& q=point.pose.pose.position;min_y=std::min(min_y,q.y);
    if(q.x>=25 && q.x<=33) EXPECT_LT(q.y,-3);
  }
  EXPECT_LT(min_y,-3);
  EXPECT_NEAR(0,p.points.back().pose.pose.position.y,1e-9);
  EXPECT_GT(p.points.back().pose.pose.position.x,50);
}
TEST(PathPlannerSuhyeon, ActiveAvoidanceKeepsForwardHorizonAcrossNextLanelets) {
  auto map=segmentedRoad();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  const auto initial=core.process(ego(),status,obstacle(),segmentedRoute(map));
  ASSERT_DOUBLE_EQ(3,initial.points.front().velocity);
  const auto during=core.process(ego(1.1,28,-3.5),status,obstacle(1.1),segmentedRoute(map));
  EXPECT_GE(pathLength(during),49.9);
  EXPECT_GT(during.points.back().pose.pose.position.x,70);
  for(const auto& point:during.points) if(point.pose.pose.position.x<33) EXPECT_LT(point.pose.pose.position.y,-3);
}
TEST(PathPlannerSuhyeon, OrderedLaneChangeContinuesBeyondShortTargetLanelet) {
  auto map=segmentedRoad();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  const auto p=core.process(ego(1,15,0),status,interfaces::Objects{},segmentedRoute(map,true));
  ASSERT_GT(p.points.size(),10u);
  EXPECT_NEAR(pathLength(p),50,1e-6);
  EXPECT_GT(p.points.back().pose.pose.position.x,60);
  EXPECT_NEAR(p.points.back().pose.pose.position.y,-3.5,1e-9);
  for(std::size_t i=1;i<p.points.size();++i) EXPECT_GT(p.points[i].pose.pose.position.x,p.points[i-1].pose.pose.position.x);
}
TEST(PathPlannerSuhyeon, NormalPathAlreadyIncludesSuccessorBeforeCrossingBoundary) {
  auto map=segmentedRoad();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  const auto p=core.process(ego(1,19,0),status,interfaces::Objects{},segmentedRoute(map));
  EXPECT_NEAR(pathLength(p),50,1e-9);
  EXPECT_NEAR(p.points.back().pose.pose.position.x,69,1e-9);
  for(const auto& point:p.points) EXPECT_NEAR(point.pose.pose.position.y,0,1e-9);
}
TEST(PathPlannerSuhyeon, FollowingWholeManeuverKeepsContinuousPathAcrossRouteUpdates) {
  auto map=segmentedRoad();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  const auto initial=core.process(ego(),status,obstacle(),segmentedRoute(map));
  ASSERT_DOUBLE_EQ(3,initial.points.front().velocity);
  double stamp=1;
  for(std::size_t i=1;i<initial.points.size();i+=5) {
    stamp+=.5;
    auto vehicle=ego(stamp);vehicle.pose.pose=initial.points[i].pose.pose;
    const double x=vehicle.pose.pose.position.x;
    const int predecessor=std::max(0,std::min(3,static_cast<int>(x/20)-1));
    lanelet::ConstLanelets lanes;
    for(int j=predecessor;j<5;++j) lanes.push_back(map.map->laneletLayer.get(1000+j));
    const pp::Route updated=lanelet::routing::LaneletPath(lanes);
    const auto path=core.process(vehicle,status,obstacle(stamp),updated);
    ASSERT_GE(path.points.size(),2u);
    const auto& first=path.points.front().pose.pose.position;
    EXPECT_NEAR(first.x,x,1e-6);
    EXPECT_NEAR(first.y,vehicle.pose.pose.position.y,1e-6);
    EXPECT_GE(pathLength(path),49.9);
    EXPECT_FALSE(stopped(path));
    for(std::size_t j=1;j<path.points.size();++j)
      EXPECT_GT(path.points[j].pose.pose.position.x,path.points[j-1].pose.pose.position.x);
  }
}

namespace {
double pathYaw(const geometry_msgs::Quaternion& q) {
  return std::atan2(2*q.w*q.z,1-2*q.z*q.z);
}
void expectRearAxleStart(const pp::Message& path,const nav_msgs::Odometry& vehicle) {
  ASSERT_GT(path.points.size(),2u);
  const auto& start=path.points.front().pose.pose;
  EXPECT_NEAR(start.position.x,vehicle.pose.pose.position.x,1e-9);
  EXPECT_NEAR(start.position.y,vehicle.pose.pose.position.y,1e-9);
  EXPECT_NEAR(pathYaw(start.orientation),pathYaw(vehicle.pose.pose.orientation),1e-6);
  const auto& next=path.points[1].pose.pose.position;
  const double yaw=pathYaw(vehicle.pose.pose.orientation);
  EXPECT_LT(std::abs(std::atan2(next.y-start.position.y,next.x-start.position.x)-yaw),0.04);
}
}
TEST(PathPlannerSuhyeon, AvoidanceStartsAtActualRearAxleAndYawWithLateralError) {
  for(double yaw:{-0.12,0.12}) {
    auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
    auto vehicle=ego(1,10,-0.45);vehicle.pose.pose.orientation.z=std::sin(yaw/2);vehicle.pose.pose.orientation.w=std::cos(yaw/2);
    const auto p=core.process(vehicle,status,obstacle(),route(map));
    ASSERT_DOUBLE_EQ(3,p.points.front().velocity);
    expectRearAxleStart(p,vehicle);
    double min_y=0;for(const auto& point:p.points) min_y=std::min(min_y,point.pose.pose.position.y);
    EXPECT_LT(min_y,-3);
  }
}
TEST(PathPlannerSuhyeon, InitialRearAxleCurvatureConvertsCompetitionSteeringSign) {
  auto map=road();pp::PathPlannerSuhyeonParameters parameters;parameters.sample_step_m=.05;
  pp::PathPlannerSuhyeon core(parameters,map);interfaces::CompetitionVehicleStatus status;
  status.steering_angle_rad=-0.18;
  const auto vehicle=ego(1,10,-0.3);
  const auto p=core.process(vehicle,status,obstacle(),route(map));
  ASSERT_DOUBLE_EQ(3,p.points.front().velocity);expectRearAxleStart(p,vehicle);
  const auto& a=p.points[0].pose.pose.position;const auto& b=p.points[1].pose.pose.position;
  const double k=(pathYaw(p.points[1].pose.pose.orientation)-pathYaw(p.points[0].pose.pose.orientation))/std::hypot(b.x-a.x,b.y-a.y);
  EXPECT_NEAR(k,-std::tan(status.steering_angle_rad)/3.,0.015);
}
TEST(PathPlannerSuhyeon, ActiveAvoidanceRetainsTrackingErrorInsteadOfRestartingConnection) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  const auto initial=core.process(ego(),status,obstacle(),route(map));
  auto vehicle=ego(1.1,40,-1.5);
  const auto p=core.process(vehicle,status,obstacle(1.1),route(map));
  ASSERT_GT(p.points.size(),2u);
  const auto& first=p.points.front().pose.pose.position;
  EXPECT_GT(std::hypot(first.x-vehicle.pose.pose.position.x,first.y-vehicle.pose.pose.position.y),.4);
  for(const auto& point:p.points) {
    const auto& a=point.pose.pose.position;
    if(a.x<41 || a.x>55) continue;
    double distance=1e9;
    for(std::size_t i=1;i<initial.points.size();++i) {
      const auto& b=initial.points[i-1].pose.pose.position;
      const auto& c=initial.points[i].pose.pose.position;
      const double dx=c.x-b.x,dy=c.y-b.y;
      const double t=std::max(0.,std::min(1.,((a.x-b.x)*dx+(a.y-b.y)*dy)/(dx*dx+dy*dy)));
      distance=std::min(distance,std::hypot(a.x-b.x-t*dx,a.y-b.y-t*dy));
    }
    EXPECT_LT(distance,.01);
  }
  EXPECT_NEAR(p.points.back().pose.pose.position.y,0,1e-9);
}

TEST(PathPlannerSuhyeon, EstablishedStaticStateSurvivesIntermediateVelocityNoise) {
  auto map=road();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  auto observed=obstacle();auto neighbor=observed.objects.front();neighbor.id=2;
  neighbor.position.y=neighbor.bbox_pose.position.y=-3.5;observed.objects.push_back(neighbor);
  const auto blocked=core.process(ego(),status,observed,route(map));
  EXPECT_DOUBLE_EQ(blocked.points.back().velocity,0);
  interfaces::Path result;
  for(int i=1;i<=12;++i) {
    const double time=1+i*.1;
    result=core.process(ego(time),status,obstacle(time,.5),route(map));
  }
  EXPECT_DOUBLE_EQ(result.points.front().velocity,3);
  double minimum_y=0;
  for(const auto& point:result.points) minimum_y=std::min(minimum_y,point.pose.pose.position.y);
  EXPECT_LT(minimum_y,-3);
}

TEST(PathPlannerSuhyeon, FastApproachStillPublishesAvoidanceWithCurveSpeedProfile) {
  auto map=road();pp::PathPlannerSuhyeonParameters parameters;parameters.avoidance_speed_mps=6;
  pp::PathPlannerSuhyeon core(parameters,map);interfaces::CompetitionVehicleStatus status;
  status.velocity_x_mps=15;
  const auto path=core.process(ego(),status,obstacle(),route(map));
  ASSERT_GT(path.points.size(),2u);
  double minimum_y=0,minimum_speed=6;
  for(const auto& point:path.points) {
    minimum_y=std::min(minimum_y,point.pose.pose.position.y);
    minimum_speed=std::min(minimum_speed,point.velocity);
    EXPECT_GT(point.velocity,0);
  }
  EXPECT_LT(minimum_y,-3);EXPECT_LT(minimum_speed,5);
}
TEST(PathPlannerSuhyeon, ManeuverSpeedRespectsLateralAccelerationAndBrakesBeforeCurves) {
  auto map=road();pp::PathPlannerSuhyeonParameters parameters;parameters.avoidance_speed_mps=6;
  pp::PathPlannerSuhyeon core(parameters,map);interfaces::CompetitionVehicleStatus status;
  const auto path=core.process(ego(),status,obstacle(),route(map));
  ASSERT_GT(path.points.size(),10u);
  double minimum=6,maximum=0;
  for(std::size_t i=1;i+1<path.points.size();++i) {
    const auto& a=path.points[i-1].pose.pose.position;
    const auto& b=path.points[i].pose.pose.position;
    const auto& c=path.points[i+1].pose.pose.position;
    const double ux=b.x-a.x,uy=b.y-a.y,vx=c.x-b.x,vy=c.y-b.y;
    const double denominator=std::hypot(ux,uy)*std::hypot(vx,vy)*std::hypot(c.x-a.x,c.y-a.y);
    const double curvature=2*std::abs(ux*vy-uy*vx)/denominator;
    EXPECT_LE(path.points[i].velocity*path.points[i].velocity*curvature,parameters.maximum_lateral_acceleration_mps2+1e-6);
    const double previous=path.points[i-1].velocity,current=path.points[i].velocity;
    EXPECT_LE(previous*previous-current*current,2*parameters.stopping_deceleration_mps2*std::hypot(ux,uy)+1e-6);
    minimum=std::min(minimum,current);maximum=std::max(maximum,current);
  }
  EXPECT_LT(minimum,parameters.avoidance_speed_mps-.5);EXPECT_GT(maximum,5.9);
}

TEST(PathPlannerSuhyeon, LongerTransitionsReduceCurvatureWithoutRemovingAvoidance) {
  auto map=road();pp::PathPlannerSuhyeonParameters short_parameters,long_parameters;
  short_parameters.transition_length_m=6;long_parameters.transition_length_m=14;
  pp::PathPlannerSuhyeon short_core(short_parameters,map),long_core(long_parameters,map);
  interfaces::CompetitionVehicleStatus status;
  const auto short_path=short_core.process(ego(),status,obstacle(),route(map));
  const auto long_path=long_core.process(ego(),status,obstacle(),route(map));
  const auto maximum_curvature=[](const pp::Message& path) {
    double result=0;
    for(std::size_t i=1;i+1<path.points.size();++i) {
      const auto& a=path.points[i-1].pose.pose.position;const auto& b=path.points[i].pose.pose.position;
      const auto& c=path.points[i+1].pose.pose.position;
      const double ux=b.x-a.x,uy=b.y-a.y,vx=c.x-b.x,vy=c.y-b.y;
      result=std::max(result,2*std::abs(ux*vy-uy*vx)/(std::hypot(ux,uy)*std::hypot(vx,vy)*std::hypot(c.x-a.x,c.y-a.y)));
    }
    return result;
  };
  double minimum_y=0;for(const auto& point:long_path.points) minimum_y=std::min(minimum_y,point.pose.pose.position.y);
  EXPECT_LT(minimum_y,-3);EXPECT_LT(maximum_curvature(long_path),maximum_curvature(short_path)*.7);
}

TEST(PathPlannerSuhyeon, LongerReturnDoesNotChangeDepartureAndReducesReturnCurvature) {
  auto map=road();pp::PathPlannerSuhyeonParameters short_parameters,long_parameters;
  short_parameters.return_transition_length_m=10;long_parameters.return_transition_length_m=14;
  pp::PathPlannerSuhyeon short_core(short_parameters,map),long_core(long_parameters,map);
  interfaces::CompetitionVehicleStatus status;
  const auto a=short_core.process(ego(),status,obstacle(),route(map));
  const auto b=long_core.process(ego(),status,obstacle(),route(map));
  ASSERT_EQ(a.points.size(),b.points.size());
  double short_return_curvature=0,long_return_curvature=0;
  for(std::size_t i=1;i+1<a.points.size();++i) {
    const auto& p=a.points[i].pose.pose.position;const auto& q=b.points[i].pose.pose.position;
    if(p.x<=33) {EXPECT_NEAR(p.x,q.x,1e-9);EXPECT_NEAR(p.y,q.y,1e-9);}
    if(p.x<34) continue;
    const auto curvature=[&](const pp::Message& path) {
      const auto& x=path.points[i-1].pose.pose.position;const auto& y=path.points[i].pose.pose.position;
      const auto& z=path.points[i+1].pose.pose.position;
      const double ux=y.x-x.x,uy=y.y-x.y,vx=z.x-y.x,vy=z.y-y.y;
      return 2*std::abs(ux*vy-uy*vx)/(std::hypot(ux,uy)*std::hypot(vx,vy)*std::hypot(z.x-x.x,z.y-x.y));
    };
    short_return_curvature=std::max(short_return_curvature,curvature(a));
    long_return_curvature=std::max(long_return_curvature,curvature(b));
  }
  EXPECT_LT(long_return_curvature,short_return_curvature*.7);
  EXPECT_NEAR(b.points.back().pose.pose.position.y,0,1e-9);
}
TEST(PathPlannerSuhyeon, PreferredLongReturnUsesAvailableSpaceWithoutLosingAvoidance) {
  auto map=road();pp::PathPlannerSuhyeonParameters parameters;
  parameters.local_path_length_m=36;parameters.return_transition_length_m=24;
  pp::PathPlannerSuhyeon core(parameters,map);interfaces::CompetitionVehicleStatus status;
  const auto path=core.process(ego(),status,obstacle(),route(map));
  ASSERT_GT(path.points.size(),10u);
  double minimum_y=0;
  for(const auto& point:path.points) minimum_y=std::min(minimum_y,point.pose.pose.position.y);
  EXPECT_LT(minimum_y,-3);
  EXPECT_NEAR(path.points.back().pose.pose.position.y,0,1e-9);
  EXPECT_NEAR(path.points.back().pose.pose.position.x,46,1e-9);
  EXPECT_GT(path.points.front().velocity,0);
}

TEST(PathPlannerSuhyeon, AvoidanceLeadMovesLateralDepartureEarlier) {
  auto map=road(true,true,true);pp::PathPlannerSuhyeonParameters original,earlier;
  original.avoidance_lead_m=0;earlier.avoidance_lead_m=2;
  pp::PathPlannerSuhyeon old_core(original,map),new_core(earlier,map);
  interfaces::CompetitionVehicleStatus status;
  auto observed=obstacle();observed.objects.front().position.x=observed.objects.front().bbox_pose.position.x=35;
  const auto a=old_core.process(ego(),status,observed,route(map,true));
  const auto b=new_core.process(ego(),status,observed,route(map,true));
  const auto departure=[](const pp::Message& path) {
    for(const auto& point:path.points) if(point.pose.pose.position.y<-.1) return point.pose.pose.position.x;
    return 1e9;
  };
  EXPECT_LT(departure(b),departure(a)-1);
  EXPECT_GT(b.points.front().velocity,0);
}
TEST(PathPlannerSuhyeon, NormalLaneChangePersistsAfterPassingSourceLaneEnd) {
  auto map=segmentedRoad();pp::PathPlannerSuhyeon core({},map);interfaces::CompetitionVehicleStatus status;
  interfaces::Objects empty;
  const auto initial=core.process(ego(),status,empty,segmentedRoute(map,true));
  ASSERT_GT(initial.points.size(),10u);
  // Deliberately fail to steer; the fixed target must remain visible to control.
  const auto next=core.process(ego(1.1,35,0),status,empty,segmentedRoute(map,true));
  ASSERT_GT(next.points.size(),10u);
  EXPECT_GE(pathLength(next),49.9);
  EXPECT_LT(next.points.front().pose.pose.position.y,-3.0);
  for(const auto& point:next.points) EXPECT_TRUE(std::isnan(point.velocity));
}
TEST(PathPlannerSuhyeon, HighSpeedNormalLaneChangeUsesLongHorizonAndGentleCurvature) {
  auto map=road();pp::PathPlannerSuhyeonParameters parameters;pp::PathPlannerSuhyeon core(parameters,map);
  interfaces::CompetitionVehicleStatus status;status.velocity_x_mps=25;
  auto vehicle=ego();vehicle.twist.twist.linear.x=25;
  const pp::Route lateral=lanelet::routing::LaneletPath({map.map->laneletLayer.get(1000),map.map->laneletLayer.get(2000)});
  const auto path=core.process(vehicle,status,interfaces::Objects{},lateral);
  ASSERT_GT(path.points.size(),100u);EXPECT_GT(pathLength(path),90);
  double minimum_y=0;
  for(std::size_t i=1;i+1<path.points.size();++i) {
    const auto& a=path.points[i-1].pose.pose.position;const auto& b=path.points[i].pose.pose.position;
    const auto& c=path.points[i+1].pose.pose.position;
    const double ux=b.x-a.x,uy=b.y-a.y,vx=c.x-b.x,vy=c.y-b.y;
    const double curvature=2*std::abs(ux*vy-uy*vx)/(std::hypot(ux,uy)*std::hypot(vx,vy)*std::hypot(c.x-a.x,c.y-a.y));
    EXPECT_LE(25*25*curvature,parameters.maximum_lateral_acceleration_mps2+.02);
    if(b.x<30) EXPECT_GT(b.y,-.3);
    minimum_y=std::min(minimum_y,b.y);
  }
  EXPECT_LT(minimum_y,-3);
}

TEST(PathPlannerSuhyeon, DynamicZoneStopsOnFirstUnconfirmedObservationWithoutLaneChange) {
  auto map=road();pp::PathPlannerSuhyeonParameters p;
  p.dynamic_zone_enabled=true;p.dynamic_zone_min_x_m=0;p.dynamic_zone_max_x_m=100;
  p.dynamic_zone_min_y_m=-1;p.dynamic_zone_max_y_m=1;
  pp::PathPlannerSuhyeon core(p,map);interfaces::CompetitionVehicleStatus status;
  auto object=obstacle();object.objects.front().velocity_available=false;
  const auto path=core.process(ego(),status,object,route(map));
  ASSERT_TRUE(stopped(path));
  for(const auto& point:path.points)EXPECT_NEAR(point.pose.pose.position.y,0,1e-9);
}
TEST(PathPlannerSuhyeon, DynamicZoneIgnoresFarAndOffPathObjects) {
  auto map=road();pp::PathPlannerSuhyeonParameters p;
  p.dynamic_zone_enabled=true;p.dynamic_zone_min_x_m=0;p.dynamic_zone_max_x_m=100;
  p.dynamic_zone_min_y_m=-1;p.dynamic_zone_max_y_m=1;
  pp::PathPlannerSuhyeon core(p,map);interfaces::CompetitionVehicleStatus status;
  auto far=obstacle();far.objects.front().bbox_pose.position.x=90;far.objects.front().position.x=90;
  EXPECT_FALSE(stopped(core.process(ego(),status,far,route(map))));
  auto side=obstacle(2);side.objects.front().bbox_pose.position.y=8;side.objects.front().position.y=8;
  EXPECT_FALSE(stopped(core.process(ego(2),status,side,route(map))));
}
TEST(PathPlannerSuhyeon, DynamicZoneWaitsForTrackExpiryAndClearIntervalBeforeRelease) {
  auto map=road();pp::PathPlannerSuhyeonParameters p;
  p.dynamic_zone_enabled=true;p.dynamic_zone_min_x_m=0;p.dynamic_zone_max_x_m=100;
  p.dynamic_zone_min_y_m=-1;p.dynamic_zone_max_y_m=1;
  pp::PathPlannerSuhyeon core(p,map);interfaces::CompetitionVehicleStatus status;
  ASSERT_TRUE(stopped(core.process(ego(1),status,obstacle(1),route(map))));
  interfaces::Objects clear;clear.header.stamp.fromSec(1.5);
  EXPECT_TRUE(stopped(core.process(ego(1.5),status,clear,route(map))));
  clear.header.stamp.fromSec(2.1);
  EXPECT_FALSE(stopped(core.process(ego(2.1),status,clear,route(map))));
}
