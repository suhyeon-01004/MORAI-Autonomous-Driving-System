#include <path_planner/cores/roundabout_suhyeon.hpp>
#include <path_planner/parameters/roundabout_suhyeon.hpp>
#include <path_planner/parameters/shared_map.hpp>
#include <gtest/gtest.h>

namespace {
namespace pp=path_planner;
struct Fixture {
  pp::SharedMap shared{pp::SharedMapParameters{std::make_shared<lanelet::LaneletMap>()}};
  pp::Route route;
  pp::RoundaboutSuhyeonParameters p;
  Fixture() {
    ros::Time::init();
    lanelet::Lanelet approach(1,lanelet::LineString3d(2,{lanelet::Point3d(3,-2,-40,0),lanelet::Point3d(4,-2,40,0)}),
        lanelet::LineString3d(5,{lanelet::Point3d(6,2,-40,0),lanelet::Point3d(7,2,40,0)}));
    shared.map->add(approach);route=lanelet::routing::LaneletPath({approach});
    lanelet::Points3d left,right,center;
    for(int i=0;i<=120;++i) {
      const double a=6.283185307179586*i/120;
      left.emplace_back(1000+i,8*std::sin(a),-8*std::cos(a),0);
      right.emplace_back(2000+i,12*std::sin(a),-12*std::cos(a),0);
      center.emplace_back(3000+i,10*std::sin(a),-10*std::cos(a),0);
    }
    lanelet::Lanelet ring(8,lanelet::LineString3d(9,left),lanelet::LineString3d(10,right));
    ring.setCenterline(lanelet::LineString3d(11,center));shared.map->add(ring);
    p.ring_lanelet_ids={8};p.center_x_m=0;p.center_y_m=0;p.stop_x_m=0;p.stop_y_m=-12;
    p.merge_x_m=0;p.merge_y_m=-10;p.minimum_stop_sec=.2;p.gap_confirmation_sec=.2;
  }
  nav_msgs::Odometry ego(double time,double y=-16.845008) {
    nav_msgs::Odometry result;result.header.stamp.fromSec(time);result.pose.pose.position.y=y;
    result.pose.pose.orientation.z=std::sin(3.141592653589793/4);result.pose.pose.orientation.w=std::cos(3.141592653589793/4);return result;
  }
  interfaces::Objects objects(double time,std::initializer_list<double> angles={},bool known=true) {
    interfaces::Objects result;result.header.stamp.fromSec(time);unsigned id=0;
    for(double a:angles) {
      interfaces::Object object;object.id=++id;object.bbox_pose.position.x=10*std::sin(a);object.bbox_pose.position.y=-10*std::cos(a);
      object.position=object.bbox_pose.position;object.bbox_pose.orientation.z=std::sin(a/2);object.bbox_pose.orientation.w=std::cos(a/2);
      object.bbox_size.x=4;object.bbox_size.y=1.8;object.bbox_size.z=1.5;
      object.velocity_available=known;object.velocity.x=2*std::cos(a);object.velocity.y=2*std::sin(a);result.objects.push_back(object);
    }
    return result;
  }
};
bool stopped(const pp::Message& path) {
  return std::all_of(path.points.begin(),path.points.end(),[](const interfaces::PathPoint& point){return point.velocity==0;});
}
}
TEST(RoundaboutSuhyeon, StopsOnceThenCommitsEmptyGapOnUnchangedLaneletGeometry) {
  Fixture f;pp::RoundaboutSuhyeon core(f.p,f.shared);interfaces::CompetitionVehicleStatus status;
  EXPECT_TRUE(stopped(core.process(f.ego(1),status,f.objects(1),f.route)));
  EXPECT_TRUE(stopped(core.process(f.ego(1.3),status,f.objects(1.3),f.route)));
  EXPECT_TRUE(stopped(core.process(f.ego(1.4),status,f.objects(1.4),f.route)));
  const auto entered=core.process(f.ego(1.7),status,f.objects(1.7),f.route);
  EXPECT_FALSE(stopped(entered));
  for(const auto& point:entered.points)EXPECT_NEAR(point.pose.pose.position.x,0,1e-9);
  EXPECT_FALSE(stopped(core.process(f.ego(1.8),status,f.objects(1.8),f.route)));
}
TEST(RoundaboutSuhyeon, PassedLeaderDoesNotPermitEntryBeforeCloselyFollowingSecondVehicle) {
  Fixture f;pp::RoundaboutSuhyeon core(f.p,f.shared);interfaces::CompetitionVehicleStatus status;
  core.process(f.ego(1),status,f.objects(1,{1.2,-.2}),f.route);
  core.process(f.ego(1.3),status,f.objects(1.3,{1.2,-.2}),f.route);
  for(double time:{1.4,1.7,2.0})EXPECT_TRUE(stopped(core.process(f.ego(time),status,f.objects(time,{1.2,-.2}),f.route)));
}
TEST(RoundaboutSuhyeon, CanEnterBehindPassedLeaderWhenFollowingGapIsLarge) {
  Fixture f;pp::RoundaboutSuhyeon core(f.p,f.shared);interfaces::CompetitionVehicleStatus status;
  core.process(f.ego(1),status,f.objects(1,{1.2}),f.route);
  core.process(f.ego(1.3),status,f.objects(1.3,{1.2}),f.route);
  core.process(f.ego(1.4),status,f.objects(1.4,{1.2}),f.route);
  EXPECT_FALSE(stopped(core.process(f.ego(1.7),status,f.objects(1.7,{1.2}),f.route)));
}
TEST(RoundaboutSuhyeon, UnknownCirculatingVelocityKeepsEntryClosed) {
  Fixture f;pp::RoundaboutSuhyeon core(f.p,f.shared);interfaces::CompetitionVehicleStatus status;
  core.process(f.ego(1),status,f.objects(1,{-1},false),f.route);
  core.process(f.ego(1.3),status,f.objects(1.3,{-1},false),f.route);
  auto objects=f.objects(1.7,{-1},false);objects.objects.front().id=99;
  EXPECT_TRUE(stopped(core.process(f.ego(1.7),status,objects,f.route)));
}
TEST(RoundaboutSuhyeon, EntryRequiresRealStopNotJustWaitingWhileRolling) {
  Fixture f;pp::RoundaboutSuhyeon core(f.p,f.shared);interfaces::CompetitionVehicleStatus status;status.velocity_x_mps=1;
  for(double time:{1.0,3.0,5.0})EXPECT_TRUE(stopped(core.process(f.ego(time),status,f.objects(time),f.route)));
  status.velocity_x_mps=0;
  EXPECT_TRUE(stopped(core.process(f.ego(5.1),status,f.objects(5.1),f.route)));
  EXPECT_TRUE(stopped(core.process(f.ego(5.2),status,f.objects(5.2),f.route)));
}
TEST(RoundaboutSuhyeon, LoadsActualMapRingAndKeepsSourceCenterlineAtApproach) {
  const std::string root=NP_PACKAGE_DIR;
  auto parameters=pp::loadRoundaboutSuhyeonParameters(node_pipeline::ParamReader::fromFile(
      root+"/config/path_planner/parameters/roundabout_suhyeon.yaml",root));
  EXPECT_EQ(parameters.ring_lanelet_ids.size(),11u);
  EXPECT_NEAR(parameters.cruise_speed_mps,15.0/3.6,1e-9);
}

TEST(RoundaboutSuhyeon, FollowingDoesNotStopForDistantMovingLeaderOnSamePath) {
  Fixture f;pp::RoundaboutSuhyeon core(f.p,f.shared);interfaces::CompetitionVehicleStatus status;status.velocity_x_mps=3;
  auto objects=f.objects(1);interfaces::Object leader;leader.id=1;
  leader.bbox_pose.position.y=10;leader.position=leader.bbox_pose.position;
  leader.bbox_pose.orientation.w=1;leader.bbox_size.x=4;leader.bbox_size.y=1.8;leader.bbox_size.z=1.5;
  leader.velocity_available=true;leader.velocity.y=2;objects.objects.push_back(leader);
  const auto path=core.process(f.ego(1,-9),status,objects,f.route);
  EXPECT_FALSE(stopped(path));EXPECT_GT(path.points.front().velocity,0);
}
TEST(RoundaboutSuhyeon, FollowingStopsForImmediatePhysicalOverlap) {
  Fixture f;pp::RoundaboutSuhyeon core(f.p,f.shared);interfaces::CompetitionVehicleStatus status;
  auto objects=f.objects(1);interfaces::Object leader;leader.id=1;
  leader.bbox_pose.position.y=-5;leader.position=leader.bbox_pose.position;
  leader.bbox_pose.orientation.w=1;leader.bbox_size.x=4;leader.bbox_size.y=1.8;leader.bbox_size.z=1.5;
  leader.velocity_available=true;objects.objects.push_back(leader);
  EXPECT_TRUE(stopped(core.process(f.ego(1,-9),status,objects,f.route)));
}
TEST(RoundaboutSuhyeon, ActualMapApproachAndRingStayOnExistingLaneletCenterlines) {
  const std::string root=NP_PACKAGE_DIR;
  auto parameters=pp::loadRoundaboutSuhyeonParameters(node_pipeline::ParamReader::fromFile(
      root+"/config/path_planner/parameters/roundabout_suhyeon.yaml",root));
  pp::SharedMap map(pp::loadSharedMapParameters(node_pipeline::ParamReader::fromFile(
      root+"/config/path_planner/parameters/shared_map.yaml",root)));
  lanelet::ConstLanelets lanes;
  for(lanelet::Id id:{108759,110234,110255,110325,110261,110266,110022})lanes.push_back(map.map->laneletLayer.get(id));
  pp::Route route=lanelet::routing::LaneletPath(lanes);
  pp::RoundaboutSuhyeon core(parameters,map);interfaces::CompetitionVehicleStatus status;interfaces::Objects objects;
  nav_msgs::Odometry ego;ego.header.stamp.fromSec(1);ego.pose.pose.position.x=-99.4;ego.pose.pose.position.y=300;ego.pose.pose.orientation.w=1;
  const auto path=core.process(ego,status,objects,route);ASSERT_GT(path.points.size(),20u);
  for(const auto& point:path.points) {
    double closest=1e9;const lanelet::BasicPoint2d p(point.pose.pose.position.x,point.pose.pose.position.y);
    for(const auto& lane:lanes) {
      const auto center=lane.centerline3d().basicLineString();
      for(std::size_t i=1;i<center.size();++i) {
        const auto a=center[i-1].head<2>().eval(),d=(center[i]-center[i-1]).head<2>().eval();
        const double t=std::max(0.0,std::min(1.0,(p-a).dot(d)/d.squaredNorm()));
        closest=std::min(closest,(p-a-t*d).norm());
      }
    }
    EXPECT_LT(closest,1e-6);
  }
}

TEST(RoundaboutSuhyeon, ApproachBrakesByDistanceWithoutEarlyFifteenKphCruiseCap) {
  Fixture f;pp::RoundaboutSuhyeon core(f.p,f.shared);interfaces::CompetitionVehicleStatus status;
  const auto far=core.process(f.ego(1,-35),status,f.objects(1),f.route);
  EXPECT_GT(far.points.front().velocity,f.p.cruise_speed_mps);
  EXPECT_LE(far.points.front().velocity,f.p.approach_speed_mps);
  const auto near=core.process(f.ego(2,-18),status,f.objects(2),f.route);
  EXPECT_LT(near.points.front().velocity,far.points.front().velocity);
}

TEST(RoundaboutSuhyeon, AcceptsTimeSeparatedPassageWhileNpcRemainsInCirculatingRoad) {
  Fixture f;pp::RoundaboutSuhyeon core(f.p,f.shared);interfaces::CompetitionVehicleStatus status;
  auto observe=[&](double time) {
    const double leader_angle=1.2+0.2*(time-1),next_angle=-1.5+1.2*(time-1);
    auto objects=f.objects(time,{leader_angle,next_angle});
    auto& next=objects.objects.back();next.velocity.x=12*std::cos(next_angle);next.velocity.y=12*std::sin(next_angle);
    return core.process(f.ego(time),status,objects,f.route);
  };
  observe(1);observe(1.3);observe(1.4);
  EXPECT_FALSE(stopped(observe(1.7)));
}

TEST(RoundaboutSuhyeon, RejectsVehicleThatWouldOverlapLaterInCompleteEntry) {
  Fixture f;pp::RoundaboutSuhyeon core(f.p,f.shared);interfaces::CompetitionVehicleStatus status;
  auto observe=[&](double time) {
    const double angle=-0.82+0.2*(time-1);
    return core.process(f.ego(time),status,f.objects(time,{angle}),f.route);
  };
  observe(1);observe(1.3);
  EXPECT_TRUE(stopped(observe(1.4)));
  EXPECT_TRUE(stopped(observe(1.7)));
}
