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
TEST(RoundaboutSuhyeon, UnknownVehicleNearMergeKeepsEntryClosed) {
  Fixture f;pp::RoundaboutSuhyeon core(f.p,f.shared);interfaces::CompetitionVehicleStatus status;
  core.process(f.ego(1),status,f.objects(1,{-.2},false),f.route);
  core.process(f.ego(1.3),status,f.objects(1.3,{-.2},false),f.route);
  auto objects=f.objects(1.7,{-.2},false);objects.objects.front().id=99;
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

TEST(RoundaboutSuhyeon, DistantUnknownObjectDoesNotVetoWholeCircle) {
  Fixture f;pp::RoundaboutSuhyeon core(f.p,f.shared);interfaces::CompetitionVehicleStatus status;
  auto observe=[&](double t){return core.process(f.ego(t),status,f.objects(t,{3.14},false),f.route);};
  observe(1);observe(1.3);observe(1.4);EXPECT_FALSE(stopped(observe(1.7)));
}
TEST(RoundaboutSuhyeon, ChangedPartialBoxDoesNotInventOncomingVelocity) {
  Fixture f;pp::RoundaboutSuhyeon core(f.p,f.shared);interfaces::CompetitionVehicleStatus status;
  auto observe=[&](double time,double angle) {
    auto objects=f.objects(time,{1.2,angle});
    objects.objects.back().velocity_available=false;
    return core.process(f.ego(time),status,objects,f.route);
  };
  observe(1,1.4);observe(1.3,1.1);observe(1.4,1.4);
  EXPECT_FALSE(stopped(observe(1.7,1.1)));
}
#include <fstream>
#include <cstdlib>
#include <ros/serialization.h>
namespace {
template<class T> T replayRead(std::istream& stream) {
  std::uint32_t length=0;stream.read(reinterpret_cast<char*>(&length),sizeof(length));
  std::vector<std::uint8_t> bytes(length);stream.read(reinterpret_cast<char*>(bytes.data()),length);
  ros::serialization::IStream input(bytes.data(),length);T message;ros::serialization::deserialize(input,message);return message;
}
}
TEST(RoundaboutSuhyeon, RecordedPartialBoxDoesNotInterruptAcceptedEntry) {
  const auto* filename=std::getenv("SUHYEON_ROUNDABOUT_REPLAY");
  if(!filename)GTEST_SKIP()<<"Set SUHYEON_ROUNDABOUT_REPLAY to exported bag inputs";
  const std::string root=NP_PACKAGE_DIR;
  auto params=pp::loadRoundaboutSuhyeonParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/roundabout_suhyeon.yaml",root));
  pp::SharedMap shared(pp::loadSharedMapParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/shared_map.yaml",root)));
  pp::RoundaboutSuhyeon core(params,shared);std::ifstream stream(filename,std::ios::binary);ASSERT_TRUE(stream.good());
  unsigned checked=0;bool entered=false;double time=0;
  std::ofstream trace("/tmp/roundabout-bag-fixed-trace.csv");
  while(stream.read(reinterpret_cast<char*>(&time),sizeof(time))) {
    auto ego=replayRead<nav_msgs::Odometry>(stream);auto status=replayRead<interfaces::CompetitionVehicleStatus>(stream);
    auto objects=replayRead<interfaces::Objects>(stream);auto recorded=replayRead<interfaces::Path>(stream);
    lanelet::Points3d points;long id=10000000;
    for(const auto& p:recorded.points)points.emplace_back(id++,p.pose.pose.position.x,p.pose.pose.position.y,p.pose.pose.position.z);
    lanelet::Lanelet lane(9999998,lanelet::LineString3d(9999996,points),lanelet::LineString3d(9999997,points));
    lane.setCenterline(lanelet::LineString3d(9999999,points));pp::Route route=lanelet::routing::LaneletPath({lane});
    const auto path=core.process(ego,status,objects,route);
    trace<<time<<","<<path.points.front().velocity<<"\n";
    if(time>8.4 && time<9 && !stopped(path))entered=true;
    if(time>=11.76 && time<11.95) {EXPECT_FALSE(stopped(path))<<"false partial-box stop at "<<time;++checked;}
  }
  EXPECT_TRUE(entered);EXPECT_GT(checked,0u);
}

TEST(RoundaboutSuhyeon, MovingLeaderInsideDesiredGapDoesNotCommandFullStop) {
  Fixture f;pp::RoundaboutSuhyeon core(f.p,f.shared);interfaces::CompetitionVehicleStatus status;
  auto objects=f.objects(1);interfaces::Object leader;leader.id=1;
  leader.bbox_pose.position.y=-1.655;leader.bbox_pose.orientation.w=1;
  leader.bbox_size.x=4;leader.bbox_size.y=1.8;leader.bbox_size.z=1.5;
  leader.velocity_available=true;leader.velocity.y=3;objects.objects.push_back(leader);
  EXPECT_GT(core.process(f.ego(1,-9),status,objects,f.route).points.front().velocity,0);
}
TEST(RoundaboutSuhyeon, FasterTrailingVehicleDoesNotCommandBrakingToYield) {
  Fixture f;pp::RoundaboutSuhyeon core(f.p,f.shared);interfaces::CompetitionVehicleStatus status;
  auto objects=f.objects(1);interfaces::Object follower;follower.id=1;
  follower.bbox_pose.position.y=-16;follower.bbox_pose.orientation.w=1;
  follower.bbox_size.x=4;follower.bbox_size.y=1.8;follower.bbox_size.z=1.5;
  follower.velocity_available=true;follower.velocity.y=6;objects.objects.push_back(follower);
  EXPECT_GT(core.process(f.ego(1,-9),status,objects,f.route).points.front().velocity,0);
}
TEST(RoundaboutSuhyeon, RecordedNpcFlowWithAdvancingEgoCompletesEntryWithoutStopCommands) {
  const auto* filename=std::getenv("SUHYEON_ROUNDABOUT_REPLAY");
  if(!filename)GTEST_SKIP()<<"Set SUHYEON_ROUNDABOUT_REPLAY to exported bag inputs";
  const std::string root=NP_PACKAGE_DIR;
  auto params=pp::loadRoundaboutSuhyeonParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/roundabout_suhyeon.yaml",root));
  pp::SharedMap shared(pp::loadSharedMapParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/shared_map.yaml",root)));
  // Recorded NPC world poses are replayed. Ego follows the Lanelet path exactly
  // with a bounded launch/brake model; this does not simulate MPC or NPC reaction.
  for(double launch_acceleration:{1.2,2.4}) {
    pp::RoundaboutSuhyeon core(params,shared);std::ifstream stream(filename,std::ios::binary);ASSERT_TRUE(stream.good());
    lanelet::BasicLineString3d line;lanelet::Points3d center;double time=0,previous=0,speed=0,station=0,first_go=-1;
    unsigned checked=0;std::ofstream trace("/tmp/roundabout-advancing-ego-"+std::to_string(launch_acceleration)+".csv");
    while(stream.read(reinterpret_cast<char*>(&time),sizeof(time))) {
      auto ego=replayRead<nav_msgs::Odometry>(stream);auto status=replayRead<interfaces::CompetitionVehicleStatus>(stream);
      auto objects=replayRead<interfaces::Objects>(stream);auto recorded=replayRead<interfaces::Path>(stream);
      if(line.empty())for(const auto& point:recorded.points) {
        const auto& p=point.pose.pose.position;line.push_back({p.x,p.y,p.z});center.emplace_back(2000000+center.size(),p.x,p.y,p.z);
      }
      const double dt=time-previous;station+=speed*dt;double remaining=station;std::size_t index=1;
      for(;index+1<line.size();++index) {
        const double length=(line[index]-line[index-1]).head<2>().norm();if(remaining<=length)break;remaining-=length;
      }
      const auto delta=(line[index]-line[index-1]).eval();const double length=delta.head<2>().norm();
      const auto position=(line[index-1]+std::min(1.0,remaining/length)*delta).eval();const double yaw=std::atan2(delta.y(),delta.x());
      ego.pose.pose.position.x=position.x();ego.pose.pose.position.y=position.y();ego.pose.pose.orientation.z=std::sin(yaw/2);ego.pose.pose.orientation.w=std::cos(yaw/2);
      status.velocity_x_mps=speed;
      lanelet::Lanelet lane(999998,lanelet::LineString3d(999996,center),lanelet::LineString3d(999997,center));lane.setCenterline(lanelet::LineString3d(999999,center));
      pp::Route route=lanelet::routing::LaneletPath({lane});const auto path=core.process(ego,status,objects,route);const double target=path.points.front().velocity;
      trace<<time<<","<<position.x()<<","<<position.y()<<","<<speed<<","<<target<<"\n";
      if(first_go<0 && target>0)first_go=time;
      if(first_go>=0 && station<50) {EXPECT_GT(target,0)<<"stop at "<<time<<" acceleration="<<launch_acceleration;++checked;}
      const double acceleration=target>speed?launch_acceleration:3;
      speed+=std::max(-acceleration*dt,std::min(acceleration*dt,target-speed));previous=time;
    }
    EXPECT_GT(first_go,0);EXPECT_LT(first_go,4);EXPECT_GT(station,25);EXPECT_GT(checked,50u);
  }
}
