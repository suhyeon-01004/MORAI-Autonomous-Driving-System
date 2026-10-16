#include <path_planner/cores/highway_suhyeon.hpp>
#include <path_planner/parameters/highway_suhyeon.hpp>
#include <path_planner/parameters/shared_map.hpp>
#include <gtest/gtest.h>
namespace {
namespace pp=path_planner;
struct HighwayFixture {
 pp::SharedMap shared{pp::SharedMapParameters{std::make_shared<lanelet::LaneletMap>()}};
 pp::HighwaySuhyeonParameters params;pp::Route route;long id=1;
 lanelet::LineString3d edge(double y){lanelet::LineString3d line(id++,{lanelet::Point3d(id++,-20,y,0),lanelet::Point3d(id++,600,y,0)});line.attributes()["type"]="line_thin";line.attributes()["subtype"]="dashed";return line;}
 HighwayFixture(){params.gap_confirmation_sec=.3;ros::Time::init();auto shared_edge=edge(1.75);lanelet::Lanelet source(id++,shared_edge,edge(-1.75)),target(id++,edge(5.25),shared_edge);
  for(auto lane:{source,target}){lane.attributes()["subtype"]="road";lane.attributes()["location"]="urban";lane.attributes()["one_way"]="yes";shared.map->add(lane);}
  route=lanelet::routing::LaneletPath({source,target});
 }
 nav_msgs::Odometry ego(double t,double x=0,double y=0){nav_msgs::Odometry e;e.header.stamp.fromSec(t);e.pose.pose.position.x=x;e.pose.pose.position.y=y;e.pose.pose.orientation.w=1;e.twist.twist.linear.x=10;return e;}
 interfaces::CompetitionVehicleStatus status(){interfaces::CompetitionVehicleStatus s;s.velocity_x_mps=10;return s;}
 interfaces::Objects objects(double t,double x=1000,double vx=10,bool known=true,double y=3.5){interfaces::Objects o;o.header.stamp.fromSec(t);if(x!=1000){interfaces::Object a;a.id=1;a.bbox_pose.position.x=x;a.bbox_pose.position.y=y;a.bbox_pose.orientation.w=1;a.bbox_size.x=4;a.bbox_size.y=1.8;a.bbox_size.z=1.5;a.velocity_available=known;a.velocity.x=vx;o.objects.push_back(a);}return o;}
};
double maximumY(const pp::Message& p){double y=-1e9;for(auto&pt:p.points)y=std::max(y,pt.pose.pose.position.y);return y;}
}
TEST(HighwaySuhyeon, EmptyGapConfirmsAndKeepsCommittedGeometry){HighwayFixture f;pp::HighwaySuhyeon core(f.params,f.shared);
 auto waiting=core.process(f.ego(1),f.status(),f.objects(1),f.route);EXPECT_NEAR(maximumY(waiting),0,1e-6);
 auto change=core.process(f.ego(1.5),f.status(),f.objects(1.5),f.route);EXPECT_GT(maximumY(change),3);ASSERT_GT(change.points.size(),20u);
 auto active=core.process(f.ego(1.6,1,.1),f.status(),f.objects(1.6,-25,25),f.route);EXPECT_GT(maximumY(active),3);EXPECT_GT(active.points.front().velocity,0);EXPECT_LE(active.points.front().velocity,f.params.entry_speed_mps);
}
TEST(HighwaySuhyeon, FastApproachingRearVehicleKeepsCurrentLane){HighwayFixture f;pp::HighwaySuhyeon c(f.params,f.shared);c.process(f.ego(1),f.status(),f.objects(1,-30,20),f.route);
 auto p=c.process(f.ego(1.5),f.status(),f.objects(1.5,-30,20),f.route);EXPECT_NEAR(maximumY(p),0,1e-6);EXPECT_GT(p.points.front().velocity,0);
}
TEST(HighwaySuhyeon, SlowerCloseFrontVehicleKeepsCurrentLane){HighwayFixture f;pp::HighwaySuhyeon c(f.params,f.shared);c.process(f.ego(1),f.status(),f.objects(1,20,5),f.route);
 EXPECT_NEAR(maximumY(c.process(f.ego(1.5),f.status(),f.objects(1.5,20,5),f.route)),0,1e-6);
}
TEST(HighwaySuhyeon, RearCarAtMatchingSpeedWithSpaceAllowsChange){HighwayFixture f;pp::HighwaySuhyeon c(f.params,f.shared);c.process(f.ego(1),f.status(),f.objects(1,-40,10),f.route);
 EXPECT_GT(maximumY(c.process(f.ego(1.5),f.status(),f.objects(1.5,-40,10),f.route)),3);
}
TEST(HighwaySuhyeon, OtherLaneTrafficDoesNotBlockTargetGap){HighwayFixture f;pp::HighwaySuhyeon c(f.params,f.shared);c.process(f.ego(1),f.status(),f.objects(1,10,5,true,7),f.route);
 EXPECT_GT(maximumY(c.process(f.ego(1.5),f.status(),f.objects(1.5,10,5,true,7),f.route)),3);
}
TEST(HighwaySuhyeon, UnknownTargetMotionWaitsUntilMeasured){HighwayFixture f;pp::HighwaySuhyeon c(f.params,f.shared);c.process(f.ego(1),f.status(),f.objects(1,-30,0,false),f.route);
 EXPECT_NEAR(maximumY(c.process(f.ego(1.5),f.status(),f.objects(1.5,-30,0,false),f.route)),0,1e-6);
 c.process(f.ego(2),f.status(),f.objects(2,-40,10),f.route);
 EXPECT_GT(maximumY(c.process(f.ego(2.5),f.status(),f.objects(2.5,-40,10),f.route)),3);
}
TEST(HighwaySuhyeon, ActualHighwayRouteProvidesEntryTwoChangesAndExit){const std::string root=NP_PACKAGE_DIR;
 auto p=pp::loadHighwaySuhyeonParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/highway_suhyeon.yaml",root));
 pp::SharedMap shared(pp::loadSharedMapParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/shared_map.yaml",root)));
 auto rules=lanelet::traffic_rules::TrafficRulesFactory::create(lanelet::Locations::Germany,lanelet::Participants::Vehicle);auto graph=lanelet::routing::RoutingGraph::build(*shared.map,*rules);
 const std::vector<std::pair<lanelet::Id,lanelet::Id>> transitions={{96938,96937},{97093,97095},{112963,97452},{97876,97877}};
 for(const auto& pair:transitions){const auto source=shared.map->laneletLayer.get(pair.first),target=shared.map->laneletLayer.get(pair.second);auto left=graph->left(source),right=graph->right(source);ASSERT_TRUE((left&&*left==target)||(right&&*right==target))<<pair.first;
  lanelet::ConstLanelets lanes={source,target};lanelet::ConstLanelet next=target;for(int i=0;i<10;++i){auto following=graph->following(next,false);if(following.empty())break;next=following.front();lanes.push_back(next);}
  pp::Route route=lanelet::routing::LaneletPath(lanes);p.cruise_speed_mps=p.entry_speed_mps;p.gap_confirmation_sec=.3;pp::HighwaySuhyeon core(p,shared);nav_msgs::Odometry ego;ego.pose.pose.orientation.w=1;const auto q=source.centerline3d().front();ego.pose.pose.position.x=q.x();ego.pose.pose.position.y=q.y();ego.pose.pose.position.z=q.z();interfaces::CompetitionVehicleStatus status;status.velocity_x_mps=10;interfaces::Objects objects;
  ego.header.stamp.fromSec(1);core.process(ego,status,objects,route);ego.header.stamp.fromSec(1.5);auto path=core.process(ego,status,objects,route);EXPECT_GT(path.points.size(),3u)<<pair.first;
 }
}
TEST(HighwaySuhyeon, AttemptsNextLaneImmediatelyAfterEachCompletedChange){HighwayFixture f;
 auto target=(*f.route)[1];auto edge3=f.edge(8.75);lanelet::Lanelet third(f.id++,edge3,f.shared.map->laneletLayer.get(target.id()).leftBound()),fourth(f.id++,f.edge(12.25),edge3);
 for(auto lane:{third,fourth}){lane.attributes()["subtype"]="road";lane.attributes()["location"]="urban";lane.attributes()["one_way"]="yes";f.shared.map->add(lane);}
 pp::HighwaySuhyeon core(f.params,f.shared);
 core.process(f.ego(1),f.status(),f.objects(1),f.route);EXPECT_GT(maximumY(core.process(f.ego(1.5),f.status(),f.objects(1.5),f.route)),3);
 pp::Route second_route=lanelet::routing::LaneletPath({target,third});
 core.process(f.ego(2,80,3.5),f.status(),f.objects(2),second_route);
 EXPECT_GT(maximumY(core.process(f.ego(2.5,80,3.5),f.status(),f.objects(2.5),second_route)),6.5);
 pp::Route third_route=lanelet::routing::LaneletPath({third,fourth});core.process(f.ego(3,240,7),f.status(),f.objects(3),third_route);
 EXPECT_GT(maximumY(core.process(f.ego(3.5,240,7),f.status(),f.objects(3.5),third_route)),10);
}
TEST(HighwaySuhyeon, ActualMapAttemptsAllThreeChangesSoonAfterEntry){const std::string root=NP_PACKAGE_DIR;
 auto params=pp::loadHighwaySuhyeonParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/highway_suhyeon.yaml",root));
 pp::SharedMap shared(pp::loadSharedMapParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/shared_map.yaml",root)));params.cruise_speed_mps=params.entry_speed_mps;params.gap_confirmation_sec=.3;pp::HighwaySuhyeon core(params,shared);
 lanelet::ConstLanelets candidates;
 for(const auto& lane:shared.map->laneletLayer){const auto c=lane.centerline3d().basicLineString();if(c.front().x()>50&&c.front().x()<90&&c.front().y()>-280&&c.front().y()<280)candidates.push_back(lane);}
 nav_msgs::Odometry ego;const auto start=shared.map->laneletLayer.get(96938).centerline3d().front();ego.pose.pose.position.x=start.x();ego.pose.pose.position.y=start.y();ego.pose.pose.position.z=start.z();ego.pose.pose.orientation.z=-std::sqrt(.5);ego.pose.pose.orientation.w=std::sqrt(.5);
 interfaces::CompetitionVehicleStatus status;status.velocity_x_mps=10;interfaces::Objects objects;std::vector<lanelet::Id> visited;
 for(unsigned tick=0;tick<160;++tick){ego.header.stamp.fromSec(1+.2*tick);objects.header.stamp=ego.header.stamp;double best=1e9;lanelet::ConstLanelet nearest=shared.map->laneletLayer.get(96938);
  for(const auto& lane:candidates){const auto line=lane.centerline3d().basicLineString();if(line.back().y()>line.front().y())continue;
   for(std::size_t i=1;i<line.size();++i){const auto delta=(line[i]-line[i-1]).head<2>().eval();const lanelet::BasicPoint2d p(ego.pose.pose.position.x,ego.pose.pose.position.y);double t=std::max(0.0,std::min(1.0,(p-line[i-1].head<2>()).dot(delta)/delta.squaredNorm()));double d=(p-line[i-1].head<2>()-t*delta).squaredNorm();if(d<best){best=d;nearest=lane;}}
  }
  if(visited.empty()||visited.back()!=nearest.id())visited.push_back(nearest.id());
  pp::Route route=lanelet::routing::LaneletPath({nearest});const auto path=core.process(ego,status,objects,route);ASSERT_GT(path.points.size(),2u);
  double remaining=tick<3?0:2;std::size_t index=1;
  for(;index+1<path.points.size();++index){const auto&a=path.points[index-1].pose.pose.position;const auto&b=path.points[index].pose.pose.position;double distance=std::hypot(b.x-a.x,b.y-a.y);if(remaining<=distance)break;remaining-=distance;}
  const auto&a=path.points[index-1].pose.pose.position;const auto&b=path.points[index].pose.pose.position;double distance=std::hypot(b.x-a.x,b.y-a.y);double t=std::min(1.0,remaining/distance);ego.pose.pose.position.x=a.x+t*(b.x-a.x);ego.pose.pose.position.y=a.y+t*(b.y-a.y);const double yaw=std::atan2(b.y-a.y,b.x-a.x);ego.pose.pose.orientation.z=std::sin(yaw/2);ego.pose.pose.orientation.w=std::cos(yaw/2);
  if(ego.pose.pose.position.y< -80)break;
 }
 EXPECT_NE(std::find(visited.begin(),visited.end(),96937),visited.end());EXPECT_TRUE(std::any_of(visited.begin(),visited.end(),[&](lanelet::Id id){return shared.map->laneletLayer.get(id).attributeOr("mgeo:link_id",std::string())==shared.map->laneletLayer.get(96941).attributeOr("mgeo:link_id",std::string());}));
 auto rules=lanelet::traffic_rules::TrafficRulesFactory::create(lanelet::Locations::Germany,lanelet::Participants::Vehicle);auto graph=lanelet::routing::RoutingGraph::build(*shared.map,*rules);
 lanelet::ConstLanelet inner=shared.map->laneletLayer.get(96940);double inner_distance=1e9;
 for(unsigned k=0;k<10;++k){const auto line=inner.centerline3d().basicLineString();const lanelet::BasicPoint2d p(ego.pose.pose.position.x,ego.pose.pose.position.y);
  for(std::size_t i=1;i<line.size();++i){const auto d=(line[i]-line[i-1]).head<2>().eval();double t=std::max(0.0,std::min(1.0,(p-line[i-1].head<2>()).dot(d)/d.squaredNorm()));inner_distance=std::min(inner_distance,(p-line[i-1].head<2>()-t*d).norm());}
  const auto next=graph->following(inner,false);if(next.empty())break;inner=next.front();
 }
 EXPECT_LT(inner_distance,.35);
 EXPECT_GT(ego.pose.pose.position.x,71);EXPECT_LT(ego.pose.pose.position.y,150);
}
TEST(HighwaySuhyeon, MovingLeaderUsesAdaptiveCruiseInsteadOfDynamicStop){HighwayFixture f;f.params.mission_end_y_m=1;pp::HighwaySuhyeon c(f.params,f.shared);pp::Route route=lanelet::routing::LaneletPath({(*f.route)[0]});
 const auto p=c.process(f.ego(1),f.status(),f.objects(1,14,10,true,0),route);EXPECT_GT(p.points.front().velocity,0);EXPECT_LT(p.points.front().velocity,f.params.cruise_speed_mps);
}
TEST(HighwaySuhyeon, CruiseMatchesMovingLeaderAtDesiredHeadway){HighwayFixture f;f.params.mission_end_y_m=1;pp::HighwaySuhyeon c(f.params,f.shared);pp::Route route=lanelet::routing::LaneletPath({(*f.route)[0]});
 const double lead=10,gap=f.params.following_gap_m+lead*f.params.following_time_sec;
 const auto p=c.process(f.ego(1),f.status(),f.objects(1,gap+f.params.vehicle_front_m+2,lead,true,0),route);EXPECT_NEAR(p.points.front().velocity,lead,1e-6);
}
TEST(HighwaySuhyeon, StationaryCloseLeaderAllowsStop){HighwayFixture f;f.params.mission_end_y_m=1;pp::HighwaySuhyeon c(f.params,f.shared);pp::Route route=lanelet::routing::LaneletPath({(*f.route)[0]});
 EXPECT_EQ(c.process(f.ego(1),f.status(),f.objects(1,12,0,true,0),route).points.front().velocity,0);
}

TEST(HighwaySuhyeon, ActualMapAtSixtyKphChangesOneLaneAtATimeAfterEntry){const std::string root=NP_PACKAGE_DIR;
 auto params=pp::loadHighwaySuhyeonParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/highway_suhyeon.yaml",root));
 pp::SharedMap shared(pp::loadSharedMapParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/shared_map.yaml",root)));params.cruise_speed_mps=params.entry_speed_mps;params.gap_confirmation_sec=.3;pp::HighwaySuhyeon core(params,shared);
 lanelet::ConstLanelets candidates;
 for(const auto& lane:shared.map->laneletLayer){const auto c=lane.centerline3d().basicLineString();if(c.front().x()>50&&c.front().x()<90&&c.front().y()>-280&&c.front().y()<280)candidates.push_back(lane);}
 nav_msgs::Odometry ego;const auto start=shared.map->laneletLayer.get(96938).centerline3d().front();ego.pose.pose.position.x=start.x();ego.pose.pose.position.y=start.y();ego.pose.pose.position.z=start.z();ego.pose.pose.orientation.z=-std::sqrt(.5);ego.pose.pose.orientation.w=std::sqrt(.5);
 interfaces::CompetitionVehicleStatus status;status.velocity_x_mps=60.0/3.6;interfaces::Objects objects;std::vector<lanelet::Id> visited;
 for(unsigned tick=0;tick<160;++tick){ego.header.stamp.fromSec(1+.2*tick);objects.header.stamp=ego.header.stamp;double best=1e9;lanelet::ConstLanelet nearest=shared.map->laneletLayer.get(96938);
  for(const auto& lane:candidates){const auto line=lane.centerline3d().basicLineString();if(line.back().y()>line.front().y())continue;
   for(std::size_t i=1;i<line.size();++i){const auto delta=(line[i]-line[i-1]).head<2>().eval();const lanelet::BasicPoint2d p(ego.pose.pose.position.x,ego.pose.pose.position.y);double t=std::max(0.0,std::min(1.0,(p-line[i-1].head<2>()).dot(delta)/delta.squaredNorm()));double d=(p-line[i-1].head<2>()-t*delta).squaredNorm();if(d<best){best=d;nearest=lane;}}
  }
  if(visited.empty()||visited.back()!=nearest.id())visited.push_back(nearest.id());
  pp::Route route=lanelet::routing::LaneletPath({nearest});const auto path=core.process(ego,status,objects,route);ASSERT_GT(path.points.size(),2u);
  double remaining=tick<3?0:status.velocity_x_mps*.2;std::size_t index=1;
  for(;index+1<path.points.size();++index){const auto&a=path.points[index-1].pose.pose.position;const auto&b=path.points[index].pose.pose.position;double distance=std::hypot(b.x-a.x,b.y-a.y);if(remaining<=distance)break;remaining-=distance;}
  const auto&a=path.points[index-1].pose.pose.position;const auto&b=path.points[index].pose.pose.position;double distance=std::hypot(b.x-a.x,b.y-a.y);double t=std::min(1.0,remaining/distance);ego.pose.pose.position.x=a.x+t*(b.x-a.x);ego.pose.pose.position.y=a.y+t*(b.y-a.y);const double yaw=std::atan2(b.y-a.y,b.x-a.x);ego.pose.pose.orientation.z=std::sin(yaw/2);ego.pose.pose.orientation.w=std::cos(yaw/2);
  if(ego.pose.pose.position.y< -80)break;
 }
 EXPECT_NE(std::find(visited.begin(),visited.end(),96937),visited.end());EXPECT_TRUE(std::any_of(visited.begin(),visited.end(),[&](lanelet::Id id){return shared.map->laneletLayer.get(id).attributeOr("mgeo:link_id",std::string())==shared.map->laneletLayer.get(96941).attributeOr("mgeo:link_id",std::string());}));
 auto rules=lanelet::traffic_rules::TrafficRulesFactory::create(lanelet::Locations::Germany,lanelet::Participants::Vehicle);auto graph=lanelet::routing::RoutingGraph::build(*shared.map,*rules);
 lanelet::ConstLanelet inner=shared.map->laneletLayer.get(96940);double inner_distance=1e9;
 for(unsigned k=0;k<10;++k){const auto line=inner.centerline3d().basicLineString();const lanelet::BasicPoint2d p(ego.pose.pose.position.x,ego.pose.pose.position.y);
  for(std::size_t i=1;i<line.size();++i){const auto d=(line[i]-line[i-1]).head<2>().eval();double t=std::max(0.0,std::min(1.0,(p-line[i-1].head<2>()).dot(d)/d.squaredNorm()));inner_distance=std::min(inner_distance,(p-line[i-1].head<2>()-t*d).norm());}
  const auto next=graph->following(inner,false);if(next.empty())break;inner=next.front();
 }
 EXPECT_LT(inner_distance,.35);
 EXPECT_GT(ego.pose.pose.position.x,71);EXPECT_LT(ego.pose.pose.position.y,150);
}
TEST(HighwaySuhyeon, EndsAtTerminalLaneWithoutDegenerateGeometry){HighwayFixture f;f.params.mission_end_y_m=1;pp::HighwaySuhyeon c(f.params,f.shared);pp::Route route=lanelet::routing::LaneletPath({(*f.route)[0]});
 const auto path=c.process(f.ego(1,600),f.status(),f.objects(1),route);ASSERT_EQ(path.points.size(),2u);EXPECT_EQ(path.points.front().velocity,0);EXPECT_TRUE(std::isfinite(path.points.back().pose.pose.position.x));
}
TEST(HighwaySuhyeon, UnlocksHundredOnlyAfterEntryAndDuringNextTwoChanges){HighwayFixture f;auto target=(*f.route)[1];auto edge3=f.edge(8.75);lanelet::Lanelet third(f.id++,edge3,f.shared.map->laneletLayer.get(target.id()).leftBound()),fourth(f.id++,f.edge(12.25),edge3);
 for(auto lane:{third,fourth}){lane.attributes()["subtype"]="road";lane.attributes()["location"]="urban";lane.attributes()["one_way"]="yes";f.shared.map->add(lane);}
 pp::HighwaySuhyeon c(f.params,f.shared);
 const auto wait=c.process(f.ego(1),f.status(),f.objects(1),f.route);EXPECT_LE(wait.points.front().velocity,60.0/3.6);
 const auto entry=c.process(f.ego(1.5),f.status(),f.objects(1.5),f.route);EXPECT_LE(entry.points.front().velocity,60.0/3.6);
 auto fast=f.status();fast.velocity_x_mps=20;
 const auto after=c.process(f.ego(2,80,3.5),fast,f.objects(2),f.route);EXPECT_GT(after.points.front().velocity,60.0/3.6);EXPECT_LE(after.points.front().velocity,100.0/3.6);
 const auto second=c.process(f.ego(2.5,80,3.5),fast,f.objects(2.5),f.route);EXPECT_GT(second.points.front().velocity,60.0/3.6);EXPECT_LE(second.points.front().velocity,100.0/3.6);
 EXPECT_GT(maximumY(second),6.5);
 pp::Route last=lanelet::routing::LaneletPath({third,fourth});c.process(f.ego(3,240,7),fast,f.objects(3),last);
 const auto third_change=c.process(f.ego(3.5,240,7),fast,f.objects(3.5),last);
 EXPECT_GT(maximumY(third_change),10);EXPECT_GT(third_change.points.front().velocity,60.0/3.6);EXPECT_LE(third_change.points.front().velocity,100.0/3.6);
}
TEST(HighwaySuhyeon, RejectsRearCarThatWouldBeTooCloseAfterChange){HighwayFixture f;pp::HighwaySuhyeon c(f.params,f.shared);
 c.process(f.ego(1),f.status(),f.objects(1,-95,20),f.route);
 EXPECT_NEAR(maximumY(c.process(f.ego(1.5),f.status(),f.objects(1.5,-95,20),f.route)),0,1e-6);
}
TEST(HighwaySuhyeon, UnlockDoesNotPersistBeyondHighwayExit){HighwayFixture f;f.params.highway_end_y_m=4;pp::HighwaySuhyeon c(f.params,f.shared);
 c.process(f.ego(1),f.status(),f.objects(1),f.route);c.process(f.ego(1.5),f.status(),f.objects(1.5),f.route);
 const auto exited=c.process(f.ego(2,80,3.5),f.status(),f.objects(2),f.route);EXPECT_LE(exited.points.front().velocity,60.0/3.6);
}

TEST(HighwaySuhyeon, ActualMapUnlocksHundredDuringRemainingChanges){const std::string root=NP_PACKAGE_DIR;
 auto params=pp::loadHighwaySuhyeonParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/highway_suhyeon.yaml",root));
 pp::SharedMap shared(pp::loadSharedMapParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/shared_map.yaml",root)));params.gap_confirmation_sec=.3;pp::HighwaySuhyeon core(params,shared);
 lanelet::ConstLanelets candidates;
 for(const auto& lane:shared.map->laneletLayer){const auto c=lane.centerline3d().basicLineString();if(c.front().x()>50&&c.front().x()<90&&c.front().y()>-280&&c.front().y()<280)candidates.push_back(lane);}
 nav_msgs::Odometry ego;const auto start=shared.map->laneletLayer.get(96938).centerline3d().front();ego.pose.pose.position.x=start.x();ego.pose.pose.position.y=start.y();ego.pose.pose.position.z=start.z();ego.pose.pose.orientation.z=-std::sqrt(.5);ego.pose.pose.orientation.w=std::sqrt(.5);
 interfaces::CompetitionVehicleStatus status;status.velocity_x_mps=60.0/3.6;interfaces::Objects objects;std::vector<lanelet::Id> visited;bool unlocked=false;
 for(unsigned tick=0;tick<160;++tick){ego.header.stamp.fromSec(1+.2*tick);objects.header.stamp=ego.header.stamp;double best=1e9;lanelet::ConstLanelet nearest=shared.map->laneletLayer.get(96938);
  for(const auto& lane:candidates){const auto line=lane.centerline3d().basicLineString();if(line.back().y()>line.front().y())continue;
   for(std::size_t i=1;i<line.size();++i){const auto delta=(line[i]-line[i-1]).head<2>().eval();const lanelet::BasicPoint2d p(ego.pose.pose.position.x,ego.pose.pose.position.y);double t=std::max(0.0,std::min(1.0,(p-line[i-1].head<2>()).dot(delta)/delta.squaredNorm()));double d=(p-line[i-1].head<2>()-t*delta).squaredNorm();if(d<best){best=d;nearest=lane;}}
  }
  if(visited.empty()||visited.back()!=nearest.id())visited.push_back(nearest.id());
  pp::Route route=lanelet::routing::LaneletPath({nearest});const auto path=core.process(ego,status,objects,route);ASSERT_GT(path.points.size(),2u);
  if(path.points.front().velocity>60.0/3.6+1e-6){unlocked=true;EXPECT_GT(ego.pose.pose.position.x,65);}
  status.velocity_x_mps+=std::max(-.6,std::min(.42,path.points.front().velocity-status.velocity_x_mps));
  double remaining=tick<3?0:status.velocity_x_mps*.2;std::size_t index=1;
  for(;index+1<path.points.size();++index){const auto&a=path.points[index-1].pose.pose.position;const auto&b=path.points[index].pose.pose.position;double distance=std::hypot(b.x-a.x,b.y-a.y);if(remaining<=distance)break;remaining-=distance;}
  const auto&a=path.points[index-1].pose.pose.position;const auto&b=path.points[index].pose.pose.position;double distance=std::hypot(b.x-a.x,b.y-a.y);double t=std::min(1.0,remaining/distance);ego.pose.pose.position.x=a.x+t*(b.x-a.x);ego.pose.pose.position.y=a.y+t*(b.y-a.y);const double yaw=std::atan2(b.y-a.y,b.x-a.x);ego.pose.pose.orientation.z=std::sin(yaw/2);ego.pose.pose.orientation.w=std::cos(yaw/2);
  if(ego.pose.pose.position.y< -80)break;
 }
 EXPECT_NE(std::find(visited.begin(),visited.end(),96937),visited.end());EXPECT_TRUE(std::any_of(visited.begin(),visited.end(),[&](lanelet::Id id){return shared.map->laneletLayer.get(id).attributeOr("mgeo:link_id",std::string())==shared.map->laneletLayer.get(96941).attributeOr("mgeo:link_id",std::string());}));
 auto rules=lanelet::traffic_rules::TrafficRulesFactory::create(lanelet::Locations::Germany,lanelet::Participants::Vehicle);auto graph=lanelet::routing::RoutingGraph::build(*shared.map,*rules);
 lanelet::ConstLanelet inner=shared.map->laneletLayer.get(96940);double inner_distance=1e9;
 for(unsigned k=0;k<10;++k){const auto line=inner.centerline3d().basicLineString();const lanelet::BasicPoint2d p(ego.pose.pose.position.x,ego.pose.pose.position.y);
  for(std::size_t i=1;i<line.size();++i){const auto d=(line[i]-line[i-1]).head<2>().eval();double t=std::max(0.0,std::min(1.0,(p-line[i-1].head<2>()).dot(d)/d.squaredNorm()));inner_distance=std::min(inner_distance,(p-line[i-1].head<2>()-t*d).norm());}
  const auto next=graph->following(inner,false);if(next.empty())break;inner=next.front();
 }
 EXPECT_LT(inner_distance,.35);
 EXPECT_TRUE(unlocked);EXPECT_GT(ego.pose.pose.position.x,71);EXPECT_LT(ego.pose.pose.position.y,150);
}
TEST(HighwaySuhyeon, DistantMovingLeaderDoesNotCauseAbruptTargetDrop){HighwayFixture f;f.params.entry_speed_mps=f.params.cruise_speed_mps;f.params.mission_end_y_m=1;pp::HighwaySuhyeon c(f.params,f.shared);pp::Route route=lanelet::routing::LaneletPath({(*f.route)[0]});auto status=f.status();status.velocity_x_mps=100.0/3.6;
 const auto before=c.process(f.ego(1),status,f.objects(1),route);const double gap=40;
 const auto after=c.process(f.ego(1.1),status,f.objects(1.1,gap+f.params.vehicle_front_m+2,18,true,0),route);
 EXPECT_GE(after.points.front().velocity,before.points.front().velocity-.151);EXPECT_LT(after.points.front().velocity,before.points.front().velocity);
}
TEST(HighwaySuhyeon, LaneChangeHasLowerLateralDemandAtDesignSpeed){HighwayFixture f;pp::HighwaySuhyeon c(f.params,f.shared);c.process(f.ego(1),f.status(),f.objects(1),f.route);const auto path=c.process(f.ego(1.5),f.status(),f.objects(1.5),f.route);
 double largest=0;
 for(std::size_t i=1;i+1<path.points.size();++i){const auto&a=path.points[i-1].pose.pose.position;const auto&b=path.points[i].pose.pose.position;const auto&d=path.points[i+1].pose.pose.position;double ux=b.x-a.x,uy=b.y-a.y,vx=d.x-b.x,vy=d.y-b.y;double denominator=std::hypot(ux,uy)*std::hypot(vx,vy)*std::hypot(d.x-a.x,d.y-a.y);if(denominator>1e-9)largest=std::max(largest,2*std::abs(ux*vy-uy*vx)/denominator*f.params.entry_speed_mps*f.params.entry_speed_mps);}
 EXPECT_GT(maximumY(path),3);EXPECT_LE(largest,f.params.maximum_lateral_acceleration_mps2*1.05);
}

TEST(HighwaySuhyeon, UnavailableChangeKeepsCurrentLaneAndCanRetry){
 HighwayFixture f;pp::HighwaySuhyeon core(f.params,f.shared);
 auto blocked=core.process(f.ego(1,540),f.status(),f.objects(1,550,10,false),f.route);
 ASSERT_GT(blocked.points.size(),1u);EXPECT_GT(blocked.points.front().velocity,0);
 EXPECT_NEAR(maximumY(blocked),0,1e-6);EXPECT_GT(blocked.points.back().pose.pose.position.x,590);
 // A new feasible position is evaluated normally; no terminal state was latched.
 core.process(f.ego(2),f.status(),f.objects(2),f.route);
 EXPECT_GT(maximumY(core.process(f.ego(2.5),f.status(),f.objects(2.5),f.route)),3);
}
TEST(HighwaySuhyeon, RecordedEntryStopPositionRetainsForwardPath){
 const std::string root=NP_PACKAGE_DIR;
 auto params=pp::loadHighwaySuhyeonParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/highway_suhyeon.yaml",root));
 pp::SharedMap shared(pp::loadSharedMapParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/shared_map.yaml",root)));
 pp::HighwaySuhyeon core(params,shared);nav_msgs::Odometry ego;ego.header.stamp.fromSec(1);
 ego.pose.pose.position.x=62.55;ego.pose.pose.position.y=216.26;
 ego.pose.pose.orientation.z=-std::sqrt(.5);ego.pose.pose.orientation.w=std::sqrt(.5);
 interfaces::CompetitionVehicleStatus status;interfaces::Objects objects;
 pp::Route route=lanelet::routing::LaneletPath({shared.map->laneletLayer.get(96938)});
 auto path=core.process(ego,status,objects,route);
 ASSERT_GT(path.points.size(),20u);
 ego.header.stamp.fromSec(2);path=core.process(ego,status,objects,route);
 ASSERT_GT(path.points.size(),20u);EXPECT_GT(path.points.front().velocity,0);EXPECT_LT(path.points.back().pose.pose.position.y,ego.pose.pose.position.y-30);
}

TEST(HighwaySuhyeon, ActualReturnLaneStillFitsAfterGapConfirmationAtSixtyKph) {
 const std::string root=NP_PACKAGE_DIR;
 auto params=pp::loadHighwaySuhyeonParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/highway_suhyeon.yaml",root));
 pp::SharedMap shared(pp::loadSharedMapParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/shared_map.yaml",root)));
 pp::HighwaySuhyeon core(params,shared);
 const auto source=shared.map->laneletLayer.get(97876),target=shared.map->laneletLayer.get(97877);
 const pp::Route route=lanelet::routing::LaneletPath({source,target});
 nav_msgs::Odometry ego;ego.header.stamp.fromSec(1);
 const auto start=source.centerline3d().front();ego.pose.pose.position.x=start.x();ego.pose.pose.position.y=start.y();
 ego.pose.pose.orientation.z=-std::sqrt(.5);ego.pose.pose.orientation.w=std::sqrt(.5);
 interfaces::CompetitionVehicleStatus status;status.velocity_x_mps=60.0/3.6;interfaces::Objects objects;
 core.process(ego,status,objects,route);
 ego.header.stamp.fromSec(1.6);ego.pose.pose.position.y-=status.velocity_x_mps*.6;
 const auto result=core.process(ego,status,objects,route);
 ASSERT_GT(result.points.size(),30u);
 EXPECT_LT(result.points.back().pose.pose.position.x,72);
 bool reached=false;const auto line=target.centerline3d().basicLineString();
 for(const auto& point:result.points) {
  const auto& p=point.pose.pose.position;
  if(p.y < -320)continue;
  for(std::size_t i=1;i<line.size();++i) {
   const double dx=line[i].x()-line[i-1].x(),dy=line[i].y()-line[i-1].y();
   const double t=std::max(0.,std::min(1.,((p.x-line[i-1].x())*dx+(p.y-line[i-1].y())*dy)/(dx*dx+dy*dy)));
   if(std::hypot(p.x-line[i-1].x()-t*dx,p.y-line[i-1].y()-t*dy)<.05)reached=true;
  }
 }
 EXPECT_TRUE(reached);
}

TEST(HighwaySuhyeon, ActualEntrySlowsWhileBlockedAndMergesAfterTrafficClears) {
 const std::string root=NP_PACKAGE_DIR;
 auto p=pp::loadHighwaySuhyeonParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/highway_suhyeon.yaml",root));
 pp::SharedMap shared(pp::loadSharedMapParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/shared_map.yaml",root)));
 pp::HighwaySuhyeon core(p,shared);
 auto source=shared.map->laneletLayer.get(96938),target=shared.map->laneletLayer.get(96937);
 auto rules=lanelet::traffic_rules::TrafficRulesFactory::create(lanelet::Locations::Germany,lanelet::Participants::Vehicle);
 auto graph=lanelet::routing::RoutingGraph::build(*shared.map,*rules);
 lanelet::ConstLanelets lanes{source,target};lanelet::ConstLanelet lane=target;
 for(unsigned i=0;i<10;++i){const auto next=graph->following(lane,false);if(next.empty())break;lane=next.front();lanes.push_back(lane);}
 pp::Route route=lanelet::routing::LaneletPath(lanes);
 nav_msgs::Odometry ego;auto start=source.centerline3d().front();ego.pose.pose.position.x=start.x();ego.pose.pose.position.y=start.y();
 ego.pose.pose.orientation.z=-std::sqrt(.5);ego.pose.pose.orientation.w=std::sqrt(.5);
 interfaces::CompetitionVehicleStatus status;status.velocity_x_mps=60.0/3.6;
 bool slowed=false,entered=false;
 for(unsigned tick=0;tick<260;++tick) {
  const double time=tick*.1;ego.header.stamp.fromSec(1+time);
  interfaces::Objects objects;objects.header.stamp=ego.header.stamp;
  if(time<12) {
   interfaces::Object car;car.id=68;car.bbox_pose.position.x=ego.pose.pose.position.x+3.7;
   car.bbox_pose.position.y=ego.pose.pose.position.y-15;car.bbox_pose.orientation=ego.pose.pose.orientation;
   car.bbox_size.x=4;car.bbox_size.y=1.8;car.bbox_size.z=1.5;car.velocity_available=false;objects.objects.push_back(car);
  }
  const auto path=core.process(ego,status,objects,route);ASSERT_GT(path.points.size(),1u);
  if(time<12) {
   EXPECT_GE(ego.pose.pose.position.y,source.centerline3d().back().y()+10) << time;
   if(path.points.front().velocity<30.0/3.6)slowed=true;
  }
  status.velocity_x_mps=std::max(0.0,status.velocity_x_mps+std::max(-.3,std::min(.15,path.points.front().velocity-status.velocity_x_mps)));
  double remaining=status.velocity_x_mps*.1;
  for(std::size_t i=1;i<path.points.size();++i) {
   const auto&a=path.points[i-1].pose.pose.position;const auto&b=path.points[i].pose.pose.position;
   const double length=std::hypot(b.x-a.x,b.y-a.y);if(length==0)continue;
   if(remaining<=length||i+1==path.points.size()) {
    const double t=std::min(1.0,remaining/length);ego.pose.pose.position.x=a.x+t*(b.x-a.x);ego.pose.pose.position.y=a.y+t*(b.y-a.y);
    const double yaw=std::atan2(b.y-a.y,b.x-a.x);ego.pose.pose.orientation.z=std::sin(yaw/2);ego.pose.pose.orientation.w=std::cos(yaw/2);break;
   }
   remaining-=length;
  }
  if(time>=12 && ego.pose.pose.position.x>65.8 && ego.pose.pose.position.y>source.centerline3d().back().y()) {entered=true;break;}
 }
 EXPECT_TRUE(slowed);EXPECT_TRUE(entered);
}

TEST(HighwaySuhyeon, ShortEntryWindowCommandsLowerSpeedAndStillOffersTheEntryChange) {
 const std::string root=NP_PACKAGE_DIR;
 auto p=pp::loadHighwaySuhyeonParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/highway_suhyeon.yaml",root));
 pp::SharedMap shared(pp::loadSharedMapParameters(node_pipeline::ParamReader::fromFile(root+"/config/path_planner/parameters/shared_map.yaml",root)));
 pp::HighwaySuhyeon core(p,shared);
 auto source=shared.map->laneletLayer.get(96938),target=shared.map->laneletLayer.get(96937);
 pp::Route route=lanelet::routing::LaneletPath({source,target,shared.map->laneletLayer.get(96952)});
 nav_msgs::Odometry ego;ego.pose.pose.position.x=62.9;ego.pose.pose.position.y=190;
 ego.pose.pose.orientation.z=-std::sqrt(.5);ego.pose.pose.orientation.w=std::sqrt(.5);ego.header.stamp.fromSec(1);
 interfaces::CompetitionVehicleStatus status;status.velocity_x_mps=60.0/3.6;
 const auto slowing=core.process(ego,status,{},route);
 ASSERT_GT(slowing.points.size(),1u);
 EXPECT_GT(slowing.points.front().velocity,0);EXPECT_LT(slowing.points.front().velocity,40.0/3.6);
 status.velocity_x_mps=5;ego.header.stamp.fromSec(2);core.process(ego,status,{},route);
 ego.header.stamp.fromSec(2.6);const auto entry=core.process(ego,status,{},route);
 EXPECT_GT(entry.points.front().velocity,0);EXPECT_LT(entry.points.front().velocity,40.0/3.6);
 EXPECT_TRUE(std::any_of(entry.points.begin(),entry.points.end(),[&](const interfaces::PathPoint& point){
   return point.pose.pose.position.x>65.5 && point.pose.pose.position.y>source.centerline3d().back().y();
 }));
}

TEST(HighwaySuhyeon, MatchingSpeedTargetRearCarCreatesASlowerMergeSlot) {
 HighwayFixture f;pp::HighwaySuhyeon core(f.params,f.shared);
 auto ego=f.ego(1);auto status=f.status();
 const auto first=core.process(ego,status,f.objects(1,-20,10),f.route);
 ego.header.stamp.fromSec(1.2);
 const auto aligning=core.process(ego,status,f.objects(1.2,-20,10),f.route);
 EXPECT_LT(aligning.points.front().velocity,first.points.front().velocity);
 EXPECT_GT(aligning.points.front().velocity,0);
 EXPECT_NEAR(maximumY(aligning),0,1e-6);
 bool entered=false;double x=0,speed=10;
 for(unsigned tick=1;tick<180;++tick) {
  const double t=tick*.1;ego=f.ego(2+t,x);status.velocity_x_mps=speed;
  const auto path=core.process(ego,status,f.objects(2+t,-20+10*t,10),f.route);
  if(maximumY(path)>3){entered=true;break;}
  const double next=std::max(0.,speed+.1*std::max(-3.,std::min(2.,(path.points.front().velocity-speed)/.4)));
  x+=(speed+next)*.05;speed=next;
 }
 EXPECT_TRUE(entered);
}

TEST(HighwaySuhyeon, SmallInLaneTrackingOffsetDoesNotBlockTheNextRequiredChange) {
 HighwayFixture f;auto target=(*f.route)[1];
 lanelet::Lanelet third(f.id++,f.edge(8.75),f.shared.map->laneletLayer.get(target.id()).leftBound());
 third.attributes()["subtype"]="road";third.attributes()["location"]="urban";third.attributes()["one_way"]="yes";f.shared.map->add(third);
 pp::HighwaySuhyeon core(f.params,f.shared);
 core.process(f.ego(1),f.status(),f.objects(1),f.route);
 core.process(f.ego(1.5),f.status(),f.objects(1.5),f.route);
 core.process(f.ego(2,80,3.8),f.status(),f.objects(2),f.route);
 const auto next=core.process(f.ego(2.5,80,3.8),f.status(),f.objects(2.5),f.route);
 EXPECT_GT(maximumY(next),6.5);
}

TEST(HighwaySuhyeon, IncompleteManeuverAtItsPathEndDoesNotCommandContinuedStraightDriving) {
 HighwayFixture f;pp::HighwaySuhyeon core(f.params,f.shared);
 core.process(f.ego(1),f.status(),f.objects(1),f.route);
 const auto maneuver=core.process(f.ego(1.5),f.status(),f.objects(1.5),f.route);
 ASSERT_GT(maximumY(maneuver),3);
 const auto end=maneuver.points.back().pose.pose.position;
 const auto result=core.process(f.ego(2,end.x+1,4.3),f.status(),f.objects(2),f.route);
 ASSERT_GT(result.points.size(),1u);
 for(const auto& point:result.points)EXPECT_DOUBLE_EQ(point.velocity,0);
}
