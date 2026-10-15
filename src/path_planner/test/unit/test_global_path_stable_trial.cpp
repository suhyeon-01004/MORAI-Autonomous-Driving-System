#include <path_planner/cores/global_path_stable_trial.hpp>
#include <gtest/gtest.h>

namespace pp = path_planner;
namespace {
pp::SharedMap connectedMap() {
  std::vector<lanelet::Point3d> left, right;
  for (int i = 0; i <= 3; ++i) {
    left.emplace_back(100 + 2*i, 5.0*i, 1, 0);
    right.emplace_back(101 + 2*i, 5.0*i, -1, 0);
  }
  lanelet::Lanelets lanes;
  for (int i = 0; i < 3; ++i) {
    lanelet::Lanelet lane(300 + i,
        lanelet::LineString3d(200 + 2*i, {left[i], left[i + 1]}),
        lanelet::LineString3d(201 + 2*i, {right[i], right[i + 1]}));
    lane.attributes()["subtype"] = "road";
    lane.attributes()["location"] = "urban";
    lane.attributes()["one_way"] = "yes";
    lanes.push_back(lane);
  }
  return pp::SharedMap({lanelet::utils::createMap(lanes)});
}
}

TEST(GlobalPathStableTrial, PrependsPredecessorAndKeepsCurrentLaneWhenEgoAdvances) {
  auto shared = connectedMap();
  pp::GlobalPathStableTrial core(shared);
  nav_msgs::Odometry ego;
  ego.pose.pose.position.x = 5.1;
  ego.pose.pose.orientation.w = 1;
  pp::Checkpoints checkpoints(1);
  checkpoints.front().lanelet_id = 302;
  for (int repeat = 0; repeat < 2; ++repeat) {
    const auto route = std::get<5>(core.process(ego, interfaces::CompetitionVehicleStatus{},
        interfaces::Objects{}, tf2_msgs::TFMessage{}, sensor_msgs::Imu{}, checkpoints));
    ASSERT_TRUE(static_cast<bool>(route));
    ASSERT_EQ(route->size(), 3u);
    EXPECT_EQ((*route)[0].id(), 300);
    EXPECT_EQ((*route)[1].id(), 301);
    EXPECT_EQ((*route)[2].id(), 302);
  }
  ego.pose.pose.position.x = 10.1;
  const auto route = std::get<5>(core.process(ego, interfaces::CompetitionVehicleStatus{},
      interfaces::Objects{}, tf2_msgs::TFMessage{}, sensor_msgs::Imu{}, checkpoints));
  ASSERT_TRUE(static_cast<bool>(route));
  ASSERT_EQ(route->size(), 2u);
  EXPECT_EQ(route->front().id(), 301);
  EXPECT_EQ(route->back().id(), 302);
}

TEST(GlobalPathStableTrial, PrependsPredecessorWithoutRemainingCheckpoints) {
  auto shared = connectedMap();
  pp::GlobalPathStableTrial core(shared);
  nav_msgs::Odometry ego;
  ego.pose.pose.position.x = 5.1;
  ego.pose.pose.orientation.w = 1;
  const auto route = std::get<5>(core.process(ego, interfaces::CompetitionVehicleStatus{},
      interfaces::Objects{}, tf2_msgs::TFMessage{}, sensor_msgs::Imu{}, pp::Checkpoints{}));
  ASSERT_TRUE(static_cast<bool>(route));
  ASSERT_EQ(route->size(), 2u);
  EXPECT_EQ(route->front().id(), 300);
  EXPECT_EQ(route->back().id(), 301);
}

TEST(GlobalPathStableTrial, KeepsCurrentLaneWhenItHasNoPredecessor) {
  auto shared = connectedMap();
  pp::GlobalPathStableTrial core(shared);
  nav_msgs::Odometry ego;
  ego.pose.pose.position.x = 0.1;
  ego.pose.pose.orientation.w = 1;
  const auto route = std::get<5>(core.process(ego, interfaces::CompetitionVehicleStatus{},
      interfaces::Objects{}, tf2_msgs::TFMessage{}, sensor_msgs::Imu{}, pp::Checkpoints{}));
  ASSERT_TRUE(static_cast<bool>(route));
  ASSERT_EQ(route->size(), 1u);
  EXPECT_EQ(route->front().id(), 300);
}

TEST(GlobalPathStableTrial, KeepsCommittedRouteAcrossOverlappingIntersection) {
  auto shared = connectedMap();
  lanelet::Lanelet crossing(800,
      lanelet::LineString3d(801, {lanelet::Point3d(803, 5, -2, 0), lanelet::Point3d(804, 15, 0, 0)}),
      lanelet::LineString3d(802, {lanelet::Point3d(805, 5, -4, 0), lanelet::Point3d(806, 15, -2, 0)}));
  crossing.attributes()["subtype"] = "road";
  crossing.attributes()["location"] = "urban";
  crossing.attributes()["one_way"] = "yes";
  shared.map->add(crossing);
  pp::GlobalPathStableTrial core(shared);
  nav_msgs::Odometry ego;
  ego.pose.pose.orientation.w = 1;
  ego.pose.pose.position.x = 5.1;
  pp::Checkpoints checkpoints(1);
  checkpoints.front().lanelet_id = 302;
  auto call = [&]() { return std::get<5>(core.process(ego, interfaces::CompetitionVehicleStatus{},
      interfaces::Objects{}, tf2_msgs::TFMessage{}, sensor_msgs::Imu{}, checkpoints)); };
  ASSERT_TRUE(static_cast<bool>(call()));
  for (double y : {-1.0, -0.85, -1.15, 0.15}) {
    ego.pose.pose.position.x = 9;
    ego.pose.pose.position.y = y;
    const auto route = call();
    ASSERT_TRUE(static_cast<bool>(route));
    EXPECT_EQ(route->back().id(), 302);
    for (const auto& lane : *route) EXPECT_NE(lane.id(), 800);
  }
}
