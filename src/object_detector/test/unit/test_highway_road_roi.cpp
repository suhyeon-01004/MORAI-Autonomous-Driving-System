#include <object_detector/cores/highway_road_roi.hpp>
#include <lanelet2_core/LaneletMap.h>
#include <gtest/gtest.h>
#include <array>
#include <cmath>
#include <cstring>
#include <initializer_list>
#include <map>
#include <utility>
#include <vector>

namespace pkg = object_detector;
namespace {
using XY = std::pair<double, double>;

struct RoadMap {
  lanelet::LaneletMapPtr map = std::make_shared<lanelet::LaneletMap>();
  lanelet::Id next_id = 1;
  std::map<XY, lanelet::Point3d> points;
  std::map<std::vector<XY>, lanelet::LineString3d> lines;

  lanelet::LineString3d line(std::initializer_list<XY> coordinates, bool permitted = true) {
    const std::vector<XY> key(coordinates);
    const auto existing = lines.find(key);
    if (existing != lines.end()) return existing->second;
    lanelet::Points3d vertices;
    for (const auto& xy : coordinates) {
      auto found = points.find(xy);
      if (found == points.end())
        found = points.emplace(xy, lanelet::Point3d(next_id++, xy.first, xy.second, 0)).first;
      vertices.push_back(found->second);
    }
    lanelet::LineString3d boundary(next_id++, vertices);
    boundary.attributes()["type"] = "line_thin";
    boundary.attributes()["subtype"] = permitted ? "dashed" : "solid";
    boundary.attributes()["lane_change"] = permitted ? "yes" : "no";
    lines.emplace(key, boundary);
    return boundary;
  }

  lanelet::Lanelet lane(lanelet::LineString3d left, lanelet::LineString3d right) {
    lanelet::Lanelet result(next_id++, left, right);
    result.attributes()["subtype"] = "road";
    result.attributes()["location"] = "urban";
    result.attributes()["participant:vehicle"] = "yes";
    result.attributes()["one_way"] = "yes";
    map->add(result);
    return result;
  }

  void straight(double start, double end, double left, double right,
                bool allow_left = true, bool allow_right = true) {
    lane(line({{start, left}, {end, left}}, allow_left),
         line({{start, right}, {end, right}}, allow_right));
  }
};

tf2_msgs::TFMessage pose(double x = 0, double y = 0, double yaw = 0) {
  tf2_msgs::TFMessage result;
  geometry_msgs::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.header.stamp = ros::Time(10);
  transform.child_frame_id = "base_link_level";
  transform.transform.translation.x = x;
  transform.transform.translation.y = y;
  transform.transform.rotation.z = std::sin(yaw / 2);
  transform.transform.rotation.w = std::cos(yaw / 2);
  result.transforms.push_back(transform);
  return result;
}

sensor_msgs::PointCloud2 cloud(std::initializer_list<std::array<float, 3>> points) {
  sensor_msgs::PointCloud2 result;
  result.header.frame_id = "base_link_level";
  result.header.stamp = ros::Time(10);
  result.height = 1;
  result.width = points.size();
  result.point_step = 16;
  result.row_step = result.width * result.point_step;
  result.data.resize(result.row_step);
  result.fields.resize(4);
  const char* names[] = {"x", "y", "z", "intensity"};
  for (std::size_t i = 0; i < 4; ++i) {
    result.fields[i].name = names[i];
    result.fields[i].offset = 4 * i;
    result.fields[i].count = 1;
    result.fields[i].datatype = sensor_msgs::PointField::FLOAT32;
  }
  std::size_t i = 0;
  for (const auto& xyz : points) {
    auto* record = result.data.data() + i * result.point_step;
    std::memcpy(record, xyz.data(), 12);
    const float index = i++;
    std::memcpy(record + 12, &index, 4);
  }
  return result;
}

std::vector<float> indices(const sensor_msgs::PointCloud2& value) {
  std::vector<float> result;
  for (std::uint32_t i = 0; i < value.width; ++i) {
    float index;
    std::memcpy(&index, value.data.data() + i * value.point_step + 12, 4);
    result.push_back(index);
  }
  return result;
}

pkg::HighwayRoadRoiParameters parameters(const RoadMap& road, double distance = 50) {
  pkg::HighwayRoadRoiParameters result;
  result.map = road.map;
  result.forward_distance_m = distance;
  result.left_inflation_m = 0;
  result.right_inflation_m = 0;
  return result;
}
}  // namespace

TEST(HighwayRoadRoi, RetainsTargetLaneRearTrafficAndClipsReach) {
  RoadMap road;road.straight(-150,150,2,-2);road.straight(-150,150,6,2);road.straight(-150,150,10,6);
  auto params=parameters(road,100);params.backward_distance_m=60;pkg::HighwayRoadRoi core(params);
  const auto output=std::get<0>(core.process(cloud({{-50,4,1},{-61,4,1},{90,4,1},{101,4,1},{-30,8,1},{-20,20,1},{0,0,0}}),{},pose()));
  EXPECT_EQ((std::vector<float>{0,2,4}),indices(output));
}
TEST(HighwayRoadRoi, SeesRearAcrossLaneletSeam) {
  RoadMap road;road.straight(-100,0,2,-2);road.straight(0,100,2,-2);road.straight(-100,0,6,2);road.straight(0,100,6,2);
  auto params=parameters(road,100);params.backward_distance_m=60;pkg::HighwayRoadRoi core(params);
  const auto output=std::get<0>(core.process(cloud({{-40,4,1},{20,4,1}}),{},pose(5)));
  EXPECT_EQ((std::vector<float>{0,1}),indices(output));
}
TEST(HighwayRoadRoi, ExtendedRearReachIncludesNinetyMetres){RoadMap road;road.straight(-150,150,2,-2);road.straight(-150,150,6,2);
 auto p=parameters(road,100);p.backward_distance_m=100;pkg::HighwayRoadRoi core(p);
 EXPECT_EQ((std::vector<float>{0}),indices(std::get<0>(core.process(cloud({{-90,4,1},{-101,4,1}}),{},pose()))));
}
