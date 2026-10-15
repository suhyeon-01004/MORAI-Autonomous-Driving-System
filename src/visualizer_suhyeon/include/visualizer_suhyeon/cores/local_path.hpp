#pragma once
#include <interfaces/Path.h>
#include <visualization_msgs/Marker.h>
#include <algorithm>

namespace visualizer_suhyeon {
struct LocalPathParameters {
  bool flatten_z = true;
};

class LocalPath {
 public:
  explicit LocalPath(LocalPathParameters parameters = {}) : parameters_(parameters) {}

  visualization_msgs::Marker process(const interfaces::Path& input) {
    visualization_msgs::Marker path;
    path.ns = "local_path";
    path.type = visualization_msgs::Marker::LINE_STRIP;
    path.action = input.points.empty() ? visualization_msgs::Marker::DELETE : visualization_msgs::Marker::ADD;
    path.pose.orientation.w = 1.0;
    path.scale.x = 0.12;
    path.color.r = 1.0; path.color.g = 0.55; path.color.b = 0.0; path.color.a = 1.0;
    path.frame_locked = true;
    path.lifetime = ros::Duration(0.5);
    path.points.reserve(input.points.size());
    for (const auto& input_point : input.points) {
      auto point = input_point.pose.pose.position;
      point.z = (parameters_.flatten_z ? 0.0 : point.z) + 0.1;
      path.points.push_back(point);
    }
    return path;
  }

 private:
  LocalPathParameters parameters_;
};
}  // namespace visualizer_suhyeon
