#pragma once
#include <path_planner/banks/shared_map.hpp>
#include <path_planner/libraries/types.hpp>
#include <lanelet2_routing/RoutingGraph.h>
#include <lanelet2_traffic_rules/TrafficRulesFactory.h>
#include <ros/console.h>
#include <node_pipeline/extension.hpp>
#include <visualization_msgs/Marker.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace path_planner {
struct PathPlannerSuhyeonParameters {
  double local_path_length_m = 50;
  double sample_step_m = 0.5;
  double vehicle_front_m = 3.845008;
  double vehicle_rear_m = 0.79;
  double vehicle_half_width_m = 1.080418;
  double collision_margin_m = 0.25;
  double static_speed_mps = 0.3;
  double dynamic_speed_mps = 0.8;
  double track_expiry_sec = 1.0;
  double dynamic_prediction_sec = 3.0;
  double avoidance_speed_mps = 3.0;
  double transition_length_m = 6.0;
  double stop_buffer_m = 2.0;
  double stopping_deceleration_mps2 = 2.0;
};

// Route extraction, motion classification and Lanelet lane changes stay in this Core.
class PathPlannerSuhyeon {
  struct Pose { double x, y, z, yaw; };
  struct Track {
    interfaces::Object object;
    double last_stamp = 0;
    bool moving = false, stationary = false;
  };
 public:
  PathPlannerSuhyeon(PathPlannerSuhyeonParameters parameters, SharedMap& shared)
      : parameters_(std::move(parameters)),
        rules_(lanelet::traffic_rules::TrafficRulesFactory::create(
            lanelet::Locations::Germany, lanelet::Participants::Vehicle)),
        graph_(lanelet::routing::RoutingGraph::build(*shared.map, *rules_)) {}

  Message process(const nav_msgs::Odometry& ego, const interfaces::CompetitionVehicleStatus&,
                  const interfaces::Objects& objects, const Route& route) {
    Message base = reference(ego, route);
    if (base.points.size() < 2) {
      auto end = base.points.front();
      const double yaw = headingOf(ego.pose.pose);
      end.pose.pose.position.x += parameters_.sample_step_m*std::cos(yaw);
      end.pose.pose.position.y += parameters_.sample_step_m*std::sin(yaw);
      base.points.push_back(end);
      return stopped(std::move(base), 0);
    }
    updateTracks(objects, ego.header.stamp.toSec());
    publishMotion(objects);
    Message current = base;
    if (!lane_change_.points.empty()) {
      current = trim(lane_change_, ego.pose.pose.position);
      const auto& a=current.points.front().pose.pose.position;
      const auto& b=base.points.front().pose.pose.position;
      const bool completed=signedStation(lane_change_,ego.pose.pose.position.x,ego.pose.pose.position.y)>=handover_m_ &&
          std::hypot(a.x-b.x,a.y-b.y)<0.5;
      if (completed || distances(current).back()<5) { lane_change_.points.clear(); current=base; }
    }
    double blocked = std::numeric_limits<double>::infinity();
    for (const auto& entry : tracks_) {
      const double collision = firstCollision(current, entry.second);
      if (!std::isfinite(collision)) continue;
      if (!entry.second.stationary) {
        report("dynamic_or_unconfirmed_stop");
        return stopped(std::move(current), 0);
      }
      blocked = std::min(blocked, collision);
    }
    if (!std::isfinite(blocked)) {
      report(lane_change_.points.empty() ? "local_path" : "lanelet_lane_change");
      return current;
    }
    if (lane_change_.points.empty()) {
      Message candidate = changeLane(base, ego, blocked);
      if (!candidate.points.empty()) {
        lane_change_ = candidate;
        report("lanelet_lane_change");
        return candidate;
      }
    }
    report("lanelet_blocked_stop");
    return stopped(std::move(current), std::max(0.0, blocked-parameters_.stop_buffer_m));
  }

 private:
  static double headingOf(const geometry_msgs::Pose& p) {
    return std::atan2(2*(p.orientation.w*p.orientation.z+p.orientation.x*p.orientation.y),
                      1-2*(p.orientation.y*p.orientation.y+p.orientation.z*p.orientation.z));
  }
  void report(const std::string& mode) {
    if (mode != mode_) { ROS_INFO_STREAM("[path_planner_suhyeon] " << mode); mode_ = mode; }
  }
  void updateTracks(const interfaces::Objects& objects, double now) {
    const double stamp = objects.header.stamp.toSec();
    for (const auto& object : objects.objects) {
      auto& track = tracks_[object.id];
      if (stamp <= track.last_stamp) continue;
      const double speed = object.velocity_available ? std::hypot(object.velocity.x, object.velocity.y) :
          std::numeric_limits<double>::infinity();
      if (object.velocity_available && speed >= parameters_.dynamic_speed_mps) track.moving = true;
      track.stationary = !track.moving && object.velocity_available && speed <= parameters_.static_speed_mps;
      track.object = object;
      track.last_stamp = stamp;
    }
    for (auto it = tracks_.begin(); it != tracks_.end();) {
      if (now-it->second.last_stamp > parameters_.track_expiry_sec) it = tracks_.erase(it);
      else ++it;
    }
  }
  void publishMotion(const interfaces::Objects& objects) {
    visualization_msgs::Marker marker;
    marker.header = objects.header;
    marker.ns = "suhyeon_object_motion";
    marker.type = visualization_msgs::Marker::LINE_LIST;
    marker.action = objects.objects.empty() ? visualization_msgs::Marker::DELETE : visualization_msgs::Marker::ADD;
    marker.pose.orientation.w = 1;
    marker.scale.x = 0.28;
    marker.color.a = 1;
    marker.lifetime = ros::Duration(0.5);
    for (const auto& object : objects.objects) {
      const auto track = tracks_.find(object.id);
      std_msgs::ColorRGBA color;
      color.a = 1;
      if (track != tracks_.end() && track->second.moving) { color.r = 1; color.g = 0.15; color.b = 0.15; }
      else if (track != tracks_.end() && track->second.stationary) { color.r = 0.15; color.g = 0.55; color.b = 1; }
      else { color.r = 1; color.g = 0.85; color.b = 0.1; }
      const auto& q = object.bbox_pose.orientation;
      std::array<geometry_msgs::Point, 8> corners;
      for (unsigned i = 0; i < corners.size(); ++i) {
        const double x = (i & 1 ? 0.5 : -0.5)*object.bbox_size.x;
        const double y = (i & 2 ? 0.5 : -0.5)*object.bbox_size.y;
        const double z = (i & 4 ? 0.5 : -0.5)*object.bbox_size.z;
        auto& p = corners[i];
        p.x = object.bbox_pose.position.x + (1-2*(q.y*q.y+q.z*q.z))*x + 2*(q.x*q.y-q.w*q.z)*y + 2*(q.x*q.z+q.w*q.y)*z;
        p.y = object.bbox_pose.position.y + 2*(q.x*q.y+q.w*q.z)*x + (1-2*(q.x*q.x+q.z*q.z))*y + 2*(q.y*q.z-q.w*q.x)*z;
        p.z = object.bbox_pose.position.z + 2*(q.x*q.z-q.w*q.y)*x + 2*(q.y*q.z+q.w*q.x)*y + (1-2*(q.x*q.x+q.y*q.y))*z;
      }
      for (unsigned i = 0; i < corners.size(); ++i) {
        for (unsigned axis = 0; axis < 3; ++axis) {
          const unsigned neighbor = i ^ (1u << axis);
          if (neighbor <= i) continue;
          marker.points.push_back(corners[i]); marker.colors.push_back(color);
          marker.points.push_back(corners[neighbor]); marker.colors.push_back(color);
        }
      }
    }
    motion_visualizer_.publish(marker);
  }
  static std::vector<double> distances(const Message& path) {
    std::vector<double> s(path.points.size(), 0);
    for (std::size_t i=1;i<s.size();++i) {
      const auto& a=path.points[i-1].pose.pose.position; const auto& b=path.points[i].pose.pose.position;
      s[i]=s[i-1]+std::hypot(b.x-a.x,b.y-a.y);
    }
    return s;
  }
  static Pose sample(const Message& path, const std::vector<double>& s, double station) {
    auto upper=std::upper_bound(s.begin(),s.end(),station);
    const std::size_t right=std::min(s.size()-1,std::max<std::size_t>(1,upper-s.begin()));
    const std::size_t left=right-1;
    const double t=std::max(0.0,std::min(1.0,(station-s[left])/(s[right]-s[left])));
    const auto& a=path.points[left].pose.pose.position; const auto& b=path.points[right].pose.pose.position;
    return {a.x+t*(b.x-a.x),a.y+t*(b.y-a.y),a.z+t*(b.z-a.z),std::atan2(b.y-a.y,b.x-a.x)};
  }
  static void headings(Message& path) {
    for (std::size_t i=0;i+1<path.points.size();++i) {
      auto& q=path.points[i].pose.pose.orientation;
      const auto& a=path.points[i].pose.pose.position; const auto& b=path.points[i+1].pose.pose.position;
      const double yaw=std::atan2(b.y-a.y,b.x-a.x); q.x=q.y=0; q.z=std::sin(yaw/2); q.w=std::cos(yaw/2);
    }
    path.points.back().pose.pose.orientation=path.points[path.points.size()-2].pose.pose.orientation;
  }
  Message resample(const Message& input) const {
    const auto s=distances(input); Message result;
    for (double d=0;d<s.back();d+=parameters_.sample_step_m) {
      const auto p=sample(input,s,d); appendPoint(result,{p.x,p.y,p.z});
    }
    result.points.push_back(input.points.back()); headings(result); return result;
  }
  static double signedStation(const Message& path, double x, double y) {
    double station=0,nearest=std::numeric_limits<double>::infinity(),chosen=0;
    for (std::size_t i=1;i<path.points.size();++i) {
      const auto& a=path.points[i-1].pose.pose.position;const auto& b=path.points[i].pose.pose.position;
      const double dx=b.x-a.x,dy=b.y-a.y,len=std::hypot(dx,dy);
      if (len==0) continue;
      const double raw=((x-a.x)*dx+(y-a.y)*dy)/(len*len);
      const double t=std::max(0.0,std::min(1.0,raw));
      const double distance=std::hypot(x-a.x-t*dx,y-a.y-t*dy);
      if (distance<nearest) {nearest=distance;chosen=station+((i==1&&raw<0)?raw:t)*len;}
      station+=len;
    }
    return chosen;
  }
  // A point-to-segment box overlap replaces polygon unions and swept-hull searches.
  double firstCollision(const Message& path, const Track& track) const {
    const auto& object = track.object;
    const auto stations = distances(path);
    double collision = std::numeric_limits<double>::infinity();
    const int steps = track.stationary || !object.velocity_available ? 0 :
        static_cast<int>(std::ceil(parameters_.dynamic_prediction_sec/0.25));
    for (std::size_t i=1;i<path.points.size();++i) {
      const auto& a = path.points[i-1].pose.pose.position;
      const auto& b = path.points[i].pose.pose.position;
      const double dx=b.x-a.x, dy=b.y-a.y, length=std::hypot(dx,dy);
      if (length == 0) continue;
      const double yaw=std::atan2(dy,dx), relative=headingOf(object.bbox_pose)-yaw;
      const double half_width=parameters_.vehicle_half_width_m+parameters_.collision_margin_m+
          (std::abs(std::sin(relative))*object.bbox_size.x+std::abs(std::cos(relative))*object.bbox_size.y)/2;
      const double half_length=(std::abs(std::cos(relative))*object.bbox_size.x+
          std::abs(std::sin(relative))*object.bbox_size.y)/2;
      for (int k=0;k<=steps;++k) {
        const double t=0.25*k;
        const double x=object.bbox_pose.position.x+(steps?object.velocity.x*t:0)-a.x;
        const double y=object.bbox_pose.position.y+(steps?object.velocity.y*t:0)-a.y;
        const double along=(x*dx+y*dy)/length, lateral=(-x*dy+y*dx)/length;
        if (std::abs(lateral)>half_width || along < -half_length-parameters_.vehicle_rear_m ||
            along>length+half_length+parameters_.vehicle_front_m) continue;
        collision=std::min(collision,std::max(0.0,stations[i-1]+along-half_length-parameters_.vehicle_front_m));
      }
    }
    return collision;
  }

  Message trim(const Message& path, const geometry_msgs::Point& position) const {
    lanelet::BasicLineString3d line;
    for (const auto& p:path.points) {
      const auto& q=p.pose.pose.position;line.emplace_back(q.x,q.y,q.z);
    }
    const auto projection=project(line,{position.x,position.y});
    Message result;appendPoint(result,projection.point);
    double length=0;appendLine(result,line,projection.segment+1,length);
    if (result.points.size()==1) {
      auto endpoint=result.points.front();
      const double yaw=headingOf(path.points.back().pose.pose);
      endpoint.pose.pose.position.x+=parameters_.sample_step_m*std::cos(yaw);
      endpoint.pose.pose.position.y+=parameters_.sample_step_m*std::sin(yaw);
      result.points.push_back(endpoint);
    }
    headings(result);
    for(auto& p:result.points) p.velocity=parameters_.avoidance_speed_mps;
    return result;
  }

  Message changeLane(const Message& base,const nav_msgs::Odometry& ego,double blocked) {
    const auto lanes=reference_lanes_;
    const auto sampled=resample(base);
    const auto stations=distances(sampled);
    // Prefer the right lane. RoutingGraph only returns neighbors with a legal lane change.
    for (bool right : {true,false}) {
      for (const auto& lane:lanes) {
        const auto neighbor=right?graph_->right(lane):graph_->left(lane);
        if (!neighbor) continue;
        const auto line=lane.centerline3d().basicLineString();
        const double begin=std::max(0.0,signedStation(sampled,line.front().x(),line.front().y()));
        const double end=signedStation(sampled,line.back().x(),line.back().y());
        if (begin>=blocked || end-begin<parameters_.transition_length_m) continue;
        const auto start=sample(sampled,stations,begin);
        nav_msgs::Odometry target_ego=ego;
        target_ego.pose.pose.position.x=start.x;target_ego.pose.pose.position.y=start.y;
        Route target_route=lanelet::routing::LaneletPath({*neighbor});
        const Message target=reference(target_ego,target_route);
        const auto target_s=distances(target);
        if (target.points.size()<2) continue;
        Message candidate;
        for (std::size_t i=0;i<sampled.points.size();++i) {
          auto point=sampled.points[i];
          if (stations[i]>begin) {
            const double d=stations[i]-begin;
            if (d>target_s.back()) break;
            const auto destination=sample(target,target_s,d);
            const double t=std::min(1.0,d/parameters_.transition_length_m);
            const double blend=t*t*(3-2*t);
            auto& p=point.pose.pose.position;
            p.x+=(destination.x-p.x)*blend;
            p.y+=(destination.y-p.y)*blend;
            p.z+=(destination.z-p.z)*blend;
          }
          point.velocity=parameters_.avoidance_speed_mps;
          candidate.points.push_back(point);
        }
        if (candidate.points.size()<2) continue;
        headings(candidate);
        bool occupied=false;
        for (const auto& entry:tracks_)
          if (std::isfinite(firstCollision(candidate,entry.second))) {occupied=true;break;}
        if (!occupied) { handover_m_=begin+parameters_.transition_length_m; return candidate; }
      }
    }
    return {};
  }
  Message stopped(Message path,double stop_station) const {
    const auto s=distances(path);
    for(std::size_t i=0;i<path.points.size();++i) {
      auto& p=path.points[i];p.velocity=std::min(parameters_.avoidance_speed_mps,
          std::sqrt(2*parameters_.stopping_deceleration_mps2*std::max(0.0,stop_station-s[i])));
      p.acceleration=p.velocity>0?-parameters_.stopping_deceleration_mps2:0;
    }
    return path;
  }
  Message reference(const nav_msgs::Odometry& ego,const Route& global_path) {
    const auto& route = *global_path;
    reference_lanes_.assign(route.begin(), route.end());
    const auto& position = ego.pose.pose.position;
    const lanelet::BasicPoint2d ego_xy(position.x, position.y);
    Message message;
    std::size_t first_lane = 0;
    auto projection = project(route.front().centerline3d().basicLineString(), ego_xy);
    for (std::size_t i = 1; i < route.size(); ++i) {
      const auto candidate = project(route[i].centerline3d().basicLineString(), ego_xy);
      if (candidate.squared_distance < projection.squared_distance) {
        first_lane = i;
        projection = candidate;
      }
    }
    const auto first_line = route[first_lane].centerline3d().basicLineString();
    appendPoint(message, projection.point);
    double length_m = 0;
    appendLine(message, first_line, projection.segment + 1, length_m);
    for (std::size_t i = first_lane + 1; i < route.size() && length_m < parameters_.local_path_length_m; ++i)
      appendLine(message, route[i].centerline3d().basicLineString(), 0, length_m);

    auto last = route.back();
    while (length_m < parameters_.local_path_length_m) {
      const auto successors = graph_->following(last, false);
      if (successors.empty()) break;
      const auto last_line = last.centerline3d().basicLineString();
      const auto incoming = last_line.back() - last_line[last_line.size() - 2];
      const double incoming_yaw = std::atan2(incoming.y(), incoming.x());
      auto score = [&](const lanelet::ConstLanelet& next) {
        const auto line = next.centerline3d().basicLineString();
        const auto direction = line[1] - line[0];
        return std::make_pair(1 - std::cos(std::atan2(direction.y(), direction.x()) - incoming_yaw), next.id());
      };
      const auto next = *std::min_element(successors.begin(), successors.end(),
          [&](const lanelet::ConstLanelet& a, const lanelet::ConstLanelet& b) { return score(a) < score(b); });
      const double previous_length_m = length_m;
      appendLine(message, next.centerline3d().basicLineString(), 0, length_m);
      reference_lanes_.push_back(next);
      last = next;
      if (length_m == previous_length_m) break;
    }
    for (std::size_t i = 0; i + 1 < message.points.size(); ++i) {
      const auto& from = message.points[i].pose.pose.position;
      const auto& to = message.points[i + 1].pose.pose.position;
      const double heading = std::atan2(to.y - from.y, to.x - from.x);
      auto& orientation = message.points[i].pose.pose.orientation;
      orientation.z = std::sin(heading / 2);
      orientation.w = std::cos(heading / 2);
    }
    if (message.points.size() > 1)
      message.points.back().pose.pose.orientation = message.points[message.points.size() - 2].pose.pose.orientation;
    return message;
  }


  struct Projection {
    lanelet::BasicPoint3d point;
    std::size_t segment = 0;
    double squared_distance = std::numeric_limits<double>::infinity();
  };

  static Projection project(const lanelet::BasicLineString3d& line, const lanelet::BasicPoint2d& position) {
    Projection closest;
    for (std::size_t i = 0; i + 1 < line.size(); ++i) {
      const lanelet::BasicPoint2d from = line[i].head<2>();
      const lanelet::BasicPoint2d delta = line[i + 1].head<2>() - from;
      const double squared_length = delta.squaredNorm();
      if (squared_length == 0) continue;
      const double ratio = std::max(0.0, std::min(1.0, (position - from).dot(delta) / squared_length));
      const lanelet::BasicPoint3d point = line[i] + ratio * (line[i + 1] - line[i]);
      const double distance = (point.head<2>() - position).squaredNorm();
      if (distance < closest.squared_distance) closest = {point, i, distance};
    }
    return closest;
  }

  static void appendPoint(Message& message, const lanelet::BasicPoint3d& position) {
    interfaces::PathPoint point;
    point.pose.pose.position.x = position.x();
    point.pose.pose.position.y = position.y();
    point.pose.pose.position.z = position.z();
    point.pose.pose.orientation.w = 1;
    point.velocity = std::numeric_limits<double>::quiet_NaN();
    message.points.push_back(point);
  }

  void appendLine(Message& message, const lanelet::BasicLineString3d& line,
                  std::size_t begin, double& length_m) const {
    for (std::size_t i = begin; i < line.size() && length_m < parameters_.local_path_length_m; ++i) {
      const auto& previous = message.points.back().pose.pose.position;
      const lanelet::BasicPoint3d from(previous.x, previous.y, previous.z);
      const lanelet::BasicPoint3d delta = line[i] - from;
      const double segment_m = delta.head<2>().norm();
      if (segment_m == 0) continue;
      const double take_m = std::min(segment_m, parameters_.local_path_length_m - length_m);
      appendPoint(message, from + (take_m / segment_m) * delta);
      length_m += take_m;
    }
  }


  PathPlannerSuhyeonParameters parameters_;
  lanelet::traffic_rules::TrafficRulesPtr rules_;
  lanelet::routing::RoutingGraphUPtr graph_;
  lanelet::ConstLanelets reference_lanes_;
  std::unordered_map<std::uint32_t,Track> tracks_;
  node_pipeline::Visualizer<visualization_msgs::Marker> motion_visualizer_{"suhyeon_object_motion"};
  Message lane_change_;
  double handover_m_=0;
  std::string mode_;
};
}  // namespace path_planner
