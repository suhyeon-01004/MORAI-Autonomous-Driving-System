#pragma once
#include <path_planner/banks/shared_map.hpp>
#include <path_planner/libraries/types.hpp>
#include <lanelet2_routing/RoutingGraph.h>
#include <lanelet2_traffic_rules/TrafficRulesFactory.h>
#include <boost/geometry.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/geometries/polygon.hpp>
#include <boost/geometry/geometries/multi_polygon.hpp>
#include <boost/geometry/geometries/multi_point.hpp>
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
  double sample_step_m = 0.25;
  double vehicle_front_m = 3.845008;
  double vehicle_rear_m = 0.79;
  double vehicle_half_width_m = 1.080418;
  double collision_margin_m = 0.35;
  double road_margin_m = 0.15;
  double maximum_curvature = 0.20;
  double static_speed_mps = 0.30;
  double dynamic_speed_mps = 0.80;
  double static_confirm_sec = 0.8;
  double track_expiry_sec = 1.0;
  double dynamic_prediction_sec = 3.0;
  double stop_hold_sec = 0.8;
  double avoidance_speed_mps = 3.0;
  double transition_length_m = 12.0;
  double stop_buffer_m = 3.0;
  double stopping_deceleration_mps2 = 2.0;
  std::vector<double> lateral_offsets_m{0.5, -0.5, 1.0, -1.0, 1.5, -1.5, 2.0, -2.0, 2.5, -2.5, 3.0, -3.0};
};

// All motion classification, reference extraction, candidate generation,
// footprint/boundary checks and speed decisions live in this Core.
// Inputs are validated by SuhyeonInputs; no other planner Core is instantiated.
class PathPlannerSuhyeon {
  using Point = boost::geometry::model::d2::point_xy<double>;
  using Polygon = boost::geometry::model::polygon<Point>;
  using Region = boost::geometry::model::multi_polygon<Polygon>;
  struct Pose { double x, y, z, yaw; };
  // Motion history is not semantic identity: a never-moving NPC is observationally stationary.
  struct Track {
    interfaces::Object object;
    double last_stamp = 0, low_speed_since = -1;
    bool moving = false, stationary = false;
  };
  struct Segment { double ax, ay, bx, by; };
 public:
  PathPlannerSuhyeon(PathPlannerSuhyeonParameters parameters, SharedMap& shared)
      : parameters_(std::move(parameters)), map_(shared.map),
        rules_(lanelet::traffic_rules::TrafficRulesFactory::create(
            lanelet::Locations::Germany, lanelet::Participants::Vehicle)),
        graph_(lanelet::routing::RoutingGraph::build(*map_, *rules_)) {}

  Message process(const nav_msgs::Odometry& ego, const interfaces::CompetitionVehicleStatus& status,
                  const interfaces::Objects& objects, const Route& route) {
    Message base = reference(ego, route);
    if (base.points.size() < 2) {
      const auto q = ego.pose.pose.orientation;
      const double yaw = std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
      auto endpoint = base.points.front();
      endpoint.pose.pose.position.x += parameters_.sample_step_m*std::cos(yaw);
      endpoint.pose.pose.position.y += parameters_.sample_step_m*std::sin(yaw);
      base.points.push_back(endpoint);
      return stopped(std::move(base), 0);
    }
    const double now = ego.header.stamp.toSec();
    updateTracks(objects, now);
    publishMotion(objects);
    const auto sampled = resample(base);
    const auto stations = distances(sampled);
    double first_static = std::numeric_limits<double>::infinity();
    double last_static = 0;
    bool transient_block = false;
    for (const auto& entry : tracks_) {
      const auto& track = entry.second;
      const double collision = firstCollision(sampled, track, now, !track.stationary);
      if (!std::isfinite(collision)) continue;
      if (!track.stationary) transient_block = true;
      else {
        first_static = std::min(first_static, collision);
        const auto& o = track.object;
        last_static = std::max(last_static, signedStation(sampled, o.bbox_pose.position.x,
            o.bbox_pose.position.y) + std::hypot(o.bbox_size.x, o.bbox_size.y)/2 +
            parameters_.vehicle_rear_m + parameters_.stop_buffer_m);
      }
    }
    if (transient_block) stop_until_ = now + parameters_.stop_hold_sec;
    if (transient_block || now < stop_until_) {
      report("dynamic_or_unconfirmed_stop");
      return stopped(std::move(base), 0);
    }
    const bool blocked = std::isfinite(first_static);
    if (!blocked && !bypassing_) { report("local_path"); return base; }

    buildCorridor(sampled);
    const auto& origin = sampled.points.front().pose.pose;
    const double heading = headingOf(origin);
    const double current_offset = -(ego.pose.pose.position.x-origin.position.x)*std::sin(heading) +
                                   (ego.pose.pose.position.y-origin.position.y)*std::cos(heading);
    double exit_station = bypassing_ ? signedStation(sampled, return_x_, return_y_) : 0;
    if (blocked) exit_station = std::max(exit_station, last_static);
    // Keep the physical bypass direction until the obstacle has been passed.
    if (!blocked && exit_station < -parameters_.transition_length_m && std::abs(current_offset) < 0.15) {
      bypassing_ = false; locked_sign_ = 0; report("local_path"); return base;
    }
    std::vector<double> offsets = blocked ? parameters_.lateral_offsets_m : std::vector<double>{0};
    Message best;
    double best_cost = std::numeric_limits<double>::infinity();
    double best_offset = 0;
    for (double offset : offsets) {
      if (blocked && locked_sign_ != 0 && offset*locked_sign_ < 0) continue;
      const double entry_length = blocked ? std::max(0.5, std::min(parameters_.transition_length_m,
          first_static - parameters_.stop_buffer_m)) : parameters_.transition_length_m;
      Message candidate = shifted(sampled, stations, current_offset, offset, entry_length, exit_station);
      if (!feasible(candidate, now)) continue;
      const double cost = std::abs(offset) + (bypassing_ ? 0.3*std::abs(offset-previous_offset_) : 0);
      if (cost < best_cost) { best_cost = cost; best = std::move(candidate); best_offset = offset; }
    }
    if (best.points.empty()) {
      report("no_legal_bypass_stop");
      const double station = blocked ? std::max(0.0, first_static-parameters_.stop_buffer_m) : 0;
      const double braking = status.velocity_x_mps*status.velocity_x_mps /
          (2*parameters_.stopping_deceleration_mps2);
      const bool legal_approach = legalGeometry(sampled, station);
      return stopped(std::move(base), station <= braking || !legal_approach ? 0 : station);
    }
    if (blocked) {
      bypassing_ = true;
      locked_sign_ = best_offset > 0 ? 1 : -1;
      previous_offset_ = best_offset;
      const auto anchor = sample(sampled, stations, std::min(exit_station, stations.back()));
      // Preserve an anchor beyond the local horizon by extending its last tangent.
      const double extra = std::max(0.0, exit_station-stations.back());
      return_x_ = anchor.x + extra*std::cos(anchor.yaw);
      return_y_ = anchor.y + extra*std::sin(anchor.yaw);
    } else if (std::abs(current_offset) < 0.15) {
      bypassing_ = false; locked_sign_ = 0;
    }
    for (auto& p : best.points) { p.velocity = parameters_.avoidance_speed_mps; p.acceleration = 0; }
    report(blocked ? "static_bypass" : "return_to_reference");
    return best;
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
      const double gap = stamp-track.last_stamp;
      if (track.last_stamp != 0 && gap > parameters_.track_expiry_sec) track = Track{};
      const double speed = object.velocity_available ? std::hypot(object.velocity.x, object.velocity.y) :
          std::numeric_limits<double>::infinity();
      if (speed >= parameters_.dynamic_speed_mps && object.velocity_available) track.moving = true;
      if (!track.moving && speed <= parameters_.static_speed_mps) {
        if (track.low_speed_since < 0) track.low_speed_since = stamp;
        track.stationary = stamp-track.low_speed_since >= parameters_.static_confirm_sec;
      } else { track.low_speed_since = -1; track.stationary = false; }
      track.object = object; track.last_stamp = stamp;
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
  static double smooth(double t) {t=std::max(0.0,std::min(1.0,t));return t*t*t*(10+t*(-15+6*t));}
  Message shifted(const Message& base,const std::vector<double>& s,double current,double offset,
                  double entry,double exit) const {
    Message result=base;
    for (std::size_t i=0;i<s.size();++i) {
      const double yaw=headingOf(base.points[i].pose.pose);
      double d=current+(offset-current)*smooth(s[i]/entry);
      if (offset!=0 && s[i]>exit) d=offset*(1-smooth((s[i]-exit)/parameters_.transition_length_m));
      auto& p=result.points[i].pose.pose.position; p.x-=std::sin(yaw)*d;p.y+=std::cos(yaw)*d;
    }
    headings(result);return result;
  }
  static Polygon rectangle(double x,double y,double yaw,double front,double rear,double half_width) {
    Polygon polygon;
    for (const auto& p : std::array<std::array<double,2>,4>{{{{front,half_width}},{{front,-half_width}},{{-rear,-half_width}},{{-rear,half_width}}}})
      polygon.outer().emplace_back(x+p[0]*std::cos(yaw)-p[1]*std::sin(yaw),
                                   y+p[0]*std::sin(yaw)+p[1]*std::cos(yaw));
    boost::geometry::correct(polygon);return polygon;
  }
  Polygon vehicle(const Pose& p,double margin) const {
    return rectangle(p.x,p.y,p.yaw,parameters_.vehicle_front_m+margin,
                     parameters_.vehicle_rear_m+margin,parameters_.vehicle_half_width_m+margin);
  }
  Polygon obstacle(const Track& track,double time) const {
    const auto& o=track.object;
    const double age=track.stationary?0:std::max(0.0,time-track.last_stamp);
    const double vx=o.velocity_available?o.velocity.x:0,vy=o.velocity_available?o.velocity.y:0;
    return rectangle(o.bbox_pose.position.x+vx*age,o.bbox_pose.position.y+vy*age,
        headingOf(o.bbox_pose),o.bbox_size.x/2,o.bbox_size.x/2,o.bbox_size.y/2);
  }
  double firstCollision(const Message& path,const Track& track,double now,bool predict) const {
    const auto s=distances(path);
    const int steps=predict?static_cast<int>(std::ceil(parameters_.dynamic_prediction_sec/0.25)):0;
    std::vector<Polygon> occupancy;
    auto previous = obstacle(track, now);
    occupancy.push_back(previous);
    for (int k=1;k<=steps;++k) {
      const auto next = obstacle(track, now+0.25*k);
      boost::geometry::model::multi_point<Point> vertices;
      for (const auto& p : previous.outer()) vertices.push_back(p);
      for (const auto& p : next.outer()) vertices.push_back(p);
      Polygon swept;
      boost::geometry::convex_hull(vertices, swept);
      occupancy.push_back(std::move(swept));
      previous = next;
    }
    for (std::size_t i=0;i<path.points.size();++i) {
      const auto& q=path.points[i].pose.pose;const auto& p=q.position;
      const auto box=vehicle({p.x,p.y,p.z,headingOf(q)},parameters_.collision_margin_m+parameters_.sample_step_m);
      for (const auto& occupied : occupancy)
        if (boost::geometry::intersects(box, occupied)) return s[i];
    }
    return std::numeric_limits<double>::infinity();
  }
  void buildCorridor(const Message& reference) {
    corridor_.clear(); forbidden_.clear();
    double minx=std::numeric_limits<double>::infinity(),miny=minx,maxx=-minx,maxy=-minx;
    for (const auto& p:reference.points) {minx=std::min(minx,p.pose.pose.position.x);maxx=std::max(maxx,p.pose.pose.position.x);miny=std::min(miny,p.pose.pose.position.y);maxy=std::max(maxy,p.pose.pose.position.y);}
    const double pad=parameters_.vehicle_front_m+5;
    minx-=pad;miny-=pad;maxx+=pad;maxy+=pad;
    lanelet::ConstLanelets lanes=reference_lanes_;
    for (const auto& lane:reference_lanes_) {
      const auto left=graph_->left(lane),right=graph_->right(lane);
      if (left) lanes.push_back(*left);
      if (right) lanes.push_back(*right);
    }
    std::vector<lanelet::Id> ids;
    for (const auto& lane:lanes) {
      if (std::find(ids.begin(),ids.end(),lane.id())!=ids.end()) continue;
      double lane_minx=std::numeric_limits<double>::infinity(),lane_miny=lane_minx;
      double lane_maxx=-lane_minx,lane_maxy=-lane_minx;
      for (const auto& p:lane.polygon2d()) {
        lane_minx=std::min(lane_minx,p.x());lane_maxx=std::max(lane_maxx,p.x());
        lane_miny=std::min(lane_miny,p.y());lane_maxy=std::max(lane_maxy,p.y());
      }
      if (lane_maxx<minx || lane_minx>maxx || lane_maxy<miny || lane_miny>maxy) continue;
      ids.push_back(lane.id());Polygon polygon;
      for (const auto& p:lane.polygon2d()) polygon.outer().emplace_back(p.x(),p.y());
      boost::geometry::correct(polygon);
      if (corridor_.empty()) corridor_.push_back(polygon);
      else {Region merged;boost::geometry::union_(corridor_,polygon,merged);corridor_=std::move(merged);}
    }
    for (const auto& line:map_->lineStringLayer) {
      const std::string type=line.attributeOr("type",std::string());
      if (type=="virtual" || type=="stop_line") continue;
      const std::string subtype=line.attributeOr("subtype",std::string());
      const std::string semantic=line.attributeOr("mgeo:semantic",std::string());
      if (subtype.find("solid")==std::string::npos && semantic!="center_line") continue;
      for(std::size_t i=1;i<line.size();++i) {
        const auto& a=line[i-1];const auto& b=line[i];
        if(std::max(a.x(),b.x())<minx||std::min(a.x(),b.x())>maxx||std::max(a.y(),b.y())<miny||std::min(a.y(),b.y())>maxy) continue;
        forbidden_.push_back({a.x(),a.y(),b.x(),b.y()});
      }
    }
  }
  bool legalGeometry(const Message& path,double until_station) const {
    const auto s=distances(path);
    for(std::size_t i=0;i<path.points.size();++i) {
      if (s[i] > until_station+parameters_.sample_step_m) break;
      const auto& q=path.points[i].pose.pose;const auto& p=q.position;
      const double yaw=headingOf(q);
      if (i>0) {
        const double previous=headingOf(path.points[i-1].pose.pose);
        const double turn=std::abs(std::remainder(yaw-previous,6.283185307179586));
        if(turn>parameters_.maximum_curvature*(s[i]-s[i-1])) return false;
      }
      const double sweep=parameters_.sample_step_m*(1+parameters_.maximum_curvature*
          std::hypot(parameters_.vehicle_front_m,parameters_.vehicle_half_width_m));
      const auto footprint=vehicle({p.x,p.y,p.z,yaw},parameters_.road_margin_m+sweep);
      Region outside;boost::geometry::difference(footprint,corridor_,outside);
      double area=0;for(const auto& polygon:outside)area+=std::abs(boost::geometry::area(polygon));
      if(area>1e-6) return false;
      for(const auto& line:forbidden_) {
        boost::geometry::model::segment<Point> segment(Point(line.ax,line.ay),Point(line.bx,line.by));
        if(boost::geometry::intersects(footprint,segment)) return false;
      }
    }
    return true;
  }
  bool feasible(const Message& path,double now) const {
    if (!legalGeometry(path, std::numeric_limits<double>::infinity())) return false;
    for (const auto& entry:tracks_)
      if(std::isfinite(firstCollision(path,entry.second,now,!entry.second.stationary))) return false;
    return true;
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
  std::shared_ptr<lanelet::LaneletMap> map_;
  lanelet::traffic_rules::TrafficRulesPtr rules_;
  lanelet::routing::RoutingGraphUPtr graph_;
  lanelet::ConstLanelets reference_lanes_;
  Region corridor_;
  std::vector<Segment> forbidden_;
  std::unordered_map<std::uint32_t,Track> tracks_;
  node_pipeline::Visualizer<visualization_msgs::Marker> motion_visualizer_{"suhyeon_object_motion"};
  bool bypassing_=false;
  int locked_sign_=0;
  double previous_offset_=0,return_x_=0,return_y_=0,stop_until_=-1;
  std::string mode_;
};
}  // namespace path_planner
