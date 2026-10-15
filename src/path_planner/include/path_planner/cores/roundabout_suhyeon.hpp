#pragma once
#include <path_planner/banks/shared_map.hpp>
#include <path_planner/libraries/types.hpp>
#include <ros/console.h>
#include <node_pipeline/extension.hpp>
#include <visualization_msgs/Marker.h>
#include <array>
#include <string>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <vector>

namespace path_planner {
struct RoundaboutSuhyeonParameters {
  std::vector<lanelet::Id> ring_lanelet_ids;
  double local_path_length_m=55;
  double center_x_m=-102, center_y_m=343;
  double stop_x_m=-99.2657, stop_y_m=317.7913;
  double merge_x_m=-96, merge_y_m=326;
  double activation_radius_m=100, exit_radius_m=50;
  double cruise_speed_mps=15.0/3.6, approach_speed_mps=60.0/3.6, acceleration_mps2=1.2, deceleration_mps2=3;
  double vehicle_front_m=3.845008, vehicle_rear_m=0.79, vehicle_half_width_m=1.080418;
  double stop_buffer_m=1, stop_tolerance_m=0.6, stopped_speed_mps=0.15;
  double minimum_stop_sec=1, gap_confirmation_sec=0.4, gap_margin_sec=1;
  double tail_clearance_m=2, following_gap_m=3, following_time_sec=1.2;
  double ring_match_distance_m=3, collision_margin_m=0.4, track_expiry_sec=0.8;
  double collision_horizon_sec=2;
};

class RoundaboutSuhyeon {
  using Point=lanelet::BasicPoint3d;
  using Line=lanelet::BasicLineString3d;
  struct Projection {double station=0,distance=std::numeric_limits<double>::infinity(),yaw=0;Point point{0,0,0};};
  struct Track {interfaces::Object object;double stamp=0;bool velocity_known=false;double vx=0,vy=0;};
  enum class Phase {Approach,Wait,Enter,Follow};
 public:
  RoundaboutSuhyeon(RoundaboutSuhyeonParameters parameters,SharedMap& shared):p_(std::move(parameters)) {
    for(auto id:p_.ring_lanelet_ids) {
      const auto lane=std::find_if(shared.map->laneletLayer.begin(),shared.map->laneletLayer.end(),
          [id](const lanelet::Lanelet& value){return value.id()==id;});
      for(const auto& point:lane->centerline3d()) append(ring_,{point.x(),point.y(),point.z()});
    }
    append(ring_,ring_.front());
    ring_length_=length(ring_);
    merge_station_=project(ring_,{p_.merge_x_m,p_.merge_y_m,0}).station;
  }

  Message process(const nav_msgs::Odometry& ego,const interfaces::CompetitionVehicleStatus& competition,
                  const interfaces::Objects& objects,const Route& route) {
    const auto& position=ego.pose.pose.position;
    const Point origin(position.x,position.y,position.z);
    const double now=ego.header.stamp.toSec(),speed=std::abs(competition.velocity_x_mps);
    const double radius=std::hypot(position.x-p_.center_x_m,position.y-p_.center_y_m);
    now_sec_=now;
    auto line=reference(*route,origin);
    Message path=message(line);
    update(objects,now);
    publishMotion(objects,ego);
    if(radius>p_.activation_radius_m && phase_==Phase::Approach) return path;
    if(!initialized_) {
      // Starting after the entry must not request a stop in the circulating lane.
      if(position.y>p_.stop_y_m+2 && project(ring_,origin).distance<p_.ring_match_distance_m) phase_=Phase::Follow;
      initialized_=true;
    }
    if(phase_==Phase::Follow && radius>p_.exit_radius_m) return path;
    const double stop_station=project(line,{p_.stop_x_m,p_.stop_y_m,position.z}).station;
    const double stopping_distance=std::max(0.0,stop_station-p_.vehicle_front_m-p_.stop_buffer_m);
    if(phase_==Phase::Approach) {
      double station=0;
      for(std::size_t i=0;i<path.points.size();++i) {
        if(i)station+=(line[i]-line[i-1]).head<2>().norm();
        path.points[i].velocity=std::min(p_.approach_speed_mps,
            std::sqrt(2*p_.deceleration_mps2*std::max(0.0,stopping_distance-station)));
      }
      if(stopping_distance<=p_.stop_tolerance_m)setSpeed(path,0);
      if(stopping_distance<=p_.stop_tolerance_m && speed<=p_.stopped_speed_mps) {
        if(stopped_since_<0)stopped_since_=now;
        if(now-stopped_since_>=p_.minimum_stop_sec) {phase_=Phase::Wait;ROS_INFO("[roundabout_suhyeon] waiting for merge gap");}
      } else stopped_since_=-1;
      return path;
    }
    if(phase_==Phase::Wait) {
      // Time for the rear of Ego to clear the conflict point, including launch time.
      const double distance=project(line,{p_.merge_x_m,p_.merge_y_m,position.z}).station+
          p_.vehicle_rear_m+p_.tail_clearance_m;
      const double required=arrivalTime(distance)+p_.gap_margin_sec;
      required_sec_=required;
      if(gapOpen(line,required)) {
        if(gap_since_<0)gap_since_=now;
        if(now-gap_since_>=p_.gap_confirmation_sec) {phase_=Phase::Enter;ROS_INFO("[roundabout_suhyeon] merge gap accepted");}
      } else gap_since_=-1;
      if(phase_==Phase::Wait) {setSpeed(path,0);return path;}
    }
    if(phase_==Phase::Enter && project(ring_,origin).distance<2 && position.y>p_.merge_y_m-2) {
      phase_=Phase::Follow;ROS_INFO("[roundabout_suhyeon] following circulating lane");
    }
    // The accepted gap is not revoked on every frame. Only actual following or
    // a time-aligned collision prediction can brake once entry has begun.
    double target=p_.cruise_speed_mps;
    for(const auto& entry:tracks_) {
      const auto& track=entry.second;
      const auto& o=track.object;
      const auto prediction=forecast(track,0);
      const auto projection=project(line,prediction.point);
      if(projection.station<=0.01 || projection.distance>p_.vehicle_half_width_m+o.bbox_size.y/2+p_.collision_margin_m)continue;
      const double gap=projection.station-p_.vehicle_front_m-o.bbox_size.x/2;
      if(gap<=0)target=0;
      else {
        const double lead=track.velocity_known?std::max(0.0,track.vx*std::cos(projection.yaw)+track.vy*std::sin(projection.yaw)):0;
        target=std::min(target,std::max(0.0,lead+(gap-p_.following_gap_m)/p_.following_time_sec));
      }
    }
    for(const auto& entry:tracks_) {
      const auto& track=entry.second;
      const auto prediction=forecast(track,0);
      const auto ahead=project(line,prediction.point);
      // A following car catching our rear must not command us to brake.
      // Check its present footprint, but do not stop to yield after committing.
      const bool on_ring=prediction.distance<=p_.ring_match_distance_m+track.object.bbox_size.y/2;
      const bool rear=phase_==Phase::Follow && on_ring
          ? wrap(prediction.station-project(ring_,origin).station)>ring_length_/2
          : ahead.station<=0.01;
      if(collision(line,speed,target,track,rear?0.001:p_.collision_horizon_sec)) {target=0;break;}
    }
    setSpeed(path,target);
    return path;
  }
 private:
  void publishMotion(const interfaces::Objects& objects,const nav_msgs::Odometry& ego) {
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
      if (track != tracks_.end() && track->second.velocity_known && std::hypot(track->second.vx,track->second.vy)>0.8) { color.r = 1; color.g = 0.15; color.b = 0.15; }
      else if (track != tracks_.end() && track->second.velocity_known && std::hypot(track->second.vx,track->second.vy)<0.3) { color.r = 0.15; color.g = 0.55; color.b = 1; }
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
    visualization_msgs::Marker text;
    text.header=ego.header;text.ns="roundabout_status";text.id=1;
    text.type=visualization_msgs::Marker::TEXT_VIEW_FACING;text.action=visualization_msgs::Marker::ADD;
    text.pose.position=ego.pose.pose.position;text.pose.position.z+=3;
    text.pose.orientation.w=1;text.scale.z=1;text.color.r=1;text.color.g=1;text.color.a=1;
    text.lifetime=ros::Duration(0.5);
    text.text=phase_==Phase::Approach?"Roundabout: approach":phase_==Phase::Wait?"Roundabout: WAIT":phase_==Phase::Enter?"Roundabout: ENTER":"Roundabout: FOLLOW";
    if(phase_==Phase::Wait)text.text+="\n"+wait_reason_+" id="+std::to_string(blocking_id_)+
        "\nnext="+std::to_string(arrival_sec_)+"s need="+std::to_string(required_sec_)+"s";
    status_visualizer_.publish(text);
  }

  static void append(Line& line,const Point& point) {
    if(line.empty() || (point-line.back()).head<2>().norm()>1e-6)line.push_back(point);
  }
  static double length(const Line& line) {
    double result=0;for(std::size_t i=1;i<line.size();++i)result+=(line[i]-line[i-1]).head<2>().norm();return result;
  }
  static Projection project(const Line& line,const Point& point) {
    Projection result;double station=0;
    for(std::size_t i=1;i<line.size();++i) {
      const auto d=(line[i]-line[i-1]).head<2>().eval();const double n=d.norm();
      if(n==0)continue;
      const double t=std::max(0.0,std::min(1.0,(point-line[i-1]).head<2>().dot(d)/(n*n)));
      const Point q=line[i-1]+t*(line[i]-line[i-1]);const double distance=(q-point).head<2>().norm();
      if(distance<result.distance)result={station+t*n,distance,std::atan2(d.y(),d.x()),q};
      station+=n;
    }
    return result;
  }
  static Projection sample(const Line& line,double station) {
    for(std::size_t i=1;i<line.size();++i) {
      const double n=(line[i]-line[i-1]).head<2>().norm();if(n==0)continue;
      if(station<=n || i+1==line.size()) {
        const double t=std::max(0.0,std::min(1.0,station/n));
        return {0,0,std::atan2(line[i].y()-line[i-1].y(),line[i].x()-line[i-1].x()),line[i-1]+t*(line[i]-line[i-1])};
      }
      station-=n;
    }
    return {0,0,0,line.front()};
  }
  Line reference(const lanelet::routing::LaneletPath& route,const Point& origin) const {
    std::size_t first=0;auto best=project(route.front().centerline3d().basicLineString(),origin);
    for(std::size_t i=1;i<std::min<std::size_t>(2,route.size());++i) {
      const auto q=project(route[i].centerline3d().basicLineString(),origin);
      if(q.distance<best.distance) {first=i;best=q;}
    }
    Line line;append(line,best.point);double distance=0;
    for(std::size_t i=first;i<route.size() && distance<p_.local_path_length_m;++i) {
      const auto center=route[i].centerline3d().basicLineString();
      double skip=project(center,line.back()).station,traveled=0;
      for(std::size_t j=1;j<center.size() && distance<p_.local_path_length_m;++j) {
        traveled+=(center[j]-center[j-1]).head<2>().norm();if(traveled<=skip+1e-6)continue;
        const auto d=center[j]-line.back();const double n=d.head<2>().norm();if(n==0)continue;
        const double take=std::min(n,p_.local_path_length_m-distance);
        append(line,line.back()+take/n*d);distance+=take;
      }
    }
    return line;
  }
  static Message message(const Line& line) {
    Message path;
    for(std::size_t i=0;i<line.size();++i) {
      interfaces::PathPoint point;point.pose.pose.position.x=line[i].x();point.pose.pose.position.y=line[i].y();point.pose.pose.position.z=line[i].z();
      const auto d=i+1<line.size()?Point(line[i+1]-line[i]):i?Point(line[i]-line[i-1]):Point(1,0,0);
      const double yaw=std::atan2(d.y(),d.x());point.pose.pose.orientation.z=std::sin(yaw/2);point.pose.pose.orientation.w=std::cos(yaw/2);
      point.velocity=std::numeric_limits<double>::quiet_NaN();path.points.push_back(point);
    }
    return path;
  }
  static void setSpeed(Message& path,double speed) {for(auto& point:path.points){point.velocity=speed;point.acceleration=0;}}
  void update(const interfaces::Objects& objects,double now) {
    const double stamp=objects.header.stamp.toSec();
    for(const auto& object:objects.objects) {
      auto found=tracks_.find(object.id);Track track;track.object=object;track.stamp=stamp;
      track.velocity_known=object.velocity_available;
      if(track.velocity_known) {track.vx=object.velocity.x;track.vy=object.velocity.y;}
      if(found!=tracks_.end()) {
        if(stamp<=found->second.stamp)continue;
      }
      // Partial LiDAR boxes can change their centroid by metres between frames.
      // Borrow motion only from a nearby, directly measured vehicle track rather
      // than differentiating that changing box into a fictitious oncoming car.
      if(!track.velocity_known) {
        double nearest=5.0;
        for(const auto& entry:tracks_) {
          const auto& neighbor=entry.second;
          if(!neighbor.object.velocity_available || now-neighbor.stamp>p_.track_expiry_sec)continue;
          const double distance=std::hypot(object.bbox_pose.position.x-neighbor.object.bbox_pose.position.x,
              object.bbox_pose.position.y-neighbor.object.bbox_pose.position.y);
          if(distance<nearest) {
            nearest=distance;track.vx=neighbor.vx;track.vy=neighbor.vy;track.velocity_known=true;
          }
        }
      }
      if(!track.velocity_known) {
        const Point position(object.bbox_pose.position.x,object.bbox_pose.position.y,object.bbox_pose.position.z);
        const auto location=project(ring_,position);
        if(location.distance<=p_.ring_match_distance_m+object.bbox_size.y/2) {
          std::vector<double> flow;
          for(const auto& candidate:objects.objects) {
            if(!candidate.velocity_available)continue;
            const auto q=project(ring_,{candidate.bbox_pose.position.x,candidate.bbox_pose.position.y,candidate.bbox_pose.position.z});
            const double along=candidate.velocity.x*std::cos(q.yaw)+candidate.velocity.y*std::sin(q.yaw);
            if(q.distance<=p_.ring_match_distance_m+candidate.bbox_size.y/2 && along>0.2)flow.push_back(along);
          }
          if(!flow.empty()) {
            std::sort(flow.begin(),flow.end());const double speed=flow[flow.size()/2];
            track.vx=speed*std::cos(location.yaw);track.vy=speed*std::sin(location.yaw);track.velocity_known=true;
          }
        }
      }
      tracks_[object.id]=track;
    }
    for(auto it=tracks_.begin();it!=tracks_.end();) {
      if(now-it->second.stamp>p_.track_expiry_sec)it=tracks_.erase(it);else ++it;
    }
  }
  double wrap(double station) const {return station-ring_length_*std::floor(station/ring_length_);}
  double arrivalTime(double distance) const {
    const double ramp=p_.cruise_speed_mps*p_.cruise_speed_mps/(2*p_.acceleration_mps2);
    return distance<=ramp?std::sqrt(2*distance/p_.acceleration_mps2):
        p_.cruise_speed_mps/p_.acceleration_mps2+(distance-ramp)/p_.cruise_speed_mps;
  }
  bool gapOpen(const Line& line,double required) {
    wait_reason_="gap open";blocking_id_=0;arrival_sec_=std::numeric_limits<double>::infinity();
    for(const auto& entry:tracks_) {
      const auto& t=entry.second;const auto& o=t.object;
      const auto q=forecast(t,0);
      if(q.distance>p_.ring_match_distance_m+o.bbox_size.y/2)continue;
      const double half=o.bbox_size.x/2;
      if(std::min(wrap(q.station-merge_station_),wrap(merge_station_-q.station))<half+p_.tail_clearance_m) {wait_reason_="vehicle near merge";blocking_id_=o.id;return false;}
      // Unknown motion away from the merge is not a veto on the entire circle.
      // Its present footprint is still checked against the complete entry path.
      const double speed=t.velocity_known?t.vx*std::cos(q.yaw)+t.vy*std::sin(q.yaw):0;
      const double distance=speed>0?wrap(merge_station_-q.station):wrap(q.station-merge_station_);
      const double arrival=std::abs(speed)>0.2?(distance-half)/std::abs(speed):std::numeric_limits<double>::infinity();
      arrival_sec_=std::min(arrival_sec_,arrival);
      // A car reaching the merge before Ego is not necessarily a conflict:
      // it may already have passed when Ego arrives. Compare both footprints
      // at the same time over the complete entry instead of requiring an empty
      // merge point throughout the whole launch interval.
      if(collision(line,0,p_.cruise_speed_mps,t,required)) {
        wait_reason_="predicted entry collision";blocking_id_=o.id;
        ROS_INFO_THROTTLE(1.0,"[roundabout_suhyeon] waiting: object=%u arrival=%.1fs entry_window=%.1fs",o.id,arrival,required);
        return false;
      }
    }
    return true;
  }
  double travel(double speed,double target,double time) const {
    const double a=target>=speed?p_.acceleration_mps2:-p_.deceleration_mps2;
    const double transition=std::min(time,std::abs(target-speed)/std::abs(a));
    return std::max(0.0,speed*transition+0.5*a*transition*transition+target*(time-transition));
  }
  Projection forecast(const Track& track,double future) const {
    const auto& o=track.object;
    const Point origin(o.bbox_pose.position.x,o.bbox_pose.position.y,o.bbox_pose.position.z);
    auto q=project(ring_,origin);
    const double time=std::max(0.0,now_sec_-track.stamp)+future;
    if(track.velocity_known && q.distance<=p_.ring_match_distance_m+o.bbox_size.y/2) {
      const double station=wrap(q.station+(track.vx*std::cos(q.yaw)+track.vy*std::sin(q.yaw))*time);
      auto result=sample(ring_,station);result.station=station;result.distance=q.distance;return result;
    }
    const auto& r=o.bbox_pose.orientation;
    q.yaw=std::atan2(2*(r.w*r.z+r.x*r.y),1-2*(r.y*r.y+r.z*r.z));
    q.point=origin;
    if(track.velocity_known){q.point.x()+=track.vx*time;q.point.y()+=track.vy*time;}
    return q;
  }
  bool collision(const Line& line,double speed,double target,const Track& track,double horizon=-1) const {
    const auto& o=track.object;
    for(double time=0;time<=(horizon>0?horizon:p_.collision_horizon_sec);time+=0.1) {
      const auto ego=sample(line,travel(speed,target,time));
      const auto prediction=forecast(track,time);
      const Point object=prediction.point;const double yaw=prediction.yaw;
      const double center_offset=(p_.vehicle_front_m-p_.vehicle_rear_m)/2;
      const double dx=object.x()-ego.point.x()-center_offset*std::cos(ego.yaw);
      const double dy=object.y()-ego.point.y()-center_offset*std::sin(ego.yaw);
      bool overlap=true;
      for(double axis:{ego.yaw,ego.yaw+1.5707963267948966,yaw,yaw+1.5707963267948966}) {
        const double extent=(p_.vehicle_front_m+p_.vehicle_rear_m)/2*std::abs(std::cos(axis-ego.yaw))+
            p_.vehicle_half_width_m*std::abs(std::sin(axis-ego.yaw))+o.bbox_size.x/2*std::abs(std::cos(axis-yaw))+
            o.bbox_size.y/2*std::abs(std::sin(axis-yaw))+p_.collision_margin_m;
        if(std::abs(dx*std::cos(axis)+dy*std::sin(axis))>extent){overlap=false;break;}
      }
      if(overlap)return true;
    }
    return false;
  }
  node_pipeline::Visualizer<visualization_msgs::Marker> motion_visualizer_{"suhyeon_object_motion"};
  node_pipeline::Visualizer<visualization_msgs::Marker> status_visualizer_{"roundabout_status"};
  std::string wait_reason_="observing";std::uint32_t blocking_id_=0;
  double required_sec_=0,arrival_sec_=std::numeric_limits<double>::infinity();
  RoundaboutSuhyeonParameters p_;Line ring_;double ring_length_=0,merge_station_=0;
  std::map<std::uint32_t,Track> tracks_;Phase phase_=Phase::Approach;
  bool initialized_=false;double stopped_since_=-1,gap_since_=-1,now_sec_=0;
};
}  // namespace path_planner
