#pragma once
#include <path_planner/banks/shared_map.hpp>
#include <path_planner/libraries/types.hpp>
#include <ros/console.h>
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
  double cruise_speed_mps=15.0/3.6, acceleration_mps2=1.2, deceleration_mps2=2;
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
        path.points[i].velocity=std::min(p_.cruise_speed_mps,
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
      if(gapOpen(required)) {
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
      if(gap<=p_.following_gap_m)target=0;
      else {
        const double lead=track.velocity_known?std::max(0.0,track.vx*std::cos(projection.yaw)+track.vy*std::sin(projection.yaw)):0;
        target=std::min(target,std::max(0.0,lead+(gap-p_.following_gap_m-speed*p_.following_time_sec)/p_.following_time_sec));
      }
    }
    for(const auto& entry:tracks_) if(collision(line,speed,target,entry.second)) {target=0;break;}
    setSpeed(path,target);
    return path;
  }
 private:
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
        const double dt=stamp-found->second.stamp;
        if(!track.velocity_known && dt>=0.05 && dt<=p_.track_expiry_sec) {
          track.vx=(object.bbox_pose.position.x-found->second.object.bbox_pose.position.x)/dt;
          track.vy=(object.bbox_pose.position.y-found->second.object.bbox_pose.position.y)/dt;
          track.velocity_known=true;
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
  bool gapOpen(double required) const {
    for(const auto& entry:tracks_) {
      const auto& t=entry.second;const auto& o=t.object;
      const auto q=forecast(t,0);
      if(q.distance>p_.ring_match_distance_m+o.bbox_size.y/2)continue;
      const double half=o.bbox_size.x/2;
      if(std::min(wrap(q.station-merge_station_),wrap(merge_station_-q.station))<half+p_.tail_clearance_m)return false;
      if(!t.velocity_known)return false;
      const double speed=t.vx*std::cos(q.yaw)+t.vy*std::sin(q.yaw);
      if(std::abs(speed)<0.2)continue;
      const double distance=speed>0?wrap(merge_station_-q.station):wrap(q.station-merge_station_);
      if((distance-half)/std::abs(speed)<required)return false;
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
  bool collision(const Line& line,double speed,double target,const Track& track) const {
    const auto& o=track.object;
    for(double time=0;time<=p_.collision_horizon_sec;time+=0.25) {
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
  RoundaboutSuhyeonParameters p_;Line ring_;double ring_length_=0,merge_station_=0;
  std::map<std::uint32_t,Track> tracks_;Phase phase_=Phase::Approach;
  bool initialized_=false;double stopped_since_=-1,gap_since_=-1,now_sec_=0;
};
}  // namespace path_planner
