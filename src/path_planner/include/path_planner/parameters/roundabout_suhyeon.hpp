#pragma once
#include <path_planner/cores/roundabout_suhyeon.hpp>
#include <node_pipeline/extension.hpp>
#include <pugixml.hpp>
#include <cmath>
#include <set>
#include <stdexcept>
namespace path_planner {
inline RoundaboutSuhyeonParameters loadRoundaboutSuhyeonParameters(const node_pipeline::ParamReader& params) {
  RoundaboutSuhyeonParameters p;
  p.local_path_length_m=params.number("local_path_length_m");
  if(!std::isfinite(p.local_path_length_m))throw std::invalid_argument("nonfinite local_path_length_m");
  p.center_x_m=params.number("center_x_m");
  if(!std::isfinite(p.center_x_m))throw std::invalid_argument("nonfinite center_x_m");
  p.center_y_m=params.number("center_y_m");
  if(!std::isfinite(p.center_y_m))throw std::invalid_argument("nonfinite center_y_m");
  p.stop_x_m=params.number("stop_x_m");
  if(!std::isfinite(p.stop_x_m))throw std::invalid_argument("nonfinite stop_x_m");
  p.stop_y_m=params.number("stop_y_m");
  if(!std::isfinite(p.stop_y_m))throw std::invalid_argument("nonfinite stop_y_m");
  p.merge_x_m=params.number("merge_x_m");
  if(!std::isfinite(p.merge_x_m))throw std::invalid_argument("nonfinite merge_x_m");
  p.merge_y_m=params.number("merge_y_m");
  if(!std::isfinite(p.merge_y_m))throw std::invalid_argument("nonfinite merge_y_m");
  p.activation_radius_m=params.number("activation_radius_m");
  if(!std::isfinite(p.activation_radius_m))throw std::invalid_argument("nonfinite activation_radius_m");
  p.exit_radius_m=params.number("exit_radius_m");
  if(!std::isfinite(p.exit_radius_m))throw std::invalid_argument("nonfinite exit_radius_m");
  p.approach_speed_mps=params.number("approach_speed_mps");
  if(!std::isfinite(p.approach_speed_mps) || p.approach_speed_mps<=0 || p.approach_speed_mps>60.0/3.6)
    throw std::invalid_argument("invalid approach_speed_mps");
  p.cruise_speed_mps=params.number("cruise_speed_mps");
  if(!std::isfinite(p.cruise_speed_mps))throw std::invalid_argument("nonfinite cruise_speed_mps");
  p.acceleration_mps2=params.number("acceleration_mps2");
  if(!std::isfinite(p.acceleration_mps2))throw std::invalid_argument("nonfinite acceleration_mps2");
  p.deceleration_mps2=params.number("deceleration_mps2");
  if(!std::isfinite(p.deceleration_mps2))throw std::invalid_argument("nonfinite deceleration_mps2");
  p.vehicle_front_m=params.number("vehicle_front_m");
  if(!std::isfinite(p.vehicle_front_m))throw std::invalid_argument("nonfinite vehicle_front_m");
  p.vehicle_rear_m=params.number("vehicle_rear_m");
  if(!std::isfinite(p.vehicle_rear_m))throw std::invalid_argument("nonfinite vehicle_rear_m");
  p.vehicle_half_width_m=params.number("vehicle_half_width_m");
  if(!std::isfinite(p.vehicle_half_width_m))throw std::invalid_argument("nonfinite vehicle_half_width_m");
  p.stop_buffer_m=params.number("stop_buffer_m");
  if(!std::isfinite(p.stop_buffer_m))throw std::invalid_argument("nonfinite stop_buffer_m");
  p.stop_tolerance_m=params.number("stop_tolerance_m");
  if(!std::isfinite(p.stop_tolerance_m))throw std::invalid_argument("nonfinite stop_tolerance_m");
  p.stopped_speed_mps=params.number("stopped_speed_mps");
  if(!std::isfinite(p.stopped_speed_mps))throw std::invalid_argument("nonfinite stopped_speed_mps");
  p.minimum_stop_sec=params.number("minimum_stop_sec");
  if(!std::isfinite(p.minimum_stop_sec))throw std::invalid_argument("nonfinite minimum_stop_sec");
  p.gap_confirmation_sec=params.number("gap_confirmation_sec");
  if(!std::isfinite(p.gap_confirmation_sec))throw std::invalid_argument("nonfinite gap_confirmation_sec");
  p.gap_margin_sec=params.number("gap_margin_sec");
  if(!std::isfinite(p.gap_margin_sec))throw std::invalid_argument("nonfinite gap_margin_sec");
  p.tail_clearance_m=params.number("tail_clearance_m");
  if(!std::isfinite(p.tail_clearance_m))throw std::invalid_argument("nonfinite tail_clearance_m");
  p.following_gap_m=params.number("following_gap_m");
  if(!std::isfinite(p.following_gap_m))throw std::invalid_argument("nonfinite following_gap_m");
  p.following_time_sec=params.number("following_time_sec");
  if(!std::isfinite(p.following_time_sec))throw std::invalid_argument("nonfinite following_time_sec");
  p.ring_match_distance_m=params.number("ring_match_distance_m");
  if(!std::isfinite(p.ring_match_distance_m))throw std::invalid_argument("nonfinite ring_match_distance_m");
  p.collision_margin_m=params.number("collision_margin_m");
  if(!std::isfinite(p.collision_margin_m))throw std::invalid_argument("nonfinite collision_margin_m");
  p.track_expiry_sec=params.number("track_expiry_sec");
  if(!std::isfinite(p.track_expiry_sec))throw std::invalid_argument("nonfinite track_expiry_sec");
  p.collision_horizon_sec=params.number("collision_horizon_sec");
  if(!std::isfinite(p.collision_horizon_sec))throw std::invalid_argument("nonfinite collision_horizon_sec");
  for(double value:{p.local_path_length_m,p.activation_radius_m,p.exit_radius_m,p.cruise_speed_mps,p.acceleration_mps2,p.deceleration_mps2,p.vehicle_front_m,p.vehicle_rear_m,p.vehicle_half_width_m,p.stop_buffer_m,p.stop_tolerance_m,p.stopped_speed_mps,p.minimum_stop_sec,p.gap_confirmation_sec,p.gap_margin_sec,p.tail_clearance_m,p.following_gap_m,p.following_time_sec,p.ring_match_distance_m,p.collision_margin_m,p.track_expiry_sec,p.collision_horizon_sec})
    if(value<=0)throw std::invalid_argument("roundabout limits must be positive");
  if(p.local_path_length_m>100 || p.cruise_speed_mps>8 || p.collision_horizon_sec>5 || p.exit_radius_m>=p.activation_radius_m)
    throw std::invalid_argument("roundabout limit out of range");
  pugi::xml_document xml;const auto asset=params.asset("map_file");
  if(!xml.load_buffer(asset.data(),asset.size()))throw std::invalid_argument("invalid roundabout map XML");
  std::set<lanelet::Id> relations;
  for(const auto& relation:xml.child("osm").children("relation"))relations.insert(relation.attribute("id").as_llong());
  for(double id:params.numbers("ring_lanelet_ids")) {
    if(!std::isfinite(id) || id!=std::floor(id) || relations.count(static_cast<lanelet::Id>(id))==0)
      throw std::invalid_argument("unknown roundabout lanelet ID");
    p.ring_lanelet_ids.push_back(static_cast<lanelet::Id>(id));
  }
  if(p.ring_lanelet_ids.size()<2)throw std::invalid_argument("roundabout ring requires ordered Lanelets");
  return p;
}
}
