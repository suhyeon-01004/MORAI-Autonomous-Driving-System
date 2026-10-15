#pragma once
#include <path_planner/cores/path_planner_suhyeon.hpp>
#include <node_pipeline/extension.hpp>
#include <cmath>
#include <stdexcept>
namespace path_planner {
inline PathPlannerSuhyeonParameters loadPathPlannerSuhyeonParameters(const node_pipeline::ParamReader& params) {
  PathPlannerSuhyeonParameters value;
  value.local_path_length_m = params.number("local_path_length_m");
  value.sample_step_m = params.number("sample_step_m");
  value.vehicle_front_m = params.number("vehicle_front_m");
  value.vehicle_rear_m = params.number("vehicle_rear_m");
  value.vehicle_half_width_m = params.number("vehicle_half_width_m");
  value.collision_margin_m = params.number("collision_margin_m");
  value.road_margin_m = params.number("road_margin_m");
  value.maximum_curvature = params.number("maximum_curvature");
  value.static_speed_mps = params.number("static_speed_mps");
  value.dynamic_speed_mps = params.number("dynamic_speed_mps");
  value.static_confirm_sec = params.number("static_confirm_sec");
  value.track_expiry_sec = params.number("track_expiry_sec");
  value.dynamic_prediction_sec = params.number("dynamic_prediction_sec");
  value.stop_hold_sec = params.number("stop_hold_sec");
  value.avoidance_speed_mps = params.number("avoidance_speed_mps");
  value.transition_length_m = params.number("transition_length_m");
  value.stop_buffer_m = params.number("stop_buffer_m");
  value.stopping_deceleration_mps2 = params.number("stopping_deceleration_mps2");
  value.lateral_offsets_m = params.numbers("lateral_offsets_m");
  if (!std::isfinite(value.local_path_length_m) || value.local_path_length_m <= 0) throw std::invalid_argument("invalid local_path_length_m");
  if (!std::isfinite(value.sample_step_m) || value.sample_step_m <= 0) throw std::invalid_argument("invalid sample_step_m");
  if (!std::isfinite(value.vehicle_front_m) || value.vehicle_front_m <= 0) throw std::invalid_argument("invalid vehicle_front_m");
  if (!std::isfinite(value.vehicle_rear_m) || value.vehicle_rear_m <= 0) throw std::invalid_argument("invalid vehicle_rear_m");
  if (!std::isfinite(value.vehicle_half_width_m) || value.vehicle_half_width_m <= 0) throw std::invalid_argument("invalid vehicle_half_width_m");
  if (!std::isfinite(value.collision_margin_m) || value.collision_margin_m <= 0) throw std::invalid_argument("invalid collision_margin_m");
  if (!std::isfinite(value.road_margin_m) || value.road_margin_m <= 0) throw std::invalid_argument("invalid road_margin_m");
  if (!std::isfinite(value.maximum_curvature) || value.maximum_curvature <= 0) throw std::invalid_argument("invalid maximum_curvature");
  if (!std::isfinite(value.static_speed_mps) || value.static_speed_mps <= 0) throw std::invalid_argument("invalid static_speed_mps");
  if (!std::isfinite(value.dynamic_speed_mps) || value.dynamic_speed_mps <= 0) throw std::invalid_argument("invalid dynamic_speed_mps");
  if (!std::isfinite(value.static_confirm_sec) || value.static_confirm_sec <= 0) throw std::invalid_argument("invalid static_confirm_sec");
  if (!std::isfinite(value.track_expiry_sec) || value.track_expiry_sec <= 0) throw std::invalid_argument("invalid track_expiry_sec");
  if (!std::isfinite(value.dynamic_prediction_sec) || value.dynamic_prediction_sec <= 0) throw std::invalid_argument("invalid dynamic_prediction_sec");
  if (!std::isfinite(value.stop_hold_sec) || value.stop_hold_sec <= 0) throw std::invalid_argument("invalid stop_hold_sec");
  if (!std::isfinite(value.avoidance_speed_mps) || value.avoidance_speed_mps <= 0) throw std::invalid_argument("invalid avoidance_speed_mps");
  if (!std::isfinite(value.transition_length_m) || value.transition_length_m <= 0) throw std::invalid_argument("invalid transition_length_m");
  if (!std::isfinite(value.stop_buffer_m) || value.stop_buffer_m <= 0) throw std::invalid_argument("invalid stop_buffer_m");
  if (!std::isfinite(value.stopping_deceleration_mps2) || value.stopping_deceleration_mps2 <= 0) throw std::invalid_argument("invalid stopping_deceleration_mps2");
  if (value.static_speed_mps >= value.dynamic_speed_mps || value.lateral_offsets_m.empty() ||
      value.sample_step_m > 0.5 || value.local_path_length_m > 100 ||
      value.dynamic_prediction_sec > 5 || value.avoidance_speed_mps > 5 ||
      value.track_expiry_sec < value.static_confirm_sec || value.lateral_offsets_m.size() > 24)
    throw std::invalid_argument("invalid Suhyeon planner search/motion limits");
  for (double offset : value.lateral_offsets_m)
    if (!std::isfinite(offset) || offset == 0 || std::abs(offset) > 6)
      throw std::invalid_argument("invalid lateral offset");
  return value;
}
}  // namespace path_planner
