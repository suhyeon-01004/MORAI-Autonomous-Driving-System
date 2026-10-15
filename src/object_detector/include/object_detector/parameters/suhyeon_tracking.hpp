#pragma once
#include <object_detector/cores/suhyeon_tracking.hpp>
#include <node_pipeline/extension.hpp>
#include <cmath>
#include <stdexcept>

namespace object_detector {
inline SuhyeonTrackingParameters loadSuhyeonTrackingParameters(const node_pipeline::ParamReader& reader) {
  SuhyeonTrackingParameters p;
  p.association_gate_m = reader.number("association_gate_m");
  p.shape_weight = reader.number("shape_weight");
  p.max_age_sec = reader.number("max_age_sec");
  p.history_size = static_cast<int>(reader.integer("history_size"));
  p.min_acceleration_observations = static_cast<int>(reader.integer("min_acceleration_observations"));
  p.min_velocity_observations = static_cast<int>(reader.integer("min_velocity_observations"));
  p.minimum_velocity_span_sec = reader.number("minimum_velocity_span_sec");
  p.pair_baseline_sec = reader.number("pair_baseline_sec");
  p.history_window_sec = reader.number("history_window_sec");
  if (!std::isfinite(p.association_gate_m) ||
      p.association_gate_m <= 0 || !std::isfinite(p.shape_weight) || p.shape_weight < 0 ||
      !std::isfinite(p.max_age_sec) || p.max_age_sec <= 0 || p.history_size < 3 ||
      p.min_acceleration_observations < 3 || p.min_acceleration_observations > p.history_size)
    throw std::invalid_argument("invalid tracker parameters");
  if (p.min_velocity_observations < 2 || p.min_velocity_observations > p.history_size ||
      !std::isfinite(p.minimum_velocity_span_sec) || p.minimum_velocity_span_sec <= 0 ||
      !std::isfinite(p.pair_baseline_sec) || p.pair_baseline_sec <= 0 ||
      p.pair_baseline_sec > p.minimum_velocity_span_sec ||
      !std::isfinite(p.history_window_sec) || p.history_window_sec < p.minimum_velocity_span_sec)
    throw std::invalid_argument("invalid suhyeon tracking history parameters");
  return p;
}
}  // namespace object_detector
