#pragma once
#include <visualizer_suhyeon/cores/local_path.hpp>
#include <node_pipeline/extension.hpp>

namespace visualizer_suhyeon {
inline LocalPathParameters loadLocalPathParameters(const node_pipeline::ParamReader& params) {
  return {params.flag("flatten_z")};
}
}  // namespace visualizer_suhyeon
