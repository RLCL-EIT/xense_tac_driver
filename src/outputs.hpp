#pragma once

#include <cmath>
#include <cstring>
#include <stdexcept>

#include <xensesdk.hpp>

#include "xense_tac_driver/client.hpp"

namespace xense_tac_driver::detail
{
template<std::size_t N>
void copy_tensor(const XenseValueView & value, std::array<float, N> & output)
{
  if constexpr (N == 6) {
    if (value.ndim != 1 || value.shape[0] != 6) {
      throw std::runtime_error("expected six ForceResultant values");
    }
  } else if (value.ndim != 3 || value.shape[0] != field_height ||
    value.shape[1] != field_width || value.shape[2] != field_channels)
  {
    throw std::runtime_error("invalid Xense force field dimensions");
  }
  if (!value.data || value.len != N * sizeof(float)) {
    throw std::runtime_error("invalid Xense force buffer");
  }
  std::memcpy(output.data(), xensesdk::tensor_f32_data(value), value.len);
  for (float element : output) {
    if (!std::isfinite(element)) {
      throw std::runtime_error("non-finite Xense force output");
    }
  }
}

inline void copy_outputs(const xensesdk::FrameSet & frame, Sample & sample)
{
  copy_tensor(frame.get("Force"), sample.force);
  copy_tensor(frame.get("ForceNorm"), sample.force_norm);
  copy_tensor(frame.get("ForceResultant"), sample.force_resultant);
}
}  // namespace xense_tac_driver::detail
