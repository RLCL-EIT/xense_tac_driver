#pragma once

#include <cstdlib>
#include <iostream>
#include <string>
#include <string_view>

namespace xense_tac_driver::detail
{
inline bool prefer_tensorrt()
{
  const char * device = std::getenv("XENSESDK_INFER_DEVICE");
  return !device || std::string_view(device) != "cpu";
}

inline void report_backend(const std::string & id, bool requested, const std::string & info)
{
  // Preserve the SDK's actual backend, precision and fallback_reason verbatim.
  std::cerr << "Xense " << id << " requested=" << (requested ? "tensorrt" : "ncnn")
            << " accel_info=" << info << '\n';
}
}  // namespace xense_tac_driver::detail
