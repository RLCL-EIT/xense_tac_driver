#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace xense_tac_driver
{
constexpr unsigned width = 400, height = 700;
constexpr unsigned frame_bytes = width * height * 3;
constexpr unsigned field_width = 20, field_height = 35, field_channels = 3;
using Field = std::array<float, field_height * field_width * field_channels>;

struct Sample
{
  std::int64_t timestamp_ns = 0;
  std::vector<std::uint8_t> rectify;  // BGR8, height x width
  Field force{}, force_norm{};
  std::array<float, 6> force_resultant{};
};

class Client
{
public:
  explicit Client(const std::string & serial);
  Client(const std::string & serial, bool capture_only);
  ~Client();

  // Keep the fingertip unloaded through warm-up and calibration.
  // Return false if the optional keep_running callback cancels warm-up.
  bool calibrate(bool (*keep_running)() = nullptr);

  // The destination directory must not exist. Writes its runtime child.
  void export_runtime(const std::string & directory);

  // In capture-only mode only rectify and timestamp_ns are valid.
  // After calibration, read one SDK frame. Repeated pixels leave sample unchanged.
  bool read(Sample & sample);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace xense_tac_driver
