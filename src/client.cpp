#include "xense_tac_driver/client.hpp"

#include <cmath>
#include <cstring>
#include <filesystem>
#include <stdexcept>
#include <utility>

#include "inference.hpp"
#include "outputs.hpp"

namespace xense_tac_driver
{
namespace
{
xensesdk::Sensor open_sensor(const std::string & serial, bool capture_only)
{
  if (serial.find_first_not_of(" \t\r\n") == std::string::npos) {
    throw std::runtime_error("serial is required");
  }
  auto options = xense_create_options_default();
  options.serial_number = serial.c_str();
  options.infer_mode = "normal";
  options.disable_infer = capture_only;
  const bool request_trt = !capture_only && detail::prefer_tensorrt();
  auto sensor = xensesdk::Sensor::create(options, request_trt);
  if (capture_only) {
    std::cerr << "Xense " << serial << " capture: inference disabled\n";
  } else {
    detail::report_backend(serial, request_trt, sensor.accel_info());
  }
  sensor.resetRectifySize(width, height);
  return sensor;
}
}  // namespace

struct Client::Impl
{
  Impl(const std::string & serial, bool only)
  : capture_only(only), sensor(open_sensor(serial, only)) {}

  const bool capture_only;

  xensesdk::Sensor sensor;
  xensesdk::FrameSet previous;
  std::int64_t previous_ns = 0;
  bool calibrated = false;
};

Client::Client(const std::string & serial) : Client(serial, false) {}
Client::Client(const std::string & serial, bool capture_only)
: impl_(std::make_unique<Impl>(serial, capture_only)) {}
Client::~Client() = default;

bool Client::calibrate(bool (*keep_running)())
{
  impl_->calibrated = false;
  impl_->previous = xensesdk::FrameSet();
  impl_->previous_ns = 0;
  for (int i = 0; i < 30; ++i) {
    if (keep_running && !keep_running()) {
      return false;
    }
    impl_->sensor.selectSensorInfo({"Rectify", "TimeStamp"});
  }
  if (keep_running && !keep_running()) {
    return false;
  }
  impl_->sensor.calibrateSensor();
  impl_->calibrated = true;
  return true;
}

void Client::export_runtime(const std::string & directory)
{
  if (!impl_->calibrated) {
    throw std::logic_error("calibrate before exporting the runtime");
  }
  if (!std::filesystem::create_directories(directory)) {
    throw std::runtime_error("refusing to reuse an existing runtime directory: " + directory);
  }
  impl_->sensor.exportRuntimeConfig((std::filesystem::path(directory) / "runtime").string());
}

bool Client::read(Sample & sample)
{
  if (!impl_->calibrated) {
    throw std::logic_error("calibrate the unloaded fingertip before reading");
  }
  static const std::vector<std::string> keys{
    "TimeStamp", "Rectify", "Force", "ForceNorm", "ForceResultant"};
  static const std::vector<std::string> image_keys{"TimeStamp", "Rectify"};
  auto frame = impl_->sensor.selectSensorInfo(impl_->capture_only ? image_keys : keys);
  const double stamp = xensesdk::f64_value(frame.get("TimeStamp"));
  // ROS builtin_interfaces/Time seconds are signed 32-bit integers.
  if (!std::isfinite(stamp) || stamp <= 0 || stamp >= 2147483648.0) {
    throw std::runtime_error("invalid SDK Unix timestamp");
  }
  const auto ns = std::llround(stamp * 1e9);
  if (ns <= impl_->previous_ns) {
    throw std::runtime_error("SDK timestamp did not advance");
  }

  const auto pixels = frame.get("Rectify");
  if (pixels.kind != XenseValueKind_ImageU8 || pixels.ndim != 3 ||
      pixels.shape[0] != height || pixels.shape[1] != width || pixels.shape[2] != 3 ||
      pixels.len != frame_bytes || !pixels.data) {
    throw std::runtime_error("expected a 700 x 400 x 3 Rectify image");
  }

  // Retain the previous SDK frame independently of the caller's sample.
  if (impl_->previous_ns &&
    std::memcmp(impl_->previous.get("Rectify").data, pixels.data, frame_bytes) == 0)
  {
    impl_->previous_ns = ns;
    return false;
  }
  if (!impl_->capture_only) {
    detail::copy_outputs(frame, sample);
  }
  const auto * data = static_cast<const std::uint8_t *>(pixels.data);
  sample.rectify.assign(data, data + frame_bytes);
  sample.timestamp_ns = ns;
  impl_->previous = std::move(frame);
  impl_->previous_ns = ns;
  return true;
}
}  // namespace xense_tac_driver
