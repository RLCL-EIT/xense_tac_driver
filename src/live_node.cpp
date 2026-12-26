#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "messages.hpp"

namespace
{
using namespace xense_driver;

void capture(rclcpp::Node & node)
{
  const auto serial = node.declare_parameter<std::string>("serial", "");
  if (serial.find_first_not_of(" \t\r\n") == std::string::npos) {
    throw std::runtime_error("serial is required");
  }
  if (!node.declare_parameter<bool>("calibrate", false)) {
    throw std::runtime_error("unload the fingertip and explicitly set calibrate:=true");
  }
  auto image = rectify_image(node);
  Publishers publishers(node, rclcpp::SensorDataQoS());

  auto options = xense_create_options_default();
  options.serial_number = serial.c_str();
  options.infer_mode = "normal";
  options.disable_infer = false;
  auto sensor = xensesdk::Sensor::create(options);
  sensor.resetRectifySize(width, height);
  for (int i = 0; i < 30 && rclcpp::ok(); ++i) {
    sensor.selectSensorInfo({"Rectify", "TimeStamp"});
  }
  if (!rclcpp::ok()) {
    return;
  }
  sensor.calibrateSensor();
  RCLCPP_INFO(node.get_logger(), "Session calibrated for %s", image.header.frame_id.c_str());

  const std::vector<std::string> keys{
    "TimeStamp", "Rectify", "Force", "ForceNorm", "ForceResultant"};
  using Clock = std::chrono::steady_clock;
  auto start = Clock::now();
  unsigned inputs = 0, duplicates = 0, published = 0;
  int64_t previous_ns = 0;
  while (rclcpp::ok()) {
    const auto frame = sensor.selectSensorInfo(keys);
    const double stamp = xensesdk::f64_value(frame.get("TimeStamp"));
    // ROS builtin_interfaces/Time seconds are signed 32-bit integers.
    if (!std::isfinite(stamp) || stamp <= 0 || stamp >= 2147483648.0) {
      throw std::runtime_error("invalid SDK Unix timestamp");
    }
    const auto ns = std::llround(stamp * 1e9);
    if (ns <= previous_ns) {
      throw std::runtime_error("SDK timestamp did not advance");
    }

    const auto pixels = frame.get("Rectify");
    if (pixels.kind != XenseValueKind_ImageU8 || pixels.ndim != 3 ||
        pixels.shape[0] != height || pixels.shape[1] != width || pixels.shape[2] != 3 ||
        pixels.len != frame_bytes || !pixels.data) {
      throw std::runtime_error("expected a 700 x 400 x 3 Rectify image");
    }

    // SDK timestamps can advance even when the image repeats. Keep the last
    // published pixels in owned memory after the SDK frame goes out of scope.
    ++inputs;
    if (previous_ns && std::memcmp(image.data.data(), pixels.data, frame_bytes) == 0) {
      ++duplicates;
    } else {
      std::memcpy(image.data.data(), pixels.data, frame_bytes);
      image.header.stamp = rclcpp::Time(ns, RCL_SYSTEM_TIME);
      publishers.publish(image, frame);
      ++published;
    }
    previous_ns = ns;

    const auto now = Clock::now();
    const double seconds = std::chrono::duration<double>(now - start).count();
    if (seconds >= 5.0) {
      RCLCPP_INFO(
        node.get_logger(),
        "input %u (%.2f Hz), duplicate %u (%.2f Hz), published %u (%.2f Hz)",
        inputs, inputs / seconds, duplicates, duplicates / seconds, published, published / seconds);
      inputs = duplicates = published = 0;
      start = now;
    }
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    rclcpp::init(argc, argv);
    rclcpp::Node node("live_node");
    capture(node);
  } catch (const std::exception & error) {
    std::cerr << "Live capture failed: " << error.what() << '\n';
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
