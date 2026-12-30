#include <chrono>
#include <iostream>
#include <random>
#include <std_msgs/msg/string.hpp>
#include <stdexcept>
#include <string>

#include "calibration.hpp"
#include "messages.hpp"

namespace
{
using namespace xense_tac_driver;

void capture(rclcpp::Node & node)
{
  const auto serial = node.declare_parameter<std::string>("serial", "");
  if (!node.declare_parameter<bool>("calibrate", false)) {
    throw std::runtime_error("unload the fingertip and explicitly set calibrate:=true");
  }
  auto image = rectify_image(node);
  const bool capture_only = node.declare_parameter<bool>("capture_only", false);
  const auto runtime_dir = node.declare_parameter<std::string>("runtime_dir", "");
  const auto side = node.declare_parameter<std::string>("side", "");
  if (!side.empty() && side != "left" && side != "right") {
    throw std::runtime_error("side must be left or right");
  }
  if (!side.empty() && serial.find_first_not_of(" \t\r\n") == std::string::npos) {
    throw std::runtime_error("serial is required for Xense calibration");
  }
  Publishers publishers(node, rclcpp::SensorDataQoS(), capture_only);
  auto metadata = node.create_publisher<std_msgs::msg::String>("metadata", rclcpp::SensorDataQoS());
  std::random_device rng;
  const auto instance = std::to_string(rng()) + "-" + std::to_string(rng());
  std::uint64_t sequence = 0;

  Client client(serial, capture_only);
  if (!client.calibrate([] {return rclcpp::ok();})) {
    return;
  }
  RCLCPP_INFO(node.get_logger(), "Session calibrated for %s", image.header.frame_id.c_str());

  using Clock = std::chrono::steady_clock;
  // An unlabelled standalone node retains its original export-only behavior.
  rclcpp::Publisher<xense_msgs::msg::Calibration>::SharedPtr calibration;
  if (!side.empty()) {
    calibration = node.create_publisher<xense_msgs::msg::Calibration>(
      "calibration", rclcpp::QoS(1).reliable().transient_local());
  }
  if (calibration || !runtime_dir.empty()) {
    const auto begin = Clock::now();
    RuntimeExport runtime(client, runtime_dir);
    if (!runtime_dir.empty()) {
      const double ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
      RCLCPP_INFO(node.get_logger(), "Exported %s/runtime in %.3f ms", runtime_dir.c_str(), ms);
    }
    if (calibration) {
      calibration->publish(calibration_message(runtime.path(), side, instance, serial, capture_only));
    }
  }
  auto start = Clock::now();
  unsigned inputs = 0, duplicates = 0, published = 0;
  Sample sample;
  while (rclcpp::ok()) {
    ++inputs;
    if (!client.read(sample)) {
      ++duplicates;
    } else {
      image.data.swap(sample.rectify);
      image.header.stamp = rclcpp::Time(sample.timestamp_ns, RCL_SYSTEM_TIME);
      std_msgs::msg::String info;
      info.data = R"({"publisher_id":")" + instance +
        R"(","sequence":)" + std::to_string(sequence++) +
        R"(,"source_timestamp_ns":)" + std::to_string(sample.timestamp_ns) + "}";
      publishers.publish(image, sample);
      metadata->publish(info);
      image.data.swap(sample.rectify);
      ++published;
    }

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
    rclcpp::Node node("publisher");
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
