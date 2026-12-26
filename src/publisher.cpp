#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string>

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
  Publishers publishers(node, rclcpp::SensorDataQoS());

  Client client(serial);
  if (!client.calibrate([] {return rclcpp::ok();})) {
    return;
  }
  RCLCPP_INFO(node.get_logger(), "Session calibrated for %s", image.header.frame_id.c_str());

  using Clock = std::chrono::steady_clock;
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
      publishers.publish(image, sample);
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
