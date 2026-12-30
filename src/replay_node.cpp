#include <chrono>
#include <cmath>
#include <thread>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include "inference.hpp"
#include "messages.hpp"
#include "outputs.hpp"

namespace
{
using namespace xense_tac_driver;

Image read_reference(const std::string & path)
{
  Image reference;
  reference.data.resize(frame_bytes);
  std::ifstream file(path, std::ios::binary);
  if (!file || std::filesystem::file_size(path) != frame_bytes ||
      !file.read(reinterpret_cast<char *>(reference.data.data()), frame_bytes)) {
    throw std::runtime_error("reference must contain one BGR8 frame");
  }
  return reference;
}

void replay(rclcpp::Node & node)
{
  const auto frames = node.declare_parameter<std::string>("frames", "");
  const auto runtime = node.declare_parameter<std::string>("runtime", "");
  const auto reference = node.declare_parameter<std::string>("reference", "");
  const auto hz = node.declare_parameter<double>("rate_hz", 30.0);
  if (!std::isfinite(hz) || hz <= 0 || hz > 1e9) {
    throw std::runtime_error("rate_hz must specify a positive, finite replay rate");
  }
  auto image = rectify_image(node);

  std::ifstream input(frames, std::ios::binary);
  if (!input || !std::filesystem::is_regular_file(runtime)) {
    throw std::runtime_error("frames and runtime files are required");
  }
  const auto bytes = std::filesystem::file_size(frames);
  if (!bytes || bytes % frame_bytes) {
    throw std::runtime_error("expected a nonempty stream of whole BGR8 frames");
  }

  const bool verify = node.declare_parameter<bool>("verification_mode", false);
  auto qos = rclcpp::SensorDataQoS();
  if (verify) {
    qos.reliable().transient_local();
  }
  Publishers publishers(node, qos);

  const auto version = node.declare_parameter<std::string>("runtime_sdk_version", "");
  const bool compatible = version == XENSE_DRIVER_SDK_VERSION;
  if (!compatible) {
    RCLCPP_WARN(node.get_logger(),
      "TensorRT disabled for runtime SDK '%s' (expected %s). Using configured NCNN backend.",
      version.empty() ? "unknown" : version.c_str(), XENSE_DRIVER_SDK_VERSION);
  }
  const bool request_trt = compatible && detail::prefer_tensorrt();
  auto solver = xensesdk::Solver::create(runtime, request_trt);
  detail::report_backend(image.header.frame_id, request_trt, solver.accel_info());
  if (!reference.empty()) {
    const auto ref = read_reference(reference);
    solver.calibrateSensor(XenseSolverInput_Rectify,
      xensesdk::image_view(ref.data.data(), width, height));
  }

  // For finite replay, DDS discovery can otherwise consume the first frames.
  if (verify) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
    while (rclcpp::ok() && !publishers.connected()) {
      if (std::chrono::steady_clock::now() >= deadline) {
        throw std::runtime_error("timed out waiting for all four subscribers");
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
  Sample sample;
  rclcpp::WallRate rate(hz);
  for (auto remaining = bytes; remaining && rclcpp::ok(); remaining -= frame_bytes) {
    if (!input.read(reinterpret_cast<char *>(image.data.data()), frame_bytes)) {
      throw std::runtime_error("failed to read full BGR8 frame");
    }
    image.header.stamp = node.now();
    auto outputs = solver.selectSensorInfo(
      {"Force", "ForceNorm", "ForceResultant"}, XenseSolverInput_Rectify,
      xensesdk::image_view(image.data.data(), width, height));
    detail::copy_outputs(outputs, sample);
    publishers.publish(image, sample);
    rate.sleep();
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    rclcpp::init(argc, argv);
    rclcpp::Node node("replay_node");
    replay(node);
  } catch (const std::exception & error) {
    std::cerr << "Replay failed: " << error.what() << '\n';
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
