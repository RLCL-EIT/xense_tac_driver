#include <chrono>
#include <cmath>
#include <thread>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <xensesdk.hpp>

namespace
{
using Image = sensor_msgs::msg::Image;
using Wrench = geometry_msgs::msg::WrenchStamped;
constexpr unsigned width = 400, height = 700;
constexpr unsigned frame_bytes = width * height * 3;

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

Image field(const XenseValueView & value)
{
  Image image;
  image.height = 35;
  image.width = 20;
  image.encoding = "32FC3";
  image.step = image.width * 3 * sizeof(float);
  if (value.ndim != 3 || value.shape[0] != image.height ||
      value.shape[1] != image.width || value.shape[2] != 3 ||
      value.len != image.height * image.step) {
    throw std::runtime_error("expected a 35 x 20 x 3 force field");
  }
  image.data.resize(value.len);
  std::memcpy(image.data.data(), xensesdk::tensor_f32_data(value), value.len);
  return image;
}

Wrench resultant(const XenseValueView & value)
{
  if (value.len != 6 * sizeof(float)) {
    throw std::runtime_error("expected six ForceResultant values");
  }
  // Provisional replay ordering. Physical units and axes need hardware validation.
  const auto * data = xensesdk::tensor_f32_data(value);
  Wrench msg;
  msg.wrench.force.x = data[0];
  msg.wrench.force.y = data[1];
  msg.wrench.force.z = data[2];
  msg.wrench.torque.x = data[3];
  msg.wrench.torque.y = data[4];
  msg.wrench.torque.z = data[5];
  return msg;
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
  Image image;
  image.header.frame_id = node.declare_parameter<std::string>("frame_id", "xense");
  image.width = width;
  image.height = height;
  image.encoding = "bgr8";
  image.step = width * 3;
  image.data.resize(frame_bytes);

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
  auto rectify_pub = node.create_publisher<Image>("rectify", qos);
  auto force_pub = node.create_publisher<Image>("force", qos);
  auto norm_pub = node.create_publisher<Image>("force_norm", qos);
  auto wrench_pub = node.create_publisher<Wrench>("force_resultant", qos);

  auto solver = xensesdk::Solver::create(runtime);
  if (!reference.empty()) {
    const auto ref = read_reference(reference);
    solver.calibrateSensor(XenseSolverInput_Rectify,
      xensesdk::image_view(ref.data.data(), width, height));
  }

  // For finite replay, DDS discovery can otherwise consume the first frames.
  if (verify) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
    while (rclcpp::ok() && (!rectify_pub->get_subscription_count() ||
        !force_pub->get_subscription_count() || !norm_pub->get_subscription_count() ||
        !wrench_pub->get_subscription_count())) {
      if (std::chrono::steady_clock::now() >= deadline) {
        throw std::runtime_error("timed out waiting for all four subscribers");
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
  rclcpp::WallRate rate(hz);
  for (auto remaining = bytes; remaining && rclcpp::ok(); remaining -= frame_bytes) {
    if (!input.read(reinterpret_cast<char *>(image.data.data()), frame_bytes)) {
      throw std::runtime_error("failed to read full BGR8 frame");
    }
    image.header.stamp = node.now();
    auto outputs = solver.selectSensorInfo(
      {"Force", "ForceNorm", "ForceResultant"}, XenseSolverInput_Rectify,
      xensesdk::image_view(image.data.data(), width, height));
    auto force = field(outputs.get("Force"));
    auto norm = field(outputs.get("ForceNorm"));
    auto wrench = resultant(outputs.get("ForceResultant"));
    force.header = norm.header = wrench.header = image.header;
    rectify_pub->publish(image);
    force_pub->publish(force);
    norm_pub->publish(norm);
    wrench_pub->publish(wrench);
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
