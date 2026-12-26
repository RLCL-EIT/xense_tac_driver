#pragma once

#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <xensesdk.hpp>

namespace xense_driver
{
using Image = sensor_msgs::msg::Image;
using Wrench = geometry_msgs::msg::WrenchStamped;
constexpr unsigned width = 400, height = 700;
constexpr unsigned frame_bytes = width * height * 3;

inline Image rectify_image(rclcpp::Node & node)
{
  Image image;
  image.header.frame_id = node.declare_parameter<std::string>("frame_id", "xense");
  image.width = width;
  image.height = height;
  image.encoding = "bgr8";
  image.step = width * 3;
  image.data.resize(frame_bytes);

  if (image.header.frame_id.empty()) {
    throw std::runtime_error("frame_id is required");
  }
  return image;
}

inline const float * finite_tensor(const XenseValueView & value)
{
  const auto * data = xensesdk::tensor_f32_data(value);
  for (size_t i = 0; i < value.len / sizeof(float); ++i) {
    if (!std::isfinite(data[i])) {
      throw std::runtime_error("non-finite Xense force output");
    }
  }
  return data;
}

inline Image field(const XenseValueView & value)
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
  std::memcpy(image.data.data(), finite_tensor(value), value.len);
  return image;
}

inline Wrench resultant(const XenseValueView & value)
{
  if (value.ndim != 1 || value.shape[0] != 6 || value.len != 6 * sizeof(float)) {
    throw std::runtime_error("expected six ForceResultant values");
  }
  // Provisional ordering. Physical units and axes need hardware validation.
  const auto * data = finite_tensor(value);
  Wrench msg;
  msg.wrench.force.x = data[0];
  msg.wrench.force.y = data[1];
  msg.wrench.force.z = data[2];
  msg.wrench.torque.x = data[3];
  msg.wrench.torque.y = data[4];
  msg.wrench.torque.z = data[5];
  return msg;
}

class Publishers
{
public:
  Publishers(rclcpp::Node & node, const rclcpp::QoS & qos)
  : rectify_pub(node.create_publisher<Image>("rectify", qos)),
    force_pub(node.create_publisher<Image>("force", qos)),
    norm_pub(node.create_publisher<Image>("force_norm", qos)),
    wrench_pub(node.create_publisher<Wrench>("force_resultant", qos))
  {}

  bool connected() const
  {
    return rectify_pub->get_subscription_count() && force_pub->get_subscription_count() &&
           norm_pub->get_subscription_count() && wrench_pub->get_subscription_count();
  }

  void publish(const Image & image, const xensesdk::FrameSet & outputs) const
  {
    auto force = field(outputs.get("Force"));
    auto norm = field(outputs.get("ForceNorm"));
    auto wrench = resultant(outputs.get("ForceResultant"));
    force.header = norm.header = wrench.header = image.header;
    rectify_pub->publish(image);
    force_pub->publish(force);
    norm_pub->publish(norm);
    wrench_pub->publish(wrench);
  }

private:
  rclcpp::Publisher<Image>::SharedPtr rectify_pub, force_pub, norm_pub;
  rclcpp::Publisher<Wrench>::SharedPtr wrench_pub;
};
}  // namespace xense_driver
