#pragma once

#include <cstring>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "xense_tac_driver/client.hpp"

namespace xense_tac_driver
{
using Image = sensor_msgs::msg::Image;
using Wrench = geometry_msgs::msg::WrenchStamped;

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

inline Image field(const Field & value)
{
  Image image;
  image.height = field_height;
  image.width = field_width;
  image.encoding = "32FC3";
  image.step = image.width * field_channels * sizeof(float);
  image.data.resize(image.height * image.step);
  std::memcpy(image.data.data(), value.data(), image.data.size());
  return image;
}

inline Wrench resultant(const std::array<float, 6> & data)
{
  // Provisional ordering. Physical units and axes need hardware validation.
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
  Publishers(rclcpp::Node & node, const rclcpp::QoS & qos, bool capture_only = false)
  : rectify_pub(node.create_publisher<Image>("rectify", qos))
  {
    if (!capture_only) {
      force_pub = node.create_publisher<Image>("force", qos);
      norm_pub = node.create_publisher<Image>("force_norm", qos);
      wrench_pub = node.create_publisher<Wrench>("force_resultant", qos);
    }
  }

  bool connected() const
  {
    return rectify_pub->get_subscription_count() &&
           (!force_pub || (force_pub->get_subscription_count() &&
           norm_pub->get_subscription_count() && wrench_pub->get_subscription_count()));
  }

  void publish(const Image & image, const Sample & outputs) const
  {
    if (!force_pub) {
      rectify_pub->publish(image);
      return;
    }
    auto force = field(outputs.force);
    auto norm = field(outputs.force_norm);
    auto wrench = resultant(outputs.force_resultant);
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
}  // namespace xense_tac_driver
