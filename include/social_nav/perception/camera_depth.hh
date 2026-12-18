#pragma once

// Depth image utilities.

#include <deque>

#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace SocialNav {

// Depth frame closest to stamp within tol [s]; nullptr otherwise.
sensor_msgs::msg::Image::ConstSharedPtr
find_depth(const std::deque<sensor_msgs::msg::Image::ConstSharedPtr> &frames,
           const rclcpp::Time &stamp, double tol = 0.03);

// Median of valid depths (0.2-8 m) in a window x window patch at (u, v).
// 32FC1 input; NaN if no valid pixel.
float median_depth(const sensor_msgs::msg::Image::ConstSharedPtr &depth_msg,
                   int u, int v, int window = 5);

} // namespace SocialNav
