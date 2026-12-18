#pragma once

// Visibility of a point in a 2D range scan.

#include <sensor_msgs/msg/laser_scan.hpp>

#include <social_nav/perception/track.hh>

namespace SocialNav {

// Majority vote over the beams within atan(0.3 / r) of (x, y), in the scan
// frame. Occluded: r_meas < r - 0.5. Empty: r_meas > r + 0.5 or no return.
Visibility classify_visibility(const sensor_msgs::msg::LaserScan &scan,
                               double x, double y);

} // namespace SocialNav
