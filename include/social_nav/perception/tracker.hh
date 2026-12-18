#pragma once

// Data types of the people tracker.

#include <deque>

#include <rclcpp/rclcpp.hpp>

namespace SocialNav {

enum class Visibility { Unknown, Occluded, Empty };

struct Sample {
    rclcpp::Time t;
    double x, y;
};

struct Measurement {
    double x, y;
    double r;
    double score = 0.0;
};

struct Track {
    int id;
    double px, py;
    double vx = 0.0, vy = 0.0;
    double P00, P01, P11;
    double yaw = 0.0;
    bool has_heading = false;
    double s_bar = 0.5;

    double L = 0.0;
    double L_mot = 0.0;
    double L_cam = 0.0;

    bool confirmed = false;
    bool cam_hit = false;
    std::deque<Sample> hist;

    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_update{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_lidar{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_cam_eval{0, 0, RCL_ROS_TIME};

    // Lifecycle: result of the last ray test and since when it looks empty.
    Visibility vis = Visibility::Unknown;
    bool empty_seen = false;
    rclcpp::Time empty_since{0, 0, RCL_ROS_TIME};
};

} // namespace SocialNav
