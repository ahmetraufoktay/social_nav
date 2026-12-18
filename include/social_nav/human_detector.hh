#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <numeric>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/header.hpp>

#include <image_geometry/pinhole_camera_model.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <cv_bridge/cv_bridge.hpp>

#include <human_state_msgs/msg/human_state_array.hpp>
#include <hungarian_algorithm.hh>

using namespace std::chrono_literals;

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

class HumanDetector : public ::rclcpp::Node {
  public:
    HumanDetector();

  private:
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr
        intrinsics_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_img_sub_;
    rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr
        yolo_sub_;
    rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr
        spaam_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

    rclcpp::Publisher<human_state_msgs::msg::HumanStateArray>::SharedPtr
        human_poses_pub_;

    rclcpp::TimerBase::SharedPtr timer_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    std::vector<Track> tracks_;
    std::string fixed_frame_;
    double v_min_, kf_q_, kf_r_;
    double max_age_;
    double max_age_candidate_;
    double max_age_empty_;
    double max_age_occluded_;
    double gate_chi2_;
    double fov_max_range_;
    double lidar_high_thresh_;
    double lidar_score_tau_;

    std::deque<sensor_msgs::msg::Image::ConstSharedPtr> depth_buff_;
    image_geometry::PinholeCameraModel cam_model_;
    vision_msgs::msg::Detection2DArray::ConstSharedPtr yolo_array_;
    vision_msgs::msg::Detection3DArray::ConstSharedPtr spaam_array_;
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg_;

    rclcpp::Time last_yolo_stamp_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_spaam_stamp_{0, 0, RCL_ROS_TIME};

    int next_id_{0};
    bool camera_model_initialized_{false};
    bool yolo_received_{false};
    bool depth_received_{false};
    bool spaam_received_{false};

    void intrinsics_cb_(sensor_msgs::msg::CameraInfo::ConstSharedPtr int_msg);
    void depth_img_cb_(sensor_msgs::msg::Image::ConstSharedPtr depth_img);
    void
    yolo_cb_(vision_msgs::msg::Detection2DArray::ConstSharedPtr yolo_array);
    void
    spaam_cb_(vision_msgs::msg::Detection3DArray::ConstSharedPtr spaam_array);
    void scan_cb_(sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg);

    void timer_cb();

    bool transform_pose_(const geometry_msgs::msg::Pose &in,
                         const std_msgs::msg::Header &hdr,
                         const std::string &dst, geometry_msgs::msg::Pose &out);
    sensor_msgs::msg::Image::ConstSharedPtr
    find_depth_(const rclcpp::Time &stamp) const;
    float
    process_depth(const sensor_msgs::msg::Image::ConstSharedPtr &depth_msg,
                  int u, int v, int window = 5);

    void associate_tracks_(const std::vector<Measurement> &meas,
                           const rclcpp::Time &stamp, bool is_lidar);

    Measurement carry_forward(const Measurement &m, const Track &t,
                              const rclcpp::Time &stamp);

    std::vector<int> match_(const std::vector<Measurement> &meas,
                            const std::vector<size_t> &meas_idx,
                            const std::vector<size_t> &track_idx,
                            const rclcpp::Time &stamp);

    human_state_msgs::msg::HumanStateArray
    build_output_(const rclcpp::Time &stamp);

    bool in_camera_fov_(const Track &t, const rclcpp::Time &stamp,
                        double &depth);

    Visibility ray_test_(const Track &t);
};
} // namespace SocialNav
